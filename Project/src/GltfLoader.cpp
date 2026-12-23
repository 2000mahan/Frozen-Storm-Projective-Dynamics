#include "GltfLoader.h"

#include <Eigen/Geometry>

#include <nlohmann/json.hpp>
#include <stb_image.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace frozen_storm
{

namespace
{

using Json = nlohmann::json;

constexpr uint32_t kJsonChunk = 0x4E4F534A;
constexpr uint32_t kBinaryChunk = 0x004E4942;

std::string lowercase(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](const unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

bool hasKey(const Json &value, const char *key)
{
    return value.is_object() && value.find(key) != value.end();
}

uint32_t readUint32(const std::vector<unsigned char> &bytes, const size_t offset)
{
    if (offset + 4 > bytes.size())
        throw std::runtime_error("Unexpected end of GLB file.");

    return static_cast<uint32_t>(bytes[offset]) |
           (static_cast<uint32_t>(bytes[offset + 1]) << 8u) |
           (static_cast<uint32_t>(bytes[offset + 2]) << 16u) |
           (static_cast<uint32_t>(bytes[offset + 3]) << 24u);
}

float readFloat(const std::vector<unsigned char> &bytes, const size_t offset)
{
    if (offset + sizeof(float) > bytes.size())
        throw std::runtime_error("Unexpected end of GLB accessor data.");

    float value = 0.0f;
    std::memcpy(&value, bytes.data() + offset, sizeof(float));
    return value;
}

uint32_t readIndex(const std::vector<unsigned char> &bytes,
                   const size_t offset,
                   const int component_type)
{
    switch (component_type)
    {
    case 5121:
        if (offset + 1 > bytes.size())
            throw std::runtime_error("Unexpected end of GLB index data.");
        return bytes[offset];
    case 5123:
        if (offset + 2 > bytes.size())
            throw std::runtime_error("Unexpected end of GLB index data.");
        return static_cast<uint32_t>(bytes[offset]) |
               (static_cast<uint32_t>(bytes[offset + 1]) << 8u);
    case 5125:
        return readUint32(bytes, offset);
    default:
        throw std::runtime_error("Unsupported GLB index component type.");
    }
}

size_t componentSize(const int component_type)
{
    switch (component_type)
    {
    case 5121:
        return 1;
    case 5123:
        return 2;
    case 5125:
    case 5126:
        return 4;
    default:
        throw std::runtime_error("Unsupported GLB accessor component type.");
    }
}

Eigen::Matrix4d nodeTransform(const Json &node)
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    if (hasKey(node, "matrix"))
    {
        const auto &matrix = node.at("matrix");
        for (int column = 0; column < 4; ++column)
        {
            for (int row = 0; row < 4; ++row)
                transform(row, column) = matrix.at(column * 4 + row).get<double>();
        }
        return transform;
    }

    Eigen::Matrix4d translation = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d rotation = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d scale = Eigen::Matrix4d::Identity();

    if (hasKey(node, "translation"))
    {
        const auto &value = node.at("translation");
        translation(0, 3) = value.at(0).get<double>();
        translation(1, 3) = value.at(1).get<double>();
        translation(2, 3) = value.at(2).get<double>();
    }
    if (hasKey(node, "rotation"))
    {
        const auto &value = node.at("rotation");
        const Eigen::Quaterniond quaternion(value.at(3).get<double>(),
                                            value.at(0).get<double>(),
                                            value.at(1).get<double>(),
                                            value.at(2).get<double>());
        rotation.block<3, 3>(0, 0) = quaternion.normalized().toRotationMatrix();
    }
    if (hasKey(node, "scale"))
    {
        const auto &value = node.at("scale");
        scale(0, 0) = value.at(0).get<double>();
        scale(1, 1) = value.at(1).get<double>();
        scale(2, 2) = value.at(2).get<double>();
    }

    return translation * rotation * scale;
}

class GlbReader
{
public:
    explicit GlbReader(const std::string &path)
    {
        std::ifstream input(path, std::ios::binary);
        if (!input)
            throw std::runtime_error("Could not open GLB asset: " + path);

        input.seekg(0, std::ios::end);
        const std::streamoff length = input.tellg();
        input.seekg(0, std::ios::beg);
        if (length <= 0)
            throw std::runtime_error("GLB asset is empty: " + path);

        bytes_.resize(static_cast<size_t>(length));
        input.read(reinterpret_cast<char *>(bytes_.data()), length);
        if (!input)
            throw std::runtime_error("Could not read GLB asset: " + path);

        if (bytes_.size() < 20 || readUint32(bytes_, 0) != 0x46546C67 || readUint32(bytes_, 4) != 2)
            throw std::runtime_error("Asset is not a version 2 GLB file: " + path);

        size_t cursor = 12;
        while (cursor + 8 <= bytes_.size())
        {
            const uint32_t chunk_length = readUint32(bytes_, cursor);
            const uint32_t chunk_type = readUint32(bytes_, cursor + 4);
            const size_t chunk_data = cursor + 8;
            if (chunk_data + chunk_length > bytes_.size())
                throw std::runtime_error("GLB chunk exceeds file bounds.");

            if (chunk_type == kJsonChunk)
            {
                const std::string json_text(reinterpret_cast<const char *>(bytes_.data() + chunk_data),
                                            chunk_length);
                document_ = Json::parse(json_text);
            }
            else if (chunk_type == kBinaryChunk)
            {
                binary_offset_ = chunk_data;
                binary_length_ = chunk_length;
            }
            cursor = chunk_data + chunk_length;
        }

        if (document_.is_null() || binary_length_ == 0)
            throw std::runtime_error("GLB asset is missing a JSON or binary chunk.");
    }

    const Json &document() const { return document_; }

    std::vector<Eigen::Vector3d> readVec3(const int accessor_index) const
    {
        const auto &accessor = document_.at("accessors").at(accessor_index);
        const auto &view = document_.at("bufferViews").at(accessor.at("bufferView").get<int>());
        if (accessor.at("componentType").get<int>() != 5126 || accessor.at("type") != "VEC3")
            throw std::runtime_error("GLB accessor is not a float VEC3.");

        const size_t count = accessor.at("count").get<size_t>();
        const size_t stride = view.value("byteStride", sizeof(float) * 3);
        const size_t offset = binary_offset_ + view.value("byteOffset", 0u) + accessor.value("byteOffset", 0u);
        std::vector<Eigen::Vector3d> values;
        values.reserve(count);
        for (size_t index = 0; index < count; ++index)
        {
            const size_t base = offset + index * stride;
            values.emplace_back(readFloat(bytes_, base),
                                readFloat(bytes_, base + sizeof(float)),
                                readFloat(bytes_, base + 2 * sizeof(float)));
        }
        return values;
    }

    std::vector<Eigen::Vector2d> readVec2(const int accessor_index) const
    {
        const auto &accessor = document_.at("accessors").at(accessor_index);
        const auto &view = document_.at("bufferViews").at(accessor.at("bufferView").get<int>());
        if (accessor.at("componentType").get<int>() != 5126 || accessor.at("type") != "VEC2")
            throw std::runtime_error("GLB accessor is not a float VEC2.");

        const size_t count = accessor.at("count").get<size_t>();
        const size_t stride = view.value("byteStride", sizeof(float) * 2);
        const size_t offset = binary_offset_ + view.value("byteOffset", 0u) + accessor.value("byteOffset", 0u);
        std::vector<Eigen::Vector2d> values;
        values.reserve(count);
        for (size_t index = 0; index < count; ++index)
        {
            const size_t base = offset + index * stride;
            values.emplace_back(readFloat(bytes_, base), readFloat(bytes_, base + sizeof(float)));
        }
        return values;
    }

    std::vector<uint32_t> readIndices(const int accessor_index) const
    {
        const auto &accessor = document_.at("accessors").at(accessor_index);
        const auto &view = document_.at("bufferViews").at(accessor.at("bufferView").get<int>());
        const int component_type = accessor.at("componentType").get<int>();
        const size_t count = accessor.at("count").get<size_t>();
        const size_t stride = view.value("byteStride", componentSize(component_type));
        const size_t offset = binary_offset_ + view.value("byteOffset", 0u) + accessor.value("byteOffset", 0u);
        std::vector<uint32_t> values;
        values.reserve(count);
        for (size_t index = 0; index < count; ++index)
            values.push_back(readIndex(bytes_, offset + index * stride, component_type));
        return values;
    }

    std::shared_ptr<ImportedTexture> readTexture(const int image_index) const
    {
        const auto &image = document_.at("images").at(image_index);
        if (!hasKey(image, "bufferView"))
            return nullptr;

        const auto &view = document_.at("bufferViews").at(image.at("bufferView").get<int>());
        const size_t offset = binary_offset_ + view.value("byteOffset", 0u);
        const size_t length = view.at("byteLength").get<size_t>();
        int width = 0;
        int height = 0;
        int channels = 0;
        unsigned char *decoded = stbi_load_from_memory(bytes_.data() + offset,
                                                       static_cast<int>(length),
                                                       &width,
                                                       &height,
                                                       &channels,
                                                       4);
        if (decoded == nullptr)
            return nullptr;

        auto texture = std::make_shared<ImportedTexture>();
        texture->width = width;
        texture->height = height;
        texture->pixels.resize(static_cast<size_t>(width) * static_cast<size_t>(height));
        texture->alpha.resize(texture->pixels.size());
        for (size_t pixel = 0; pixel < texture->pixels.size(); ++pixel)
        {
            texture->pixels[pixel] = glm::vec3(decoded[4 * pixel] / 255.0f,
                                               decoded[4 * pixel + 1] / 255.0f,
                                               decoded[4 * pixel + 2] / 255.0f);
            texture->alpha[pixel] = decoded[4 * pixel + 3] / 255.0f;
        }
        stbi_image_free(decoded);
        return texture;
    }

private:
    std::vector<unsigned char> bytes_;
    Json document_;
    size_t binary_offset_ = 0;
    size_t binary_length_ = 0;
};

Eigen::Vector3d materialColor(const std::string &material_name, const Json &material)
{
    const std::string name = lowercase(material_name);
    if (name.find("hair") != std::string::npos)
        return {0.08, 0.025, 0.018};
    if (name.find("skin") != std::string::npos || name.find("head") != std::string::npos)
        return {0.82, 0.45, 0.32};
    if (name.find("dress") != std::string::npos)
        return {0.08, 0.24, 0.35};
    if (name.find("cape") != std::string::npos || name.find("mantle") != std::string::npos)
        return {0.30, 0.10, 0.48};
    if (name.find("boot") != std::string::npos)
        return {0.035, 0.030, 0.025};
    if (name.find("fur") != std::string::npos)
        return {0.80, 0.78, 0.70};
    if (name.find("mouth") != std::string::npos)
        return {0.50, 0.045, 0.055};

    if (hasKey(material, "pbrMetallicRoughness") &&
        hasKey(material.at("pbrMetallicRoughness"), "baseColorFactor"))
    {
        const auto &factor = material.at("pbrMetallicRoughness").at("baseColorFactor");
        return {factor.at(0).get<double>(), factor.at(1).get<double>(), factor.at(2).get<double>()};
    }
    return {0.68, 0.72, 0.78};
}

}

ImportedScene loadGlbScene(const std::string &path,
                           const double target_height,
                           const Eigen::Vector3d &ground_center)
{
    if (target_height <= 0.0)
        throw std::invalid_argument("Imported scene target height must be positive.");

    GlbReader reader(path);
    const Json &document = reader.document();
    ImportedScene scene;

    std::vector<bool> visited(document.at("nodes").size(), false);
    std::vector<Eigen::Matrix4d> node_world(document.at("nodes").size(), Eigen::Matrix4d::Identity());
    std::vector<bool> world_visited(document.at("nodes").size(), false);

    const auto computeNodeWorld = [&](const auto &self,
                                      const int node_index,
                                      const Eigen::Matrix4d &parent) -> void {
        if (node_index < 0 || node_index >= static_cast<int>(document.at("nodes").size()))
            throw std::runtime_error("GLB node index is out of bounds.");
        if (world_visited[node_index])
            return;

        world_visited[node_index] = true;
        const auto &node = document.at("nodes").at(node_index);
        node_world[node_index] = parent * nodeTransform(node);
        if (hasKey(node, "children"))
        {
            for (const int child : node.at("children"))
                self(self, child, node_world[node_index]);
        }
    };

    std::map<int, std::shared_ptr<ImportedTexture>> textures;
    const auto materialFor = [&document](const int material_index) -> const Json & {
        static const Json empty = Json::object();
        if (!hasKey(document, "materials") || material_index < 0 ||
            material_index >= static_cast<int>(document.at("materials").size()))
            return empty;
        return document.at("materials").at(material_index);
    };

    const auto appendNode = [&](const auto &self, const int node_index) -> void {
        if (visited[node_index])
            return;
        visited[node_index] = true;
        const auto &node = document.at("nodes").at(node_index);
        const Eigen::Matrix4d world = node_world[node_index];
        if (hasKey(node, "mesh"))
        {
            const int mesh_index = node.at("mesh").get<int>();
            const auto &mesh = document.at("meshes").at(mesh_index);
            const std::string mesh_name = mesh.value("name", "mesh_" + std::to_string(mesh_index));
            for (size_t primitive_index = 0; primitive_index < mesh.at("primitives").size(); ++primitive_index)
            {
                const auto &primitive = mesh.at("primitives").at(primitive_index);
                if (primitive.value("mode", 4) != 4 || !hasKey(primitive.at("attributes"), "POSITION"))
                    continue;

                const std::vector<Eigen::Vector3d> positions =
                    reader.readVec3(primitive.at("attributes").at("POSITION").get<int>());
                const std::vector<uint32_t> indices = hasKey(primitive, "indices")
                                                          ? reader.readIndices(primitive.at("indices").get<int>())
                                                          : [&positions]() {
                                                                std::vector<uint32_t> sequential(positions.size());
                                                                for (size_t i = 0; i < positions.size(); ++i)
                                                                    sequential[i] = static_cast<uint32_t>(i);
                                                                return sequential;
                                                            }();
                if (indices.size() < 3 || indices.size() % 3 != 0)
                    continue;

                ImportedPart part;
                part.name = "Imported character / " + mesh_name + " / " + std::to_string(primitive_index);
                part.mesh.vertices.resize(static_cast<int>(positions.size()), 3);
                const bool is_skinned_mesh = hasKey(node, "skin");
                if (is_skinned_mesh)
                {
                    const int skin_index = node.at("skin").get<int>();
                    if (skin_index < 0 || skin_index >= static_cast<int>(document.at("skins").size()))
                        throw std::runtime_error("GLB node skin index is out of bounds.");
                    const auto &skin = document.at("skins").at(skin_index);
                    if (!hasKey(primitive.at("attributes"), "JOINTS_0") ||
                        !hasKey(primitive.at("attributes"), "WEIGHTS_0") ||
                        !hasKey(skin, "inverseBindMatrices") ||
                        !hasKey(skin, "joints"))
                        throw std::runtime_error("GLB skinned mesh is missing JOINTS_0, WEIGHTS_0, or inverse-bind data.");
                }
                for (size_t i = 0; i < positions.size(); ++i)
                {
                    const Eigen::Vector4d position(positions[i].x(), positions[i].y(), positions[i].z(), 1.0);






                    Eigen::Vector4d transformed = is_skinned_mesh ? position : world * position;
                    part.mesh.vertices.row(static_cast<int>(i)) = transformed.head<3>();
                }
                part.mesh.faces.resize(static_cast<int>(indices.size() / 3), 3);
                for (size_t i = 0; i < indices.size(); i += 3)
                    part.mesh.faces.row(static_cast<int>(i / 3)) << indices[i], indices[i + 1], indices[i + 2];

                int material_index = primitive.value("material", -1);
                const Json &material = materialFor(material_index);
                part.material_name = material.value("name", "material");
                part.fallback_color = materialColor(part.material_name, material);
                const std::string identity = lowercase(mesh_name + " " + part.material_name);
                part.deformable = identity.find("cape") != std::string::npos ||
                                  identity.find("mantle") != std::string::npos ||
                                  identity.find("cloak") != std::string::npos;
                part.wind_deformable = part.deformable ||
                                       identity.find("hair") != std::string::npos ||
                                       identity.find("dress") != std::string::npos ||
                                       identity.find("skirt") != std::string::npos ||
                                       identity.find("fur") != std::string::npos;

                if (hasKey(primitive.at("attributes"), "TEXCOORD_0"))
                {
                    const auto uv = reader.readVec2(primitive.at("attributes").at("TEXCOORD_0").get<int>());
                    part.corner_uvs.reserve(indices.size());
                    for (const uint32_t index : indices)
                    {
                        if (index >= uv.size())
                            throw std::runtime_error("GLB UV index is out of bounds.");
                        part.corner_uvs.emplace_back(static_cast<float>(uv[index].x()),
                                                     static_cast<float>(uv[index].y()));
                    }
                }

                if (hasKey(material, "pbrMetallicRoughness") &&
                    hasKey(material.at("pbrMetallicRoughness"), "baseColorTexture"))
                {
                    const int texture_index = material.at("pbrMetallicRoughness")
                                                   .at("baseColorTexture")
                                                   .at("index")
                                                   .get<int>();
                    if (hasKey(document, "textures") && texture_index >= 0 &&
                        texture_index < static_cast<int>(document.at("textures").size()))
                    {
                        const int image_index = document.at("textures").at(texture_index).at("source").get<int>();
                        const auto found = textures.find(image_index);
                        if (found != textures.end())
                            part.texture = found->second;
                        else
                        {
                            part.texture = reader.readTexture(image_index);
                            textures.emplace(image_index, part.texture);
                        }
                    }
                }

                const std::string alpha_mode = material.value("alphaMode", "OPAQUE");
                const bool material_uses_alpha = alpha_mode == "BLEND" || alpha_mode == "MASK";
                double material_alpha = 1.0;
                if (hasKey(material, "pbrMetallicRoughness") &&
                    hasKey(material.at("pbrMetallicRoughness"), "baseColorFactor"))
                {
                    const auto &factor = material.at("pbrMetallicRoughness").at("baseColorFactor");
                    if (factor.size() >= 4)
                        material_alpha = std::clamp(factor.at(3).get<double>(), 0.0, 1.0);
                }
                part.texture_alpha_enabled = material_uses_alpha &&
                                              (part.texture != nullptr || material_alpha < 1.0);
                if (part.texture_alpha_enabled && part.texture != nullptr &&
                    part.texture->width > 0 && part.texture->height > 0 &&
                    part.texture->alpha.size() == static_cast<size_t>(part.texture->width) *
                                                      static_cast<size_t>(part.texture->height) &&
                    part.corner_uvs.size() == indices.size())
                {
                    part.corner_alpha.reserve(part.corner_uvs.size());
                    for (const glm::vec2 uv : part.corner_uvs)
                    {



                        const double wrapped_u = uv.x - std::floor(static_cast<double>(uv.x));
                        const double wrapped_v = uv.y - std::floor(static_cast<double>(uv.y));
                        const int x = std::clamp(static_cast<int>(std::round(
                                                        wrapped_u * static_cast<double>(part.texture->width - 1))),
                                                  0,
                                                  part.texture->width - 1);
                        const int y = std::clamp(static_cast<int>(std::round(
                                                        wrapped_v * static_cast<double>(part.texture->height - 1))),
                                                  0,
                                                  part.texture->height - 1);
                        const size_t pixel = static_cast<size_t>(y) * static_cast<size_t>(part.texture->width) +
                                               static_cast<size_t>(x);
                        part.corner_alpha.push_back(static_cast<float>(part.texture->alpha[pixel] * material_alpha));
                    }
                }
                else if (part.texture_alpha_enabled && material_alpha < 1.0)
                {
                    part.corner_alpha.assign(indices.size(), static_cast<float>(material_alpha));
                }
                scene.parts.push_back(std::move(part));
            }
        }

        if (hasKey(node, "children"))
        {
            for (const int child : node.at("children"))
                self(self, child);
        }
    };

    const int scene_index = document.value("scene", 0);
    const auto &active_scene = document.at("scenes").at(scene_index);
    for (const int root : active_scene.at("nodes"))
        computeNodeWorld(computeNodeWorld, root, Eigen::Matrix4d::Identity());

    for (const int root : active_scene.at("nodes"))
        appendNode(appendNode, root);

    if (scene.parts.empty())
        throw std::runtime_error("GLB asset contains no triangle mesh: " + path);

    Eigen::Vector3d minimum = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d maximum = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    for (const ImportedPart &part : scene.parts)
    {
        minimum = minimum.cwiseMin(part.mesh.vertices.colwise().minCoeff().transpose());
        maximum = maximum.cwiseMax(part.mesh.vertices.colwise().maxCoeff().transpose());
    }

    const double source_height = maximum.y() - minimum.y();
    if (source_height <= 1e-8)
        throw std::runtime_error("GLB asset has zero vertical extent: " + path);
    const double scale = target_height / source_height;
    const Eigen::Vector3d source_center((minimum.x() + maximum.x()) * 0.5,
                                        minimum.y(),
                                        (minimum.z() + maximum.z()) * 0.5);
    for (ImportedPart &part : scene.parts)
    {
        for (int row = 0; row < part.mesh.vertices.rows(); ++row)
        {
            const Eigen::Vector3d normalized = (part.mesh.vertices.row(row).transpose() - source_center) * scale;
            part.mesh.vertices.row(row) = normalized + ground_center;
        }
    }

    return scene;
}

}
