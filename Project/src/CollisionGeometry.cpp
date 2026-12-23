#include <Eigen/Geometry>

#include "CollisionGeometry.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace frozen_storm
{

std::string lowercaseCopy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](const unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

bool isElsaOuterGarment(const ImportedPart &part)
{
    const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
    return identity.find("cape_out") != std::string::npos ||
           identity.find("outer cape") != std::string::npos ||
           identity.find("outer garment") != std::string::npos;
}

bool isElsaInnerGarment(const ImportedPart &part)
{
    const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
    return identity.find("cape_in") != std::string::npos;
}

bool isAnnaOuterGarment(const ImportedPart &part)
{
    const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
    return identity.find("cape") != std::string::npos ||
           identity.find("mantle") != std::string::npos ||
           identity.find("cloak") != std::string::npos;
}

bool isElsaCapePart(const ImportedPart &part)
{
    const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
    return identity.find("cape") != std::string::npos ||
           identity.find("mantle") != std::string::npos ||
           identity.find("cloak") != std::string::npos;
}

bool isCosmeticPart(const ImportedPart &part)
{
    const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
    return identity.find("eye") != std::string::npos ||
           identity.find("lash") != std::string::npos ||
           identity.find("mouth") != std::string::npos ||
           identity.find("jewel") != std::string::npos;
}

struct Bounds
{
    Eigen::Vector3d lower = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d upper = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    bool valid = false;

    void include(const Mesh &mesh)
    {
        lower = lower.cwiseMin(mesh.vertices.colwise().minCoeff().transpose());
        upper = upper.cwiseMax(mesh.vertices.colwise().maxCoeff().transpose());
        valid = true;
    }
};

double horizontalRadius(const Bounds &bounds, const double margin)
{
    const double half_width = 0.5 * (bounds.upper.x() - bounds.lower.x());
    const double half_depth = 0.5 * (bounds.upper.z() - bounds.lower.z());
    return std::max(half_width, half_depth) + margin;
}

void separateCapeFromElsa(const ImportedScene &scene, Mesh &cape)
{
    Bounds torso;
    for (const ImportedPart &part : scene.parts)
    {
        const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
        if (!isElsaCapePart(part) && identity.find("dress") != std::string::npos)
            torso.include(part.mesh);
    }

    if (!torso.valid || cape.vertices.rows() == 0)
        return;

    const double cape_lower = cape.vertices.col(1).minCoeff();
    const double cape_upper = cape.vertices.col(1).maxCoeff();
    const double attachment_height = cape_upper - 0.12 * std::max(cape_upper - cape_lower, 1e-8);
    double cape_attachment_front = -std::numeric_limits<double>::infinity();
    for (int vertex = 0; vertex < cape.vertices.rows(); ++vertex)
    {
        if (cape.vertices(vertex, 1) >= attachment_height)
            cape_attachment_front = std::max(cape_attachment_front, cape.vertices(vertex, 2));
    }

    double dress_back_at_shoulders = std::numeric_limits<double>::infinity();
    const double shoulder_band_lower = std::max(torso.lower.y(), attachment_height - 0.30);
    for (const ImportedPart &part : scene.parts)
    {
        const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
        if (isElsaCapePart(part) || identity.find("dress") == std::string::npos)
            continue;
        for (int vertex = 0; vertex < part.mesh.vertices.rows(); ++vertex)
        {
            if (part.mesh.vertices(vertex, 1) >= shoulder_band_lower)
                dress_back_at_shoulders = std::min(dress_back_at_shoulders,
                                                   part.mesh.vertices(vertex, 2));
        }
    }

    if (std::isfinite(cape_attachment_front) && std::isfinite(dress_back_at_shoulders))
    {
        const double desired_front = dress_back_at_shoulders - 0.045;
        const double backward_offset = std::min(0.0, desired_front - cape_attachment_front);
        cape.vertices.col(2).array() += backward_offset;
    }
}

double snowSurfaceHeight(const double base_height, const double x, const double z)
{

    const double broad_drift = 0.026 * std::sin(0.34 * x + 0.13 * z) +
                               0.018 * std::cos(0.21 * z - 0.17 * x) +
                               0.010 * std::sin(0.75 * x - 0.43 * z);
    const double entrance_drift = 0.040 * std::exp(-0.5 * std::pow((x - 1.65) / 3.0, 2.0) -
                                                    0.5 * std::pow((z - 0.10) / 1.50, 2.0));
    return std::clamp(base_height + 0.16 + broad_drift + entrance_drift, 0.30, 0.43);
}

Mesh makeSnowGround(const Eigen::Vector3d &center,
                    const Eigen::Vector3d &half_extents,
                    const int segments_x,
                    const int segments_z)
{
    if (half_extents.x() <= 0.0 || half_extents.z() <= 0.0 || segments_x < 2 || segments_z < 2)
        throw std::invalid_argument("Snow ground dimensions and resolution are invalid.");

    Mesh mesh;
    mesh.vertices.resize((segments_x + 1) * (segments_z + 1), 3);
    mesh.faces.resize(2 * segments_x * segments_z, 3);

    for (int row = 0; row <= segments_z; ++row)
    {
        const double v = static_cast<double>(row) / static_cast<double>(segments_z);
        const double z = center.z() + (2.0 * v - 1.0) * half_extents.z();
        for (int column = 0; column <= segments_x; ++column)
        {
            const double u = static_cast<double>(column) / static_cast<double>(segments_x);
            const double x = center.x() + (2.0 * u - 1.0) * half_extents.x();

            mesh.vertices.row(row * (segments_x + 1) + column) << x, snowSurfaceHeight(center.y(), x, z), z;
        }
    }

    int face = 0;
    for (int row = 0; row < segments_z; ++row)
    {
        for (int column = 0; column < segments_x; ++column)
        {
            const int lower_left = row * (segments_x + 1) + column;
            const int lower_right = lower_left + 1;
            const int upper_left = lower_left + segments_x + 1;
            const int upper_right = upper_left + 1;

            mesh.faces.row(face++) << lower_left, upper_left, lower_right;
            mesh.faces.row(face++) << lower_right, upper_left, upper_right;
        }
    }

    return mesh;
}

void appendImportedCollisionTriangles(const ImportedScene &scene,
                                      std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles,
                                      const bool exclude_outer_garment)
{
    for (const ImportedPart &part : scene.parts)
    {
        if ((exclude_outer_garment && isElsaOuterGarment(part)) || isCosmeticPart(part))
            continue;

        for (int face = 0; face < part.mesh.faces.rows(); ++face)
        {
            const int first = part.mesh.faces(face, 0);
            const int second = part.mesh.faces(face, 1);
            const int third = part.mesh.faces(face, 2);
            if (first < 0 || second < 0 || third < 0 ||
                first >= part.mesh.vertices.rows() || second >= part.mesh.vertices.rows() ||
                third >= part.mesh.vertices.rows())
                continue;

            const Eigen::Vector3d first_position = part.mesh.vertices.row(first);
            const Eigen::Vector3d second_position = part.mesh.vertices.row(second);
            const Eigen::Vector3d third_position = part.mesh.vertices.row(third);
            if (!first_position.allFinite() || !second_position.allFinite() || !third_position.allFinite() ||
                (second_position - first_position)
                        .cross(third_position - first_position)
                        .squaredNorm() <= 1e-16)
                continue;

            triangles.push_back({first_position, second_position, third_position});
        }
    }
}

void appendMeshCollisionTriangles(const Mesh &mesh,
                                  std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles)
{
    for (int face = 0; face < mesh.faces.rows(); ++face)
    {
        const int first = mesh.faces(face, 0);
        const int second = mesh.faces(face, 1);
        const int third = mesh.faces(face, 2);
        if (first < 0 || second < 0 || third < 0 ||
            first >= mesh.vertices.rows() || second >= mesh.vertices.rows() ||
            third >= mesh.vertices.rows())
            continue;

        const Eigen::Vector3d first_position = mesh.vertices.row(first);
        const Eigen::Vector3d second_position = mesh.vertices.row(second);
        const Eigen::Vector3d third_position = mesh.vertices.row(third);
        if (!first_position.allFinite() || !second_position.allFinite() || !third_position.allFinite() ||
            (second_position - first_position)
                    .cross(third_position - first_position)
                    .squaredNorm() <= 1e-16)
            continue;

        triangles.push_back({first_position, second_position, third_position});
    }
}

void appendSceneBoundsCollisionHull(const ImportedScene &scene,
                                    std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles)
{
    Bounds bounds;
    for (const ImportedPart &part : scene.parts)
        bounds.include(part.mesh);
    if (!bounds.valid)
        return;

    const Eigen::Vector3d &lower = bounds.lower;
    const Eigen::Vector3d &upper = bounds.upper;
    const Eigen::Vector3d corners[8] = {
        {lower.x(), lower.y(), lower.z()},
        {upper.x(), lower.y(), lower.z()},
        {upper.x(), upper.y(), lower.z()},
        {lower.x(), upper.y(), lower.z()},
        {lower.x(), lower.y(), upper.z()},
        {upper.x(), lower.y(), upper.z()},
        {upper.x(), upper.y(), upper.z()},
        {lower.x(), upper.y(), upper.z()}};
    const int faces[12][3] = {
        {0, 2, 1}, {0, 3, 2},
        {4, 5, 6}, {4, 6, 7},
        {0, 1, 5}, {0, 5, 4},
        {3, 7, 6}, {3, 6, 2},
        {0, 4, 7}, {0, 7, 3},
        {1, 2, 6}, {1, 6, 5}};
    for (const auto &face : faces)
        triangles.push_back({corners[face[0]], corners[face[1]], corners[face[2]]});
}

CharacterCollisionGeometry makeCharacterCollisionGeometry(const ImportedScene &scene)
{

    Bounds body;
    Bounds torso;
    Bounds head;
    Bounds arms;

    for (const ImportedPart &part : scene.parts)
    {
        if (isElsaCapePart(part) || isCosmeticPart(part))
            continue;

        body.include(part.mesh);
        const std::string identity = lowercaseCopy(part.name + " " + part.material_name);
        if (identity.find("dress") != std::string::npos)
            torso.include(part.mesh);
        if (identity.find("head") != std::string::npos ||
            identity.find("hair") != std::string::npos ||
            identity.find("crown") != std::string::npos)
            head.include(part.mesh);
        if (identity.find("skin") != std::string::npos ||
            identity.find("glove") != std::string::npos)
            arms.include(part.mesh);
    }

    if (!body.valid)
        throw std::runtime_error("Elsa has no rigid body parts for cape collision geometry.");
    if (!torso.valid)
        torso = body;
    if (!head.valid)
        head = body;

    const double body_height = std::max(body.upper.y() - body.lower.y(), 1e-6);
    const double center_x = 0.5 * (torso.lower.x() + torso.upper.x());
    const double center_z = 0.5 * (torso.lower.z() + torso.upper.z());
    const double torso_radius = horizontalRadius(torso, 0.035);
    const double head_radius = horizontalRadius(head, 0.030);
    const Eigen::Vector3d head_center = 0.5 * (head.lower + head.upper);

    CharacterCollisionGeometry geometry;
    geometry.spheres.push_back({head_center, head_radius});

    const double torso_lower = std::max(body.lower.y(), torso.lower.y());
    const double torso_upper = std::min(torso.upper.y(), head.lower.y() - 0.06);
    const double split = torso_lower + 0.55 * std::max(torso_upper - torso_lower, 0.1);
    geometry.capsules.push_back({{center_x, torso_lower, center_z},
                                 {center_x, split, center_z},
                                 torso_radius});
    geometry.capsules.push_back({{center_x, split - 0.08, center_z},
                                 {center_x, torso_upper, center_z},
                                 torso_radius});

    if (arms.valid)
    {
        const double arm_radius = std::max(0.12, 0.085 * body_height);
        const double arm_y_lower = arms.lower.y() - 0.05;
        const double arm_y_upper = arms.upper.y() + 0.05;
        const double arm_z = 0.5 * (arms.lower.z() + arms.upper.z());
        const double arm_extent = std::max(std::abs(arms.lower.x() - center_x),
                                           std::abs(arms.upper.x() - center_x));
        const double arm_offset = std::max(arm_radius, arm_extent - 0.55 * arm_radius);
        for (const double side : {-1.0, 1.0})
        {
            geometry.capsules.push_back({{center_x + side * arm_offset, arm_y_lower, arm_z},
                                         {center_x + side * arm_offset, arm_y_upper, arm_z},
                                         arm_radius});
        }
    }

    return geometry;
}

ProjectiveDynamicsSolver::BodyProfile makeBodyProfile(const Mesh &body, const double upper_fraction)
{
    constexpr int kHeightBins = 25;
    constexpr int kAngleBins = 24;
    constexpr double kPi = 3.14159265358979323846;
    const Eigen::Vector3d lower = body.vertices.colwise().minCoeff().transpose();
    const Eigen::Vector3d upper = body.vertices.colwise().maxCoeff().transpose();
    const double height = std::max(upper.y() - lower.y(), 1e-6);

    ProjectiveDynamicsSolver::BodyProfile profile;
    profile.center_x = 0.5 * (lower.x() + upper.x());
    profile.center_z = 0.5 * (lower.z() + upper.z());
    profile.y_min = lower.y();
    profile.y_max = lower.y() + upper_fraction * height;

    const auto angleBin = [](const int bin) { return ((bin % kAngleBins) + kAngleBins) % kAngleBins; };
    std::vector<double> radius(kHeightBins * kAngleBins, -1.0);
    const auto addSample = [&](const Eigen::Vector3d &point) {
        const double dx = point.x() - profile.center_x;
        const double dz = point.z() - profile.center_z;
        const int height_bin = std::clamp(static_cast<int>((point.y() - lower.y()) / height * kHeightBins),
                                          0, kHeightBins - 1);
        const int angle_bin = angleBin(static_cast<int>(std::floor((std::atan2(dz, dx) + kPi) / (2.0 * kPi) * kAngleBins)));
        double &bin_radius = radius[height_bin * kAngleBins + angle_bin];
        bin_radius = std::max(bin_radius, std::hypot(dx, dz));
    };

    const double spacing = 0.25 * height / kHeightBins;
    for (int face = 0; face < body.faces.rows(); ++face)
    {
        const Eigen::Vector3d a = body.vertices.row(body.faces(face, 0)).transpose();
        const Eigen::Vector3d b = body.vertices.row(body.faces(face, 1)).transpose();
        const Eigen::Vector3d c = body.vertices.row(body.faces(face, 2)).transpose();
        const double longest = std::max({(b - a).norm(), (c - b).norm(), (a - c).norm()});
        const int steps = std::max(1, static_cast<int>(std::ceil(longest / spacing)));
        for (int i = 0; i <= steps; ++i)
            for (int j = 0; i + j <= steps; ++j)
                addSample(a + (b - a) * (static_cast<double>(i) / steps) + (c - a) * (static_cast<double>(j) / steps));
    }

    for (int pass = 0; pass < kAngleBins; ++pass)
        for (int height_bin = 0; height_bin < kHeightBins; ++height_bin)
            for (int angle_bin = 0; angle_bin < kAngleBins; ++angle_bin)
            {
                double &bin_radius = radius[height_bin * kAngleBins + angle_bin];
                if (bin_radius < 0.0)
                    bin_radius = std::max(radius[height_bin * kAngleBins + angleBin(angle_bin - 1)],
                                          radius[height_bin * kAngleBins + angleBin(angle_bin + 1)]);
            }

    const double lower_y = lower.y();
    profile.radius = [radius, lower_y, height, angleBin](const double y, const double angle) {
        const double height_position = std::clamp((y - lower_y) / height * kHeightBins - 0.5, 0.0, kHeightBins - 1.0);
        const double angle_position = (angle + kPi) / (2.0 * kPi) * kAngleBins - 0.5;
        const int height_bin = std::min(static_cast<int>(height_position), kHeightBins - 2);
        const int angle_bin = static_cast<int>(std::floor(angle_position));
        const double height_weight = height_position - height_bin;
        const double angle_weight = angle_position - angle_bin;
        const auto at = [&radius, angleBin](const int h, const int a) { return radius[h * kAngleBins + angleBin(a)]; };
        return (1.0 - height_weight) * ((1.0 - angle_weight) * at(height_bin, angle_bin) +
                                        angle_weight * at(height_bin, angle_bin + 1)) +
               height_weight * ((1.0 - angle_weight) * at(height_bin + 1, angle_bin) +
                                angle_weight * at(height_bin + 1, angle_bin + 1));
    };
    return profile;
}

std::vector<int> selectAttachmentVertices(const Mesh &mesh)
{
    if (mesh.vertices.rows() == 0)
        throw std::invalid_argument("Cannot attach an empty deformable mesh.");

    const double upper = mesh.vertices.col(1).maxCoeff();
    const double lower = mesh.vertices.col(1).minCoeff();
    const double attachment_height = upper - 0.12 * std::max(upper - lower, 1e-8);
    std::vector<int> pinned_vertices;
    for (int vertex = 0; vertex < mesh.vertices.rows(); ++vertex)
    {
        if (mesh.vertices(vertex, 1) >= attachment_height)
            pinned_vertices.push_back(vertex);
    }

    if (pinned_vertices.size() < 3)
    {
        pinned_vertices.clear();
        std::vector<int> sorted_vertices(static_cast<size_t>(mesh.vertices.rows()));
        std::iota(sorted_vertices.begin(), sorted_vertices.end(), 0);
        std::sort(sorted_vertices.begin(), sorted_vertices.end(), [&mesh](const int first, const int second) {
            return mesh.vertices(first, 1) > mesh.vertices(second, 1);
        });
        for (int index = 0; index < std::min<int>(3, static_cast<int>(mesh.vertices.rows())); ++index)
            pinned_vertices.push_back(sorted_vertices[static_cast<size_t>(index)]);
    }
    return pinned_vertices;
}

}
