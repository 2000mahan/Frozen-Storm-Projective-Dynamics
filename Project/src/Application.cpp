#include <Eigen/Geometry>

#include "Application.h"
#include "CollisionGeometry.h"
#include "GltfLoader.h"
#include "SimulationConfig.h"

#include <imgui.h>
#include <polyscope/polyscope.h>
#include <polyscope/view.h>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

namespace frozen_storm
{

namespace
{

constexpr const char *kCapeName = "Elsa's Animated Outer Garment";
constexpr const char *kElsaInnerCapeName = "Elsa's Animated Inner Cape";
constexpr const char *kAnnaCapeName = "Anna's Animated Outer Cape";
constexpr const char *kSnowName = "Storm Snow";
constexpr const char *kGroundName = "Snow Ground";
constexpr const char *kCastleName = "Frozen Castle";

std::string assetPath(const std::string &relative_path)
{
    return std::string(FROZEN_STORM_PROJECT_DIR) + "/" + relative_path;
}

glm::vec3 toGlm(const Eigen::Vector3d &color)
{
    return glm::vec3(static_cast<float>(color.x()),
                     static_cast<float>(color.y()),
                     static_cast<float>(color.z()));
}

}

void Application::run()
{

    polyscope::options::autocenterStructures = false;
    polyscope::options::autoscaleStructures = false;
    polyscope::options::groundPlaneMode = polyscope::GroundPlaneMode::None;
    polyscope::options::buildGui = false;
    polyscope::options::buildDefaultGuiPanels = false;
    polyscope::options::openImGuiWindowForUserCallback = false;
    polyscope::view::windowWidth = 1440;
    polyscope::view::windowHeight = 900;

    polyscope::init();
    rebuildScenario();

    polyscope::state::userCallback = [this]() {
        updateScenario(static_cast<double>(ImGui::GetIO().DeltaTime));
        drawInterface();
    };
    polyscope::show();
}

void Application::clearScenario()
{
    for (const std::string &name : character_structure_names_)
        polyscope::removeStructure(name);
    character_structure_names_.clear();

    polyscope::removeStructure(kCapeName);
    polyscope::removeStructure(kElsaInnerCapeName);
    polyscope::removeStructure(kAnnaCapeName);
    polyscope::removeStructure(kSnowName);
    polyscope::removeStructure(kGroundName);
    polyscope::removeStructure(kCastleName);
    cape_surface_ = nullptr;
    elsa_inner_cape_surface_ = nullptr;
    anna_cape_surface_ = nullptr;
    castle_surface_ = nullptr;
    snow_cloud_ = nullptr;
    cape_solver_ready_ = false;
    elsa_inner_cape_solver_ready_ = false;
    anna_cape_solver_ready_ = false;
    garment_solver_accumulator_ = 0.0;
    has_scenario_ = false;
}

polyscope::SurfaceMesh *Application::registerImportedPart(const ImportedPart &part,
                                                          const std::string &structure_name,
                                                          const bool add_to_character_list)
{
    polyscope::SurfaceMesh *structure = polyscope::registerSurfaceMesh(structure_name,
                                                                         part.mesh.vertices,
                                                                         part.mesh.faces);
    structure->setMaterial("clay");
    structure->setSurfaceColor(toGlm(part.fallback_color));
    structure->setEdgeWidth(0.0);
    structure->setShadeStyle(polyscope::MeshShadeStyle::Smooth);

    structure->setBackFacePolicy(polyscope::BackFacePolicy::Identical);

    if (part.texture != nullptr && !part.corner_uvs.empty())
    {
        auto *parameterization = structure->addParameterizationQuantity("asset_uv",
                                                                          part.corner_uvs,
                                                                          polyscope::ParamCoordsType::UNIT);
        auto *texture_quantity = structure->addTextureColorQuantity("asset_albedo",
                                                                      *parameterization,
                                                                      static_cast<size_t>(part.texture->width),
                                                                      static_cast<size_t>(part.texture->height),
                                                                      part.texture->pixels,
                                                                      polyscope::ImageOrigin::UpperLeft);
        texture_quantity->setEnabled(true);

        if (part.texture_alpha_enabled && part.corner_alpha.size() == part.corner_uvs.size())
        {
            auto *alpha_quantity = structure->addCornerScalarQuantity("asset_alpha", part.corner_alpha);
            structure->setTransparencyQuantity(alpha_quantity);
        }
    }

    if (add_to_character_list)
        character_structure_names_.push_back(structure_name);

    return structure;
}

void Application::registerCharacter()
{

    const auto registerImportedCharacter = [this](const ImportedScene &scene,
                                                   const std::string &label,
                                                   const bool anna_asset,
                                                   Mesh &primary_garment,
                                                   polyscope::SurfaceMesh *&primary_surface,
                                                   const glm::vec3 &primary_color,
                                                   Mesh *secondary_garment,
                                                   polyscope::SurfaceMesh **secondary_surface,
                                                   const glm::vec3 &secondary_color) {
        std::array<bool, 2> garment_registered = {false, false};
        int imported_index = 0;
        for (const ImportedPart &part : scene.parts)
        {
            int garment_index = -1;
            if (anna_asset && isAnnaOuterGarment(part) && !garment_registered[0])
                garment_index = 0;
            else if (!anna_asset && isElsaOuterGarment(part) && !garment_registered[0])
                garment_index = 0;
            else if (!anna_asset && isElsaInnerGarment(part) && !garment_registered[1])
                garment_index = 1;

            const bool is_deformable_garment = garment_index >= 0;
            const std::string structure_name = is_deformable_garment
                                                   ? (garment_index == 0
                                                          ? (anna_asset ? std::string(kAnnaCapeName)
                                                                        : std::string(kCapeName))
                                                          : std::string(kElsaInnerCapeName))
                                                   : label + " / imported part " + std::to_string(imported_index);
            polyscope::SurfaceMesh *surface = registerImportedPart(part,
                                                                     structure_name,
                                                                     !is_deformable_garment);

            if (is_deformable_garment)
            {
                Mesh *garment = garment_index == 0 ? &primary_garment : secondary_garment;
                polyscope::SurfaceMesh **garment_surface = garment_index == 0
                                                              ? &primary_surface
                                                              : secondary_surface;
                const glm::vec3 &garment_color = garment_index == 0 ? primary_color : secondary_color;
                if (garment == nullptr || garment_surface == nullptr)
                    throw std::runtime_error("A deformable garment target was not provided for " + label + ".");
                *garment = part.mesh;
                *garment_surface = surface;
                (*garment_surface)->setMaterial(material_names_[material_index_]);
                (*garment_surface)->setSurfaceColor(garment_color);
                (*garment_surface)->setEdgeWidth(show_cape_wireframe_ ? 1.0 : 0.0);
                garment_registered[static_cast<size_t>(garment_index)] = true;
            }
            ++imported_index;
        }

        if (!garment_registered[0])
            throw std::runtime_error(label + " does not contain its primary deformable outer garment mesh.");
        if (!anna_asset && !garment_registered[1])
            throw std::runtime_error("Elsa does not contain its inner cape mesh.");
    };

    const ImportedScene elsa = loadGlbScene(assetPath("elsa_coronation_with_glove.glb"),
                                             2.50,
                                             {1.00, 0.36, 0.55});
    CharacterCollisionGeometry elsa_collision;
    const Mesh ground = makeSnowGround({1.65, kSnowGroundBaseHeight, -3.60}, {11.00, 0.0, 10.50});
    if (kEnableCapeCollisions)
    {
        elsa_collision = makeCharacterCollisionGeometry(elsa);
        appendImportedCollisionTriangles(elsa, elsa_collision.triangles, true);
        appendMeshCollisionTriangles(ground, elsa_collision.triangles);
    }

    const ImportedScene anna = loadGlbScene(assetPath("kh3-anna-frozen/source/kh3_anna_frozen.glb"),
                                             2.50,
                                             {2.30, 0.36, 0.85});
    if (kEnableCapeCollisions)
        appendImportedCollisionTriangles(anna, elsa_collision.triangles, false);

    ProjectiveDynamicsSolver::BodyProfile anna_body;
    for (const ImportedPart &part : anna.parts)
    {
        if (!isAnnaOuterGarment(part) &&
            lowercaseCopy(part.name + " " + part.material_name).find("dress") != std::string::npos)
        {
            anna_body = makeBodyProfile(part.mesh, 0.85);
            break;
        }
    }

    const ImportedScene castle = loadGlbScene(assetPath("frozen-castle/source/model.glb"),
                                               18.00,
                                               {1.65, 0.36, -7.20});
    if (kEnableCapeCollisions)
        appendSceneBoundsCollisionHull(castle, elsa_collision.triangles);

    registerImportedCharacter(elsa,
                              "Elsa",
                              false,
                              cape_,
                              cape_surface_,
                              glm::vec3(0.30f, 0.09f, 0.48f),
                              &elsa_inner_cape_,
                              &elsa_inner_cape_surface_,
                              glm::vec3(0.23f, 0.055f, 0.36f));
    separateCapeFromElsa(elsa, cape_);
    cape_surface_->updateVertexPositions(cape_.vertices);
    initializeGarmentSolver(cape_solver_,
                            cape_,
                            cape_surface_,
                            elsa_collision.spheres,
                            elsa_collision.capsules,
                            elsa_collision.triangles);
    cape_solver_ready_ = true;
    animated_cape_vertices_ = cape_solver_.positions();

    elsa_inner_cape_surface_->updateVertexPositions(elsa_inner_cape_.vertices);
    initializeGarmentSolver(elsa_inner_cape_solver_,
                            elsa_inner_cape_,
                            elsa_inner_cape_surface_,
                            elsa_collision.spheres,
                            elsa_collision.capsules,
                            elsa_collision.triangles);
    elsa_inner_cape_solver_ready_ = true;
    animated_elsa_inner_cape_vertices_ = elsa_inner_cape_solver_.positions();

    registerImportedCharacter(anna,
                              "Anna",
                              true,
                              anna_cape_,
                              anna_cape_surface_,
                              glm::vec3(0.48f, 0.08f, 0.12f),
                              nullptr,
                              nullptr,
                              glm::vec3(0.48f, 0.08f, 0.12f));
    initializeGarmentSolver(anna_cape_solver_,
                            anna_cape_,
                            anna_cape_surface_,
                            {},
                            {},
                            {},
                            anna_body);
    anna_cape_solver_ready_ = true;
    animated_anna_cape_vertices_ = anna_cape_solver_.positions();

    int castle_index = 0;
    for (const ImportedPart &part : castle.parts)
    {
        const std::string name = castle_index == 0
                                     ? std::string(kCastleName)
                                     : std::string(kCastleName) + " / part " + std::to_string(castle_index);
        registerImportedPart(part, name, false);
        if (castle_index == 0)
            castle_surface_ = polyscope::getSurfaceMesh(name);
        ++castle_index;
    }

    polyscope::SurfaceMesh *ground_surface = polyscope::registerSurfaceMesh(kGroundName,
                                                                               ground.vertices,
                                                                               ground.faces);
    ground_surface->setMaterial("flat");
    ground_surface->setSurfaceColor(glm::vec3(0.94f, 0.98f, 1.0f));
    ground_surface->setShadeStyle(polyscope::MeshShadeStyle::Smooth);
    ground_surface->setBackFacePolicy(polyscope::BackFacePolicy::Identical);
    ground_surface->setEdgeWidth(0.0);
}

void Application::rebuildScenario()
{
    clearScenario();
    registerCharacter();

    registerSnow();
    has_scenario_ = true;
    resetStorm();
    resetCamera();
}

void Application::resetCamera()
{

    const glm::vec3 target(1.65f, 7.80f, -0.75f);
    const glm::vec3 camera(1.65f, 8.80f, 26.50f);
    polyscope::view::lookAt(camera, target, glm::vec3(0.0f, 1.0f, 0.0f), false);
}

}
