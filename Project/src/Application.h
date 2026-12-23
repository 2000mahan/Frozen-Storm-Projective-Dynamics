#pragma once

#include "Mesh.h"
#include "Scenario.h"
#include "GltfLoader.h"
#include "ProjectiveDynamicsSolver.h"

#include <polyscope/surface_mesh.h>
#include <polyscope/point_cloud.h>

#include <glm/vec3.hpp>

#include <string>
#include <vector>

namespace frozen_storm
{

class Application
{
public:
    void run();

private:
    void rebuildScenario();
    void clearScenario();
    void updateScenario(double delta_time);
    void resetStorm();
    void registerCharacter();
    void initializeGarmentSolver(ProjectiveDynamicsSolver &solver,
                                 const Mesh &garment,
                                 polyscope::SurfaceMesh *surface,
                                 const std::vector<ProjectiveDynamicsSolver::CollisionSphere> &spheres,
                                 const std::vector<ProjectiveDynamicsSolver::CollisionCapsule> &capsules,
                                 const std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles,
                                 const ProjectiveDynamicsSolver::BodyProfile &body = {});
    void stepGarmentSolver(const Mesh &rest_garment,
                           ProjectiveDynamicsSolver &solver,
                           polyscope::SurfaceMesh *surface,
                           double simulation_time,
                           double phase_offset,
                           double wind_scale);
    void stepCapeSolver(double simulation_time);
    void stepElsaInnerCapeSolver(double simulation_time);
    void stepAnnaCapeSolver(double simulation_time);
    void resetCamera();
    polyscope::SurfaceMesh *registerImportedPart(const ImportedPart &part,
                                                 const std::string &structure_name,
                                                 bool add_to_character_list);
    void registerSnow();
    void drawInterface();
    void applyInterfaceStyle();
    void drawTopBar();
    void drawControlDock();
    void drawInspector();
    void drawTransportBar();
    void drawSceneTab();
    void drawSimulationTab();
    void drawAppearanceTab();

    Mesh cape_;
    Eigen::MatrixXd animated_cape_vertices_;
    ProjectiveDynamicsSolver cape_solver_;
    polyscope::SurfaceMesh *cape_surface_ = nullptr;
    Mesh elsa_inner_cape_;
    Eigen::MatrixXd animated_elsa_inner_cape_vertices_;
    ProjectiveDynamicsSolver elsa_inner_cape_solver_;
    polyscope::SurfaceMesh *elsa_inner_cape_surface_ = nullptr;
    Mesh anna_cape_;
    Eigen::MatrixXd animated_anna_cape_vertices_;
    ProjectiveDynamicsSolver anna_cape_solver_;
    polyscope::SurfaceMesh *anna_cape_surface_ = nullptr;
    polyscope::SurfaceMesh *castle_surface_ = nullptr;
    polyscope::PointCloud *snow_cloud_ = nullptr;
    std::vector<std::string> character_structure_names_;
    std::vector<glm::vec3> snow_positions_;
    std::vector<glm::vec3> snow_initial_positions_;

    double wind_strength_ = 1.45;
    double time_scale_ = 1.0;
    double storm_time_ = 0.0;
    double garment_solver_accumulator_ = 0.0;
    double cape_solver_time_step_ = 1.0 / 60.0;
    bool cape_solver_ready_ = false;
    bool elsa_inner_cape_solver_ready_ = false;
    bool anna_cape_solver_ready_ = false;
    bool storm_running_ = true;
    bool show_cape_wireframe_ = false;
    bool cloth_collision_ = true;
    bool show_snow_ = true;
    bool show_character_ = true;
    bool show_castle_ = true;
    bool style_initialized_ = false;
    bool has_scenario_ = false;
    int material_index_ = 0;
    const char *material_names_[3] = {"clay", "wax", "flat"};
};

}
