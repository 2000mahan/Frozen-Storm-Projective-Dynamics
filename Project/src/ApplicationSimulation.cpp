#include "Application.h"
#include "CollisionGeometry.h"
#include "SimulationConfig.h"

#include <polyscope/point_cloud.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace frozen_storm
{

namespace
{

constexpr const char *kSnowName = "Storm Snow";

}

void Application::initializeGarmentSolver(
    ProjectiveDynamicsSolver &solver,
    const Mesh &garment,
    polyscope::SurfaceMesh *surface,
    const std::vector<ProjectiveDynamicsSolver::CollisionSphere> &spheres,
    const std::vector<ProjectiveDynamicsSolver::CollisionCapsule> &capsules,
    const std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles,
    const ProjectiveDynamicsSolver::BodyProfile &body)
{
    if (garment.vertices.rows() == 0 || surface == nullptr)
        throw std::runtime_error("Cannot initialize a garment solver before its garment is registered.");

    ProjectiveDynamicsSolver::Settings settings;
    settings.time_step = cape_solver_time_step_;
    settings.particle_mass = 0.08;
    settings.edge_stiffness = 600.0;
    settings.bending_stiffness = 42.0;
    settings.damping = 0.992;
    settings.collision_restitution = 0.0;
    settings.collision_friction = 0.35;
    settings.collision_margin = 0.035;
    settings.self_collision_distance = 0.035;

    settings.detached_piece_tether_distance = 0.02;
    settings.body_profile = body;
    settings.collide_with_body = cloth_collision_;
    settings.ground_height = 0.30;
    settings.ground_height_function = [](const double x, const double z) {
        return snowSurfaceHeight(kSnowGroundBaseHeight, x, z);
    };

    settings.collide_with_ground = cloth_collision_;
    settings.enable_collisions = kEnableCapeCollisions;
    settings.iterations = 8;
    solver.initialize(garment, selectAttachmentVertices(garment), settings);
    solver.setCollisionGeometry(spheres, capsules, triangles);
}

void Application::stepGarmentSolver(const Mesh &rest_garment,
                                    ProjectiveDynamicsSolver &solver,
                                    polyscope::SurfaceMesh *surface,
                                    const double simulation_time,
                                    const double phase_offset,
                                    const double wind_scale)
{
    if (!solver.initialized() || surface == nullptr)
        return;

    const Eigen::Vector3d lower = rest_garment.vertices.colwise().minCoeff().transpose();
    const Eigen::Vector3d upper = rest_garment.vertices.colwise().maxCoeff().transpose();
    const double width = std::max(upper.x() - lower.x(), 1e-8);
    const double height = std::max(upper.y() - lower.y(), 1e-8);
    Eigen::MatrixXd acceleration = Eigen::MatrixXd::Zero(rest_garment.vertices.rows(), 3);
    const double gust = 0.95 + 0.45 * std::sin(0.72 * simulation_time);

    for (int vertex = 0; vertex < rest_garment.vertices.rows(); ++vertex)
    {
        const Eigen::Vector3d rest = rest_garment.vertices.row(vertex);
        const double u = std::clamp((rest.x() - lower.x()) / width, 0.0, 1.0);
        const double hanging = std::clamp((upper.y() - rest.y()) / height, 0.0, 1.0);
        const double phase = phase_offset + 1.8 * simulation_time + 5.0 * u + 2.5 * hanging;
        const double local_gust = wind_scale * wind_strength_ * gust *
                                  (0.80 + 0.20 * std::sin(phase));

        acceleration.row(vertex)
            << 4.0 * local_gust * (0.22 + 0.78 * hanging) * std::sin(phase),
            -9.81,
            -2.5 * local_gust * (0.35 + 0.65 * hanging) * (0.72 + 0.28 * u);
    }

    solver.step(acceleration);
    surface->updateVertexPositions(solver.positions());
}

void Application::stepCapeSolver(const double simulation_time)
{
    stepGarmentSolver(cape_, cape_solver_, cape_surface_, simulation_time, 0.0, 1.0);
    animated_cape_vertices_ = cape_solver_.positions();
}

void Application::stepElsaInnerCapeSolver(const double simulation_time)
{
    stepGarmentSolver(elsa_inner_cape_,
                      elsa_inner_cape_solver_,
                      elsa_inner_cape_surface_,
                      simulation_time,
                      0.8,
                      0.94);
    animated_elsa_inner_cape_vertices_ = elsa_inner_cape_solver_.positions();
}

void Application::stepAnnaCapeSolver(const double simulation_time)
{
    stepGarmentSolver(anna_cape_, anna_cape_solver_, anna_cape_surface_, simulation_time, 1.9, 0.90);
    animated_anna_cape_vertices_ = anna_cape_solver_.positions();
}

void Application::registerSnow()
{
    std::mt19937 generator(2026);
    std::uniform_real_distribution<float> x_distribution(-9.00f, 12.50f);
    std::uniform_real_distribution<float> y_distribution(0.40f, 19.00f);
    std::uniform_real_distribution<float> z_distribution(-14.00f, 7.00f);

    snow_initial_positions_.clear();
    snow_initial_positions_.reserve(6000);
    for (int i = 0; i < 6000; ++i)
    {
        snow_initial_positions_.emplace_back(x_distribution(generator),
                                             y_distribution(generator),
                                             z_distribution(generator));
    }

    snow_positions_ = snow_initial_positions_;
    snow_cloud_ = polyscope::registerPointCloud(kSnowName, snow_positions_);
    snow_cloud_->setPointColor(glm::vec3(0.92f, 0.97f, 1.0f));
    snow_cloud_->setPointRadius(0.018, false);
    snow_cloud_->setMaterial("flat");
}

void Application::resetStorm()
{
    storm_time_ = 0.0;
    garment_solver_accumulator_ = 0.0;
    if (cape_solver_ready_)
    {
        cape_solver_.reset();
        animated_cape_vertices_ = cape_solver_.positions();
        if (cape_surface_ != nullptr)
            cape_surface_->updateVertexPositions(animated_cape_vertices_);
    }
    if (elsa_inner_cape_solver_ready_)
    {
        elsa_inner_cape_solver_.reset();
        animated_elsa_inner_cape_vertices_ = elsa_inner_cape_solver_.positions();
        if (elsa_inner_cape_surface_ != nullptr)
            elsa_inner_cape_surface_->updateVertexPositions(animated_elsa_inner_cape_vertices_);
    }
    if (anna_cape_solver_ready_)
    {
        anna_cape_solver_.reset();
        animated_anna_cape_vertices_ = anna_cape_solver_.positions();
        if (anna_cape_surface_ != nullptr)
            anna_cape_surface_->updateVertexPositions(animated_anna_cape_vertices_);
    }
    snow_positions_ = snow_initial_positions_;
    if (snow_cloud_ != nullptr)
        snow_cloud_->updatePointPositions(snow_positions_);
    updateScenario(0.0);
}

void Application::updateScenario(const double delta_time)
{
    if (!has_scenario_)
        return;

    const double safe_delta = std::clamp(delta_time, 0.0, 0.05);
    if (storm_running_)
        storm_time_ += safe_delta * time_scale_;

    const double time = storm_time_;
    if ((cape_solver_ready_ || elsa_inner_cape_solver_ready_ || anna_cape_solver_ready_) && storm_running_)
    {
        garment_solver_accumulator_ = std::min(garment_solver_accumulator_ + safe_delta * time_scale_, 0.25);
        int substeps = 0;
        while (garment_solver_accumulator_ >= cape_solver_time_step_ && substeps < 8)
        {
            if (cape_solver_ready_)
                stepCapeSolver(time);
            if (elsa_inner_cape_solver_ready_)
                stepElsaInnerCapeSolver(time);
            if (anna_cape_solver_ready_)
                stepAnnaCapeSolver(time);
            garment_solver_accumulator_ -= cape_solver_time_step_;
            ++substeps;
        }
    }

    if (snow_cloud_ != nullptr && storm_running_)
    {
        for (size_t i = 0; i < snow_positions_.size(); ++i)
        {
            glm::vec3 &snow = snow_positions_[i];
            snow.y -= static_cast<float>(safe_delta * (0.60 + 0.35 * wind_strength_));
            snow.x += static_cast<float>(safe_delta * (0.45 + 0.90 * wind_strength_));
            snow.z += static_cast<float>(safe_delta * (0.05 + 0.15 * wind_strength_));

            if (snow.y < 0.30f || snow.x > 12.80f)
            {
                snow = snow_initial_positions_[i];
                snow.x -= static_cast<float>(0.28 * std::fmod(storm_time_ + static_cast<double>(i), 7.0));
            }
        }
        snow_cloud_->updatePointPositions(snow_positions_);
    }

    for (const std::string &name : character_structure_names_)
    {
        if (polyscope::hasSurfaceMesh(name))
            polyscope::getSurfaceMesh(name)->setEnabled(show_character_);
    }
    if (cape_surface_ != nullptr)
        cape_surface_->setEnabled(show_character_);
    if (elsa_inner_cape_surface_ != nullptr)
        elsa_inner_cape_surface_->setEnabled(show_character_);
    if (anna_cape_surface_ != nullptr)
        anna_cape_surface_->setEnabled(show_character_);
    if (castle_surface_ != nullptr)
        castle_surface_->setEnabled(show_castle_);
    if (snow_cloud_ != nullptr)
        snow_cloud_->setEnabled(show_snow_);
}

}
