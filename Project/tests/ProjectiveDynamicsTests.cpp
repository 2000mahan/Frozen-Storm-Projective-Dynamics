#include "ProjectiveDynamicsSolver.h"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{

void require(const bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

}

int main()
{
    try
    {
        const frozen_storm::Mesh cloth = frozen_storm::makeClothMesh(7, 7, 1.2, 1.2);
        std::vector<int> pinned;
        for (int column = 0; column < 7; ++column)
            pinned.push_back(6 * 7 + column);

        frozen_storm::ProjectiveDynamicsSolver::Settings settings;
        settings.time_step = 1.0 / 60.0;
        settings.particle_mass = 0.08;
        settings.edge_stiffness = 600.0;
        settings.bending_stiffness = 35.0;
        settings.damping = 0.992;
        settings.collide_with_ground = false;
        settings.iterations = 8;

        frozen_storm::ProjectiveDynamicsSolver solver;
        solver.initialize(cloth, pinned, settings);
        require(solver.initialized(), "solver did not initialize");
        require(solver.edgeCount() > 0, "solver did not extract edge constraints");
        require(solver.bendingCount() > 0, "solver did not extract bending constraints");
        require(solver.pinnedCount() == 7, "solver did not retain all pinned vertices");

        Eigen::MatrixXd acceleration = Eigen::MatrixXd::Zero(cloth.vertices.rows(), 3);
        acceleration.col(1).setConstant(-9.81);
        const Eigen::MatrixXd initial_positions = solver.positions();
        for (int step = 0; step < 120; ++step)
            solver.step(acceleration);

        require(solver.positions().allFinite(), "solver produced non-finite positions");
        require(solver.velocities().allFinite(), "solver produced non-finite velocities");
        for (const int vertex : pinned)
            require((solver.positions().row(vertex) - initial_positions.row(vertex)).norm() < 1e-10,
                    "pinned attachment moved");

        const double initial_bottom_y = initial_positions.col(1).head(7 * 6).mean();
        const double final_bottom_y = solver.positions().col(1).head(7 * 6).mean();
        require(final_bottom_y < initial_bottom_y - 1e-3,
                "cloth did not respond to gravity");

        settings.collide_with_ground = true;
        settings.ground_height = -0.20;
        frozen_storm::ProjectiveDynamicsSolver collision_solver;
        collision_solver.initialize(cloth, pinned, settings);
        collision_solver.step(acceleration);
        require(collision_solver.positions().col(1).minCoeff() >= settings.ground_height - 1e-5,
                "ground collision allowed a particle to penetrate the floor");



        frozen_storm::Mesh static_collision_cloth = frozen_storm::makeClothMesh(5, 5, 1.0, 1.0);
        std::vector<int> static_pinned;
        for (int column = 0; column < 5; ++column)
            static_pinned.push_back(4 * 5 + column);
        frozen_storm::ProjectiveDynamicsSolver::Settings static_settings = settings;
        static_settings.collide_with_ground = false;
        static_settings.collision_margin = 0.05;
        static_settings.self_collision_distance = 0.0;
        frozen_storm::ProjectiveDynamicsSolver static_triangle_solver;
        static_triangle_solver.initialize(static_collision_cloth, static_pinned, static_settings);
        static_triangle_solver.setCollisionGeometry(
            {},
            {},
            {{{{-2.0, -2.0, 0.03}, {2.0, -2.0, 0.03}, {0.0, 2.0, 0.03}}}});
        static_triangle_solver.step(Eigen::MatrixXd::Zero(static_collision_cloth.vertices.rows(), 3));
        const int center_vertex = 2 * 5 + 2;
        require(static_triangle_solver.positions()(center_vertex, 2) <= -0.019,
                "static triangle collision allowed the cloth to remain inside the surface");



        frozen_storm::Mesh folded_cloth;
        folded_cloth.vertices.resize(6, 3);
        folded_cloth.vertices << 0.0, 0.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0;
        folded_cloth.faces.resize(2, 3);
        folded_cloth.faces << 0, 1, 2,
            3, 4, 5;
        frozen_storm::ProjectiveDynamicsSolver::Settings self_settings = settings;
        self_settings.collide_with_ground = false;
        self_settings.collision_margin = 0.0;
        self_settings.self_collision_distance = 0.10;
        self_settings.iterations = 12;
        frozen_storm::ProjectiveDynamicsSolver self_solver;
        self_solver.initialize(folded_cloth, {0, 1, 2}, self_settings);
        self_solver.setCollisionGeometry({}, {});
        self_solver.step(Eigen::MatrixXd::Zero(folded_cloth.vertices.rows(), 3));
        require((self_solver.positions().row(3) - self_solver.positions().row(0)).norm() > 0.08,
                "self collision did not separate overlapping cloth particles");




        const double cloth_bottom = cloth.vertices.col(1).minCoeff();
        const auto terrain = [cloth_bottom](const double x, const double z) {
            return cloth_bottom + 0.30 + 0.10 * x + 0.05 * z;
        };
        frozen_storm::ProjectiveDynamicsSolver::Settings ground_settings = settings;
        ground_settings.enable_collisions = false;
        ground_settings.collide_with_ground = true;
        ground_settings.collision_margin = 0.02;
        ground_settings.ground_height_function = terrain;
        frozen_storm::ProjectiveDynamicsSolver ground_solver;
        ground_solver.initialize(cloth, pinned, ground_settings);
        for (int step = 0; step < 120; ++step)
        {
            ground_solver.step(acceleration);
            const Eigen::MatrixXd &positions = ground_solver.positions();
            for (int vertex = 0; vertex < positions.rows(); ++vertex)
            {
                if (std::find(pinned.begin(), pinned.end(), vertex) != pinned.end())
                    continue;
                require(positions(vertex, 1) >=
                            terrain(positions(vertex, 0), positions(vertex, 2)) +
                                ground_settings.collision_margin - 1e-9,
                        "ground-only collision let the cloth penetrate the terrain");
            }
        }
        require(ground_solver.positions().allFinite(), "ground-only collision produced non-finite positions");




        frozen_storm::Mesh flat_cloth = frozen_storm::makeClothMesh(5, 5, 1.0, 1.0);
        flat_cloth.vertices.col(2) = flat_cloth.vertices.col(1);
        flat_cloth.vertices.col(1).setZero();
        Eigen::MatrixXd push = Eigen::MatrixXd::Zero(flat_cloth.vertices.rows(), 3);
        push.col(0).setConstant(4.0);
        push.col(1).setConstant(-9.81);
        const int flat_pin = 0;
        const auto slidingDistance = [&](const double friction) {
            frozen_storm::ProjectiveDynamicsSolver::Settings friction_settings = ground_settings;
            friction_settings.ground_height_function = nullptr;
            friction_settings.ground_height = 0.0;
            friction_settings.collision_margin = 0.0;
            friction_settings.collision_friction = friction;
            frozen_storm::ProjectiveDynamicsSolver friction_solver;
            friction_solver.initialize(flat_cloth, {flat_pin}, friction_settings);
            for (int step = 0; step < 20; ++step)
                friction_solver.step(push);
            require(friction_solver.positions().col(1).minCoeff() >= -1e-9,
                    "flat cloth sank below the ground");
            return (friction_solver.positions().col(0) - flat_cloth.vertices.col(0)).cwiseAbs().maxCoeff();
        };
        const double ice_slide = slidingDistance(0.0);
        const double sticky_slide = slidingDistance(1.0);
        require(ice_slide > 0.05, "cloth on frictionless ground did not slide under a sideways push");
        require(sticky_slide < 1e-9, "full ground friction did not stop the cloth from sliding");



        frozen_storm::Mesh two_pieces;
        two_pieces.vertices.resize(6, 3);
        two_pieces.vertices << 0.0, 1.0, 0.0,
            1.0, 1.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 1.0, 0.01,
            1.0, 1.0, 0.01,
            0.0, 0.0, 0.01;
        two_pieces.faces.resize(2, 3);
        two_pieces.faces << 0, 1, 2,
            3, 4, 5;
        Eigen::MatrixXd two_piece_gravity = Eigen::MatrixXd::Zero(6, 3);
        two_piece_gravity.col(1).setConstant(-9.81);
        const auto loosePieceDrop = [&](const double tether_distance) {
            frozen_storm::ProjectiveDynamicsSolver::Settings tether_settings = settings;
            tether_settings.collide_with_ground = false;
            tether_settings.enable_collisions = false;
            tether_settings.detached_piece_tether_distance = tether_distance;
            frozen_storm::ProjectiveDynamicsSolver tether_solver;
            tether_solver.initialize(two_pieces, {0, 1, 2}, tether_settings);
            for (int step = 0; step < 60; ++step)
                tether_solver.step(two_piece_gravity);
            return (tether_solver.positions().bottomRows(3) - two_pieces.vertices.bottomRows(3))
                .rowwise().norm().maxCoeff();
        };
        require(loosePieceDrop(0.0) > 0.5, "an untethered loose piece did not fall");
        require(loosePieceDrop(0.02) < 0.05, "a tethered loose piece fell off its pinned neighbour");




        frozen_storm::ProjectiveDynamicsSolver::Settings body_settings = settings;
        body_settings.collide_with_ground = false;
        body_settings.enable_collisions = false;
        body_settings.collision_margin = 0.01;
        body_settings.body_profile.center_x = 0.0;
        body_settings.body_profile.center_z = -0.15;
        body_settings.body_profile.y_min = -0.6;
        body_settings.body_profile.y_max = 0.4;
        body_settings.body_profile.radius = [](double, double) { return 0.2; };
        const auto deepestInsideBody = [&](const bool body_on) {
            frozen_storm::ProjectiveDynamicsSolver body_solver;
            body_solver.initialize(cloth, pinned, body_settings);
            body_solver.setCollideWithBody(body_on);
            for (int step = 0; step < 30; ++step)
                body_solver.step(acceleration);
            double deepest = 0.0;
            const Eigen::MatrixXd &positions = body_solver.positions();
            for (int vertex = 0; vertex < positions.rows(); ++vertex)
            {
                if (std::find(pinned.begin(), pinned.end(), vertex) != pinned.end() ||
                    positions(vertex, 1) < -0.6 || positions(vertex, 1) > 0.4)
                    continue;
                const double distance = std::hypot(positions(vertex, 0), positions(vertex, 2) + 0.15);
                deepest = std::max(deepest, 0.2 + body_settings.collision_margin - distance);
            }
            return deepest;
        };
        require(deepestInsideBody(true) < 1e-9, "body profile collision left the cloth inside the body");
        require(deepestInsideBody(false) > 0.05, "cloth was not inside the body without the collider");

        std::cout << "FROZEN_STORM Projective Dynamics tests passed.\n";
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "Projective Dynamics test failure: " << error.what() << '\n';
        return 1;
    }
}
