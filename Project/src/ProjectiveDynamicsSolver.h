#pragma once

#include "Mesh.h"

#include <Eigen/Core>
#include <Eigen/Sparse>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace frozen_storm
{




class ProjectiveDynamicsSolver
{
public:
    struct CollisionSphere
    {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        double radius = 0.0;
    };

    struct CollisionCapsule
    {
        Eigen::Vector3d first = Eigen::Vector3d::Zero();
        Eigen::Vector3d second = Eigen::Vector3d::UnitY();
        double radius = 0.0;
    };

    struct CollisionTriangle
    {
        Eigen::Vector3d first = Eigen::Vector3d::Zero();
        Eigen::Vector3d second = Eigen::Vector3d::UnitX();
        Eigen::Vector3d third = Eigen::Vector3d::UnitY();
    };






    struct BodyProfile
    {
        double center_x = 0.0;
        double center_z = 0.0;
        double y_min = 0.0;
        double y_max = 0.0;
        std::function<double(double, double)> radius;
    };

    struct Settings
    {
        double time_step = 1.0 / 60.0;
        double particle_mass = 0.08;
        double edge_stiffness = 600.0;
        double bending_stiffness = 35.0;
        double damping = 0.992;
        double collision_restitution = 0.0;
        double collision_friction = 0.35;


        double collision_margin = 0.0;
        double self_collision_distance = 0.0;




        double detached_piece_tether_distance = 0.0;

        BodyProfile body_profile;
        bool collide_with_body = true;
        double ground_height = 0.30;


        std::function<double(double, double)> ground_height_function;
        bool collide_with_ground = true;




        bool enable_collisions = true;
        int iterations = 8;
    };

    void initialize(const Mesh &rest_mesh,
                    const std::vector<int> &pinned_vertices,
                    const Settings &settings);

    void reset();




    void setCollisionGeometry(const std::vector<CollisionSphere> &spheres,
                              const std::vector<CollisionCapsule> &capsules,
                              const std::vector<CollisionTriangle> &triangles = {});



    void step(const Eigen::MatrixXd &external_acceleration);


    void setCollideWithGround(bool enabled) { settings_.collide_with_ground = enabled; }

    void setCollideWithBody(bool enabled) { settings_.collide_with_body = enabled; }

    bool initialized() const { return initialized_; }
    int vertexCount() const { return static_cast<int>(positions_.rows()); }
    int edgeCount() const { return static_cast<int>(edge_constraints_.size()); }
    int bendingCount() const { return static_cast<int>(bending_constraints_.size()); }
    int pinnedCount() const { return static_cast<int>(pinned_vertices_.size()); }
    int iterations() const { return settings_.iterations; }

    const Eigen::MatrixXd &positions() const { return positions_; }
    const Eigen::MatrixXd &velocities() const { return velocities_; }

private:
    struct DistanceConstraint
    {
        int first = -1;
        int second = -1;
        double rest_length = 0.0;
        Eigen::Vector3d rest_direction = Eigen::Vector3d::Zero();
        double stiffness = 0.0;
    };

    struct CollisionHit
    {
        bool hit = false;
        double penetration = 0.0;
        Eigen::Vector3d normal = Eigen::Vector3d::UnitY();
    };

    struct SpatialCell
    {
        int x = 0;
        int y = 0;
        int z = 0;

        bool operator==(const SpatialCell &other) const
        {
            return x == other.x && y == other.y && z == other.z;
        }
    };

    struct SpatialCellHash
    {
        std::size_t operator()(const SpatialCell &cell) const noexcept
        {
            const std::size_t x = static_cast<std::size_t>(static_cast<uint32_t>(cell.x));
            const std::size_t y = static_cast<std::size_t>(static_cast<uint32_t>(cell.y));
            const std::size_t z = static_cast<std::size_t>(static_cast<uint32_t>(cell.z));
            std::size_t hash = x * static_cast<std::size_t>(0x9E3779B185EBCA87ULL);
            hash ^= y + static_cast<std::size_t>(0x9E3779B185EBCA87ULL) + (hash << 6U) + (hash >> 2U);
            hash ^= z + static_cast<std::size_t>(0xC2B2AE3D27D4EB4FULL) + (hash << 6U) + (hash >> 2U);
            return hash;
        }
    };

    using SpatialGrid = std::unordered_map<SpatialCell, std::vector<int>, SpatialCellHash>;

    bool isPinned(int vertex) const { return pinned_mask_[static_cast<size_t>(vertex)]; }
    void buildConstraints(const Mesh &rest_mesh);
    void tetherDetachedPieces(const Mesh &rest_mesh);
    void buildGlobalSystem();
    void buildSelfCollisionTopology(const Mesh &rest_mesh);
    void buildStaticCollisionGrid();
    void buildSelfCollisionGrid();
    Eigen::MatrixXd buildRightHandSide(const Eigen::MatrixXd &predicted,
                                       const std::vector<Eigen::Vector3d> &projections) const;
    CollisionHit collisionAt(const Eigen::Vector3d &position) const;
    void projectCollisions();
    void projectStaticTriangleCollisions();
    void projectSelfCollisions();
    void applyCollisionResponse();
    double groundHeightAt(const Eigen::Vector3d &position) const;
    void projectGroundCollisions();
    void projectBodyCollisions();
    void applyGroundFriction(const Eigen::MatrixXd &previous_positions);

    SpatialCell cellFor(const Eigen::Vector3d &position) const;
    static Eigen::Vector3d closestPointOnTriangle(const Eigen::Vector3d &point,
                                                   const CollisionTriangle &triangle);
    static double distanceBetweenSegments(const Eigen::Vector3d &first_start,
                                          const Eigen::Vector3d &first_end,
                                          const Eigen::Vector3d &second_start,
                                          const Eigen::Vector3d &second_end,
                                          double &first_parameter,
                                          double &second_parameter,
                                          Eigen::Vector3d &first_point,
                                          Eigen::Vector3d &second_point);

    Settings settings_;
    bool initialized_ = false;
    Eigen::MatrixXd rest_positions_;
    Eigen::MatrixXd positions_;
    Eigen::MatrixXd velocities_;
    std::vector<DistanceConstraint> edge_constraints_;
    std::vector<DistanceConstraint> bending_constraints_;
    std::vector<int> pinned_vertices_;
    std::vector<int> pinned_target_index_;
    std::vector<bool> pinned_mask_;
    Eigen::MatrixXd pinned_targets_;

    Eigen::SparseMatrix<double> global_system_;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> factorization_;
    std::vector<CollisionSphere> collision_spheres_;
    std::vector<CollisionCapsule> collision_capsules_;
    std::vector<CollisionTriangle> collision_triangles_;
    std::vector<int> large_collision_triangles_;
    SpatialGrid collision_grid_;
    SpatialGrid self_collision_grid_;
    SpatialGrid self_edge_grid_;
    std::vector<std::array<int, 3>> self_collision_triangles_;
    std::vector<std::array<int, 2>> self_collision_edges_;
    std::vector<std::unordered_set<int>> self_collision_neighbors_;
    double collision_cell_size_ = 0.25;
};

}
