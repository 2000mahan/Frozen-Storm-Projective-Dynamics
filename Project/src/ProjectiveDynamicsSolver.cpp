#include <Eigen/Geometry>

#include "ProjectiveDynamicsSolver.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

namespace frozen_storm
{

void ProjectiveDynamicsSolver::initialize(const Mesh &rest_mesh,
                                          const std::vector<int> &pinned_vertices,
                                          const Settings &settings)
{
    if (rest_mesh.vertices.rows() == 0 || rest_mesh.vertices.cols() != 3)
        throw std::invalid_argument("Projective Dynamics needs a non-empty 3D vertex matrix.");
    if (rest_mesh.faces.rows() == 0 || rest_mesh.faces.cols() != 3)
        throw std::invalid_argument("Projective Dynamics needs triangle faces to build edge constraints.");
    if (!(settings.time_step > 0.0) || !(settings.particle_mass > 0.0) ||
        !(settings.edge_stiffness > 0.0) || settings.bending_stiffness < 0.0 ||
        settings.damping < 0.0 || settings.damping > 1.0 ||
        settings.collision_restitution < 0.0 || settings.collision_restitution > 1.0 ||
        settings.collision_friction < 0.0 || settings.collision_friction > 1.0 ||
        settings.collision_margin < 0.0 || settings.self_collision_distance < 0.0 ||
        settings.detached_piece_tether_distance < 0.0 ||
        settings.iterations < 1)
        throw std::invalid_argument("Invalid Projective Dynamics settings.");

    settings_ = settings;
    rest_positions_ = rest_mesh.vertices;
    positions_ = rest_positions_;
    velocities_ = Eigen::MatrixXd::Zero(rest_positions_.rows(), 3);

    pinned_vertices_.clear();
    pinned_target_index_.assign(static_cast<size_t>(rest_positions_.rows()), -1);
    pinned_mask_.assign(static_cast<size_t>(rest_positions_.rows()), false);
    for (const int vertex : pinned_vertices)
    {
        if (vertex < 0 || vertex >= rest_positions_.rows())
            throw std::invalid_argument("A pinned Projective Dynamics vertex is out of bounds.");
        if (!pinned_mask_[static_cast<size_t>(vertex)])
        {
            pinned_mask_[static_cast<size_t>(vertex)] = true;
            pinned_target_index_[static_cast<size_t>(vertex)] = static_cast<int>(pinned_vertices_.size());
            pinned_vertices_.push_back(vertex);
        }
    }
    if (pinned_vertices_.empty())
        throw std::invalid_argument("Projective Dynamics needs at least one attachment vertex.");

    pinned_targets_.resize(static_cast<int>(pinned_vertices_.size()), 3);
    for (size_t index = 0; index < pinned_vertices_.size(); ++index)
        pinned_targets_.row(static_cast<int>(index)) = rest_positions_.row(pinned_vertices_[index]);

    buildConstraints(rest_mesh);
    tetherDetachedPieces(rest_mesh);
    buildSelfCollisionTopology(rest_mesh);
    if (edge_constraints_.empty())
        throw std::invalid_argument("Projective Dynamics needs at least one non-zero edge constraint.");
    buildGlobalSystem();
    initialized_ = true;
}

void ProjectiveDynamicsSolver::reset()
{
    if (!initialized_)
        return;
    positions_ = rest_positions_;
    velocities_.setZero();
}

void ProjectiveDynamicsSolver::buildConstraints(const Mesh &rest_mesh)
{
    edge_constraints_.clear();
    bending_constraints_.clear();
    std::set<std::pair<int, int>> unique_edges;
    std::map<std::pair<int, int>, std::vector<int>> edge_opposites;

    for (int face = 0; face < rest_mesh.faces.rows(); ++face)
    {
        const int vertices[3] = {rest_mesh.faces(face, 0),
                                 rest_mesh.faces(face, 1),
                                 rest_mesh.faces(face, 2)};
        for (int local_edge = 0; local_edge < 3; ++local_edge)
        {
            int first = vertices[local_edge];
            int second = vertices[(local_edge + 1) % 3];
            if (first == second || first < 0 || second < 0 ||
                first >= rest_positions_.rows() || second >= rest_positions_.rows())
                throw std::invalid_argument("Triangle contains an invalid Projective Dynamics edge.");
            if (first > second)
                std::swap(first, second);
            unique_edges.emplace(first, second);
        }

        for (int local_edge = 0; local_edge < 3; ++local_edge)
        {
            int first = vertices[local_edge];
            int second = vertices[(local_edge + 1) % 3];
            if (first > second)
                std::swap(first, second);
            edge_opposites[{first, second}].push_back(vertices[3 - local_edge - 1]);
        }
    }

    const auto addConstraint = [this](const int first,
                                      const int second,
                                      const double stiffness,
                                      std::vector<DistanceConstraint> &destination) {
        if (stiffness <= 0.0 || first == second)
            return;
        const Eigen::Vector3d rest_edge = rest_positions_.row(first) - rest_positions_.row(second);
        const double length = rest_edge.norm();
        if (length <= 1e-12)
            return;
        DistanceConstraint constraint;
        constraint.first = first;
        constraint.second = second;
        constraint.rest_length = length;
        constraint.rest_direction = rest_edge / length;
        constraint.stiffness = stiffness;
        destination.push_back(constraint);
    };

    edge_constraints_.reserve(unique_edges.size());
    for (const auto &[first, second] : unique_edges)
        addConstraint(first, second, settings_.edge_stiffness, edge_constraints_);

    if (settings_.bending_stiffness > 0.0)
    {
        std::set<std::pair<int, int>> unique_bending_pairs;
        for (const auto &edge_data : edge_opposites)
        {
            const std::vector<int> &opposites = edge_data.second;
            if (opposites.size() < 2)
                continue;
            const int first = std::min(opposites[0], opposites[1]);
            const int second = std::max(opposites[0], opposites[1]);
            if (first != second && unique_bending_pairs.emplace(first, second).second)
                addConstraint(first, second, settings_.bending_stiffness, bending_constraints_);
        }
    }
}

void ProjectiveDynamicsSolver::tetherDetachedPieces(const Mesh &rest_mesh)
{
    const double reach = settings_.detached_piece_tether_distance;
    if (reach <= 0.0)
        return;

    const int vertex_count = static_cast<int>(rest_positions_.rows());
    std::vector<int> piece(static_cast<size_t>(vertex_count));
    std::iota(piece.begin(), piece.end(), 0);
    const std::function<int(int)> root = [&](const int vertex) {
        return piece[vertex] == vertex ? vertex : piece[vertex] = root(piece[vertex]);
    };
    for (int face = 0; face < rest_mesh.faces.rows(); ++face)
        for (int corner = 1; corner < 3; ++corner)
            piece[root(rest_mesh.faces(face, corner))] = root(rest_mesh.faces(face, 0));
    std::vector<bool> anchored(static_cast<size_t>(vertex_count), false);
    for (const int vertex : pinned_vertices_)
        anchored[root(vertex)] = true;

    const auto cellOf = [reach](const Eigen::Vector3d &position) {
        return SpatialCell{static_cast<int>(std::floor(position.x() / reach)),
                           static_cast<int>(std::floor(position.y() / reach)),
                           static_cast<int>(std::floor(position.z() / reach))};
    };
    SpatialGrid grid;
    for (int vertex = 0; vertex < vertex_count; ++vertex)
        grid[cellOf(rest_positions_.row(vertex))].push_back(vertex);

    std::set<std::pair<int, int>> tethered;
    for (int vertex = 0; vertex < vertex_count; ++vertex)
    {
        if (anchored[root(vertex)])
            continue;
        const Eigen::Vector3d position = rest_positions_.row(vertex);
        const SpatialCell cell = cellOf(position);
        int nearest = -1;
        double nearest_distance = reach;
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz)
                {
                    const auto found = grid.find({cell.x + dx, cell.y + dy, cell.z + dz});
                    if (found == grid.end())
                        continue;
                    for (const int other : found->second)
                    {
                        const double distance = (rest_positions_.row(other).transpose() - position).norm();
                        if (root(other) != root(vertex) && distance <= nearest_distance)
                        {
                            nearest = other;
                            nearest_distance = distance;
                        }
                    }
                }
        if (nearest < 0 || !tethered.emplace(std::min(vertex, nearest), std::max(vertex, nearest)).second)
            continue;

        DistanceConstraint tether;
        tether.first = vertex;
        tether.second = nearest;
        tether.rest_length = nearest_distance;
        if (nearest_distance > 1e-12)
            tether.rest_direction = (position - rest_positions_.row(nearest).transpose()) / nearest_distance;
        tether.stiffness = settings_.edge_stiffness;
        edge_constraints_.push_back(tether);
    }
}

void ProjectiveDynamicsSolver::buildGlobalSystem()
{

    const int degrees_of_freedom = rest_positions_.rows();
    global_system_.resize(degrees_of_freedom, degrees_of_freedom);

    const double inertia_weight = settings_.particle_mass /
                                  (settings_.time_step * settings_.time_step);
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(static_cast<size_t>(degrees_of_freedom) +
                     (edge_constraints_.size() + bending_constraints_.size()) * 4);

    for (int vertex = 0; vertex < rest_positions_.rows(); ++vertex)
        triplets.emplace_back(vertex, vertex, isPinned(vertex) ? 1.0 : inertia_weight);

    const auto addConstraintToSystem = [this, &triplets](const DistanceConstraint &constraint) {
        if (!isPinned(constraint.first))
            triplets.emplace_back(constraint.first, constraint.first, constraint.stiffness);
        if (!isPinned(constraint.second))
            triplets.emplace_back(constraint.second, constraint.second, constraint.stiffness);

        if (!isPinned(constraint.first) && !isPinned(constraint.second))
        {
            triplets.emplace_back(constraint.first, constraint.second, -constraint.stiffness);
            triplets.emplace_back(constraint.second, constraint.first, -constraint.stiffness);
        }
    };

    for (const DistanceConstraint &constraint : edge_constraints_)
        addConstraintToSystem(constraint);
    for (const DistanceConstraint &constraint : bending_constraints_)
        addConstraintToSystem(constraint);

    global_system_.setFromTriplets(triplets.begin(), triplets.end());
    factorization_.compute(global_system_);
    if (factorization_.info() != Eigen::Success)
        throw std::runtime_error("Projective Dynamics failed to factorize its global system.");
}

Eigen::MatrixXd ProjectiveDynamicsSolver::buildRightHandSide(
    const Eigen::MatrixXd &predicted,
    const std::vector<Eigen::Vector3d> &projections) const
{
    Eigen::MatrixXd right_hand_side = Eigen::MatrixXd::Zero(rest_positions_.rows(), 3);
    const double inertia_weight = settings_.particle_mass /
                                  (settings_.time_step * settings_.time_step);

    for (int vertex = 0; vertex < rest_positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
        {
            const int target_index = pinned_target_index_[static_cast<size_t>(vertex)];
            right_hand_side.row(vertex) = pinned_targets_.row(target_index);
        }
        else
            right_hand_side.row(vertex) = inertia_weight * predicted.row(vertex);
    }

    const auto addConstraintToRightHandSide = [this, &right_hand_side](
                                                   const DistanceConstraint &constraint,
                                                   const Eigen::Vector3d &projection) {
        for (int coordinate = 0; coordinate < 3; ++coordinate)
        {
            if (!isPinned(constraint.first))
            {
                right_hand_side(constraint.first, coordinate) +=
                    constraint.stiffness * projection[coordinate];
                if (isPinned(constraint.second))
                {
                    const int target_index = pinned_target_index_[static_cast<size_t>(constraint.second)];
                    right_hand_side(constraint.first, coordinate) +=
                        constraint.stiffness * pinned_targets_(target_index, coordinate);
                }
            }
            if (!isPinned(constraint.second))
            {
                right_hand_side(constraint.second, coordinate) -=
                    constraint.stiffness * projection[coordinate];
                if (isPinned(constraint.first))
                {
                    const int target_index = pinned_target_index_[static_cast<size_t>(constraint.first)];
                    right_hand_side(constraint.second, coordinate) +=
                        constraint.stiffness * pinned_targets_(target_index, coordinate);
                }
            }
        }
    };

    for (size_t edge_index = 0; edge_index < edge_constraints_.size(); ++edge_index)
    {
        addConstraintToRightHandSide(edge_constraints_[edge_index], projections[edge_index]);
    }
    for (size_t bending_index = 0; bending_index < bending_constraints_.size(); ++bending_index)
        addConstraintToRightHandSide(bending_constraints_[bending_index],
                                     projections[edge_constraints_.size() + bending_index]);

    return right_hand_side;
}

void ProjectiveDynamicsSolver::step(const Eigen::MatrixXd &external_acceleration)
{
    if (!initialized_)
        throw std::logic_error("Projective Dynamics step called before initialize().");
    if (external_acceleration.rows() != positions_.rows() || external_acceleration.cols() != 3 ||
        !external_acceleration.allFinite())
        throw std::invalid_argument("External acceleration does not match the solver vertex count.");

    const double time_step = settings_.time_step;
    const Eigen::MatrixXd previous_positions = positions_;
    const Eigen::MatrixXd predicted = positions_ + time_step * velocities_ +
                                      time_step * time_step * external_acceleration;
    const size_t constraint_count = edge_constraints_.size() + bending_constraints_.size();
    std::vector<Eigen::Vector3d> projections(constraint_count, Eigen::Vector3d::Zero());

    for (int iteration = 0; iteration < settings_.iterations; ++iteration)
    {
        const auto projectConstraint = [this, &projections](const DistanceConstraint &constraint,
                                                             const size_t constraint_index) {
            const Eigen::Vector3d current_edge = positions_.row(constraint.first) -
                                                  positions_.row(constraint.second);
            const double current_length = current_edge.norm();
            if (current_length > 1e-12)
                projections[constraint_index] = (constraint.rest_length / current_length) * current_edge;
            else
                projections[constraint_index] = constraint.rest_length * constraint.rest_direction;
        };

        for (size_t edge_index = 0; edge_index < edge_constraints_.size(); ++edge_index)
            projectConstraint(edge_constraints_[edge_index], edge_index);
        for (size_t bending_index = 0; bending_index < bending_constraints_.size(); ++bending_index)
            projectConstraint(bending_constraints_[bending_index], edge_constraints_.size() + bending_index);

        const Eigen::MatrixXd right_hand_side = buildRightHandSide(predicted, projections);
        Eigen::MatrixXd solution(positions_.rows(), 3);
        for (int coordinate = 0; coordinate < 3; ++coordinate)
        {
            const Eigen::VectorXd coordinate_solution = factorization_.solve(right_hand_side.col(coordinate));
            if (factorization_.info() != Eigen::Success || !coordinate_solution.allFinite())
                throw std::runtime_error("Projective Dynamics global solve failed.");
            solution.col(coordinate) = coordinate_solution;
        }
        positions_ = solution;
        if (settings_.enable_collisions)
        {
            projectCollisions();
            projectStaticTriangleCollisions();

            if (iteration == settings_.iterations - 1)
                projectSelfCollisions();
        }
        else if (settings_.collide_with_ground)
        {
            projectGroundCollisions();
        }
        projectBodyCollisions();
    }

    if (!settings_.enable_collisions && settings_.collide_with_ground)
        applyGroundFriction(previous_positions);

    velocities_ = (positions_ - previous_positions) / time_step;
    velocities_ *= settings_.damping;
    for (const int vertex : pinned_vertices_)
    {
        positions_.row(vertex) = pinned_targets_.row(pinned_target_index_[static_cast<size_t>(vertex)]);
        velocities_.row(vertex).setZero();
    }
    if (settings_.enable_collisions)
        applyCollisionResponse();
}

}
