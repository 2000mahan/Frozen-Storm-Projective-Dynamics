#include <Eigen/Geometry>

#include "ProjectiveDynamicsSolver.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace frozen_storm
{

void ProjectiveDynamicsSolver::setCollisionGeometry(
    const std::vector<CollisionSphere> &spheres,
    const std::vector<CollisionCapsule> &capsules,
    const std::vector<CollisionTriangle> &triangles)
{
    for (const CollisionSphere &sphere : spheres)
    {
        if (!(sphere.radius > 0.0) || !sphere.center.allFinite())
            throw std::invalid_argument("Invalid Projective Dynamics collision sphere.");
    }
    for (const CollisionCapsule &capsule : capsules)
    {
        if (!(capsule.radius > 0.0) || !capsule.first.allFinite() || !capsule.second.allFinite() ||
            (capsule.second - capsule.first).squaredNorm() <= 1e-16)
            throw std::invalid_argument("Invalid Projective Dynamics collision capsule.");
    }
    collision_triangles_.clear();
    collision_triangles_.reserve(triangles.size());
    for (const CollisionTriangle &triangle : triangles)
    {

        if (!triangle.first.allFinite() || !triangle.second.allFinite() || !triangle.third.allFinite())
            throw std::invalid_argument("Invalid Projective Dynamics collision triangle vertices.");
        if ((triangle.second - triangle.first)
                .cross(triangle.third - triangle.first)
                .squaredNorm() <= 1e-16)
            continue;
        collision_triangles_.push_back(triangle);
    }
    collision_spheres_ = spheres;
    collision_capsules_ = capsules;
    collision_cell_size_ = std::max({0.10,
                                     2.0 * settings_.collision_margin,
                                     2.0 * settings_.self_collision_distance,
                                     0.25});
    buildStaticCollisionGrid();
}

void ProjectiveDynamicsSolver::buildSelfCollisionTopology(const Mesh &rest_mesh)
{
    self_collision_triangles_.clear();
    self_collision_edges_.clear();
    self_collision_neighbors_.assign(static_cast<size_t>(rest_positions_.rows()), {});

    std::set<std::pair<int, int>> unique_edges;
    self_collision_triangles_.reserve(static_cast<size_t>(rest_mesh.faces.rows()));
    for (int face = 0; face < rest_mesh.faces.rows(); ++face)
    {
        const int first = rest_mesh.faces(face, 0);
        const int second = rest_mesh.faces(face, 1);
        const int third = rest_mesh.faces(face, 2);
        self_collision_triangles_.push_back({first, second, third});

        const int vertices[3] = {first, second, third};
        for (int local = 0; local < 3; ++local)
        {
            const int a = vertices[local];
            const int b = vertices[(local + 1) % 3];
            const int low = std::min(a, b);
            const int high = std::max(a, b);
            if (unique_edges.emplace(low, high).second)
                self_collision_edges_.push_back({low, high});
            self_collision_neighbors_[static_cast<size_t>(a)].insert(b);
            self_collision_neighbors_[static_cast<size_t>(b)].insert(a);
        }
    }
}

ProjectiveDynamicsSolver::SpatialCell ProjectiveDynamicsSolver::cellFor(
    const Eigen::Vector3d &position) const
{
    return {static_cast<int>(std::floor(position.x() / collision_cell_size_)),
            static_cast<int>(std::floor(position.y() / collision_cell_size_)),
            static_cast<int>(std::floor(position.z() / collision_cell_size_))};
}

void ProjectiveDynamicsSolver::buildStaticCollisionGrid()
{
    collision_grid_.clear();
    large_collision_triangles_.clear();
    const double expansion = settings_.collision_margin;

    for (size_t index = 0; index < collision_triangles_.size(); ++index)
    {
        const CollisionTriangle &triangle = collision_triangles_[index];
        const Eigen::Vector3d lower = triangle.first.cwiseMin(triangle.second).cwiseMin(triangle.third) -
                                      Eigen::Vector3d::Constant(expansion);
        const Eigen::Vector3d upper = triangle.first.cwiseMax(triangle.second).cwiseMax(triangle.third) +
                                      Eigen::Vector3d::Constant(expansion);
        const SpatialCell minimum = cellFor(lower);
        const SpatialCell maximum = cellFor(upper);
        const long long cell_count = static_cast<long long>(maximum.x - minimum.x + 1) *
                                     static_cast<long long>(maximum.y - minimum.y + 1) *
                                     static_cast<long long>(maximum.z - minimum.z + 1);

        if (cell_count > 4096)
        {
            large_collision_triangles_.push_back(static_cast<int>(index));
            continue;
        }

        for (int x = minimum.x; x <= maximum.x; ++x)
            for (int y = minimum.y; y <= maximum.y; ++y)
                for (int z = minimum.z; z <= maximum.z; ++z)
                    collision_grid_[{x, y, z}].push_back(static_cast<int>(index));
    }
}

void ProjectiveDynamicsSolver::buildSelfCollisionGrid()
{
    self_collision_grid_.clear();
    self_edge_grid_.clear();
    const double expansion = settings_.self_collision_distance;
    for (size_t index = 0; index < self_collision_triangles_.size(); ++index)
    {
        const std::array<int, 3> &face = self_collision_triangles_[index];
        const Eigen::Vector3d first = positions_.row(face[0]);
        const Eigen::Vector3d second = positions_.row(face[1]);
        const Eigen::Vector3d third = positions_.row(face[2]);
        const Eigen::Vector3d lower = first.cwiseMin(second).cwiseMin(third) -
                                      Eigen::Vector3d::Constant(expansion);
        const Eigen::Vector3d upper = first.cwiseMax(second).cwiseMax(third) +
                                      Eigen::Vector3d::Constant(expansion);
        const SpatialCell minimum = cellFor(lower);
        const SpatialCell maximum = cellFor(upper);
        for (int x = minimum.x; x <= maximum.x; ++x)
            for (int y = minimum.y; y <= maximum.y; ++y)
                for (int z = minimum.z; z <= maximum.z; ++z)
                    self_collision_grid_[{x, y, z}].push_back(static_cast<int>(index));
    }

    for (size_t index = 0; index < self_collision_edges_.size(); ++index)
    {
        const std::array<int, 2> &edge = self_collision_edges_[index];
        const Eigen::Vector3d first = positions_.row(edge[0]);
        const Eigen::Vector3d second = positions_.row(edge[1]);
        const Eigen::Vector3d lower = first.cwiseMin(second) - Eigen::Vector3d::Constant(expansion);
        const Eigen::Vector3d upper = first.cwiseMax(second) + Eigen::Vector3d::Constant(expansion);
        const SpatialCell minimum = cellFor(lower);
        const SpatialCell maximum = cellFor(upper);
        for (int x = minimum.x; x <= maximum.x; ++x)
            for (int y = minimum.y; y <= maximum.y; ++y)
                for (int z = minimum.z; z <= maximum.z; ++z)
                    self_edge_grid_[{x, y, z}].push_back(static_cast<int>(index));
    }
}

Eigen::Vector3d ProjectiveDynamicsSolver::closestPointOnTriangle(
    const Eigen::Vector3d &point,
    const CollisionTriangle &triangle)
{
    const Eigen::Vector3d ab = triangle.second - triangle.first;
    const Eigen::Vector3d ac = triangle.third - triangle.first;
    const Eigen::Vector3d ap = point - triangle.first;
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0)
        return triangle.first;

    const Eigen::Vector3d bp = point - triangle.second;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3)
        return triangle.second;

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
        return triangle.first + (d1 / (d1 - d3)) * ab;

    const Eigen::Vector3d cp = point - triangle.third;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6)
        return triangle.third;

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
        return triangle.first + (d2 / (d2 - d6)) * ac;

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
        return triangle.second + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) *
                                  (triangle.third - triangle.second);

    const double denominator = 1.0 / (va + vb + vc);
    const double v = vb * denominator;
    const double w = vc * denominator;
    return triangle.first + v * ab + w * ac;
}

double ProjectiveDynamicsSolver::distanceBetweenSegments(
    const Eigen::Vector3d &first_start,
    const Eigen::Vector3d &first_end,
    const Eigen::Vector3d &second_start,
    const Eigen::Vector3d &second_end,
    double &first_parameter,
    double &second_parameter,
    Eigen::Vector3d &first_point,
    Eigen::Vector3d &second_point)
{
    constexpr double epsilon = 1e-12;
    const Eigen::Vector3d first_direction = first_end - first_start;
    const Eigen::Vector3d second_direction = second_end - second_start;
    const Eigen::Vector3d between = first_start - second_start;
    const double a = first_direction.dot(first_direction);
    const double b = first_direction.dot(second_direction);
    const double c = second_direction.dot(second_direction);
    const double d = first_direction.dot(between);
    const double e = second_direction.dot(between);
    const double denominator = a * c - b * b;

    if (a <= epsilon && c <= epsilon)
    {
        first_parameter = 0.0;
        second_parameter = 0.0;
    }
    else if (a <= epsilon)
    {
        first_parameter = 0.0;
        second_parameter = std::clamp(e / c, 0.0, 1.0);
    }
    else if (c <= epsilon)
    {
        second_parameter = 0.0;
        first_parameter = std::clamp(-d / a, 0.0, 1.0);
    }
    else if (denominator <= epsilon)
    {
        first_parameter = 0.0;
        second_parameter = std::clamp(e / c, 0.0, 1.0);
    }
    else
    {
        first_parameter = std::clamp((b * e - c * d) / denominator, 0.0, 1.0);
        second_parameter = (b * first_parameter + e) / c;
        if (second_parameter < 0.0)
        {
            second_parameter = 0.0;
            first_parameter = std::clamp(-d / a, 0.0, 1.0);
        }
        else if (second_parameter > 1.0)
        {
            second_parameter = 1.0;
            first_parameter = std::clamp((b - d) / a, 0.0, 1.0);
        }
    }

    first_point = first_start + first_parameter * first_direction;
    second_point = second_start + second_parameter * second_direction;
    return (first_point - second_point).norm();
}

ProjectiveDynamicsSolver::CollisionHit ProjectiveDynamicsSolver::collisionAt(
    const Eigen::Vector3d &position) const
{
    CollisionHit hit;
    const auto consider = [&hit](const double penetration, const Eigen::Vector3d &normal) {
        if (penetration > hit.penetration && normal.allFinite() && normal.squaredNorm() > 1e-16)
        {
            hit.hit = true;
            hit.penetration = penetration;
            hit.normal = normal.normalized();
        }
    };

    if (settings_.collide_with_ground)
    {
        const double ground_surface = groundHeightAt(position) + settings_.collision_margin;
        if (position.y() < ground_surface)
            consider(ground_surface - position.y(), Eigen::Vector3d::UnitY());
    }

    for (const CollisionSphere &sphere : collision_spheres_)
    {
        const Eigen::Vector3d offset = position - sphere.center;
        const double distance = offset.norm();
        const double collision_radius = sphere.radius + settings_.collision_margin;
        if (distance < collision_radius)
        {
            Eigen::Vector3d normal = Eigen::Vector3d::UnitY();
            if (distance > 1e-12)
                normal = offset / distance;
            consider(collision_radius - distance, normal);
        }
    }

    for (const CollisionCapsule &capsule : collision_capsules_)
    {
        const Eigen::Vector3d axis = capsule.second - capsule.first;
        const double axis_length_squared = axis.squaredNorm();
        const double parameter = std::clamp((position - capsule.first).dot(axis) /
                                                axis_length_squared,
                                            0.0,
                                            1.0);
        const Eigen::Vector3d closest = capsule.first + parameter * axis;
        const Eigen::Vector3d offset = position - closest;
        const double distance = offset.norm();
        const double collision_radius = capsule.radius + settings_.collision_margin;
        if (distance < collision_radius)
        {
            Eigen::Vector3d normal = Eigen::Vector3d::UnitY();
            if (distance > 1e-12)
                normal = offset / distance;
            consider(collision_radius - distance, normal);
        }
    }

    return hit;
}

void ProjectiveDynamicsSolver::projectStaticTriangleCollisions()
{
    if (collision_triangles_.empty() || settings_.collision_margin <= 0.0)
        return;

    const auto projectVertex = [this](const int vertex, const int triangle_index) {
        if (isPinned(vertex))
            return;

        const CollisionTriangle &triangle = collision_triangles_[static_cast<size_t>(triangle_index)];
        const Eigen::Vector3d position = positions_.row(vertex);
        const Eigen::Vector3d closest = closestPointOnTriangle(position, triangle);
        const Eigen::Vector3d difference = position - closest;
        const double distance = difference.norm();
        if (distance >= settings_.collision_margin)
            return;

        Eigen::Vector3d normal = Eigen::Vector3d::UnitY();
        if (distance > 1e-10)
            normal = difference / distance;
        else
        {
            const Eigen::Vector3d triangle_normal =
                (triangle.second - triangle.first).cross(triangle.third - triangle.first).normalized();
            const double signed_distance = (position - triangle.first).dot(triangle_normal);
            normal = signed_distance < 0.0 ? -triangle_normal : triangle_normal;
        }
        positions_.row(vertex) +=
            (settings_.collision_margin - distance + 1e-6) * normal.transpose();
    };

    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        const SpatialCell cell = cellFor(positions_.row(vertex));
        std::unordered_set<int> candidates;
        for (int x = cell.x - 1; x <= cell.x + 1; ++x)
            for (int y = cell.y - 1; y <= cell.y + 1; ++y)
                for (int z = cell.z - 1; z <= cell.z + 1; ++z)
                {
                    const auto found = collision_grid_.find({x, y, z});
                    if (found != collision_grid_.end())
                        candidates.insert(found->second.begin(), found->second.end());
                }
        candidates.insert(large_collision_triangles_.begin(), large_collision_triangles_.end());
        for (const int triangle_index : candidates)
            projectVertex(vertex, triangle_index);
    }
}

void ProjectiveDynamicsSolver::projectSelfCollisions()
{
    if (settings_.self_collision_distance <= 0.0 || positions_.rows() < 3)
        return;

    buildSelfCollisionGrid();

    for (int first = 0; first < positions_.rows(); ++first)
    {
        const SpatialCell cell = cellFor(positions_.row(first));
        std::unordered_set<int> candidates;
        for (int x = cell.x - 1; x <= cell.x + 1; ++x)
            for (int y = cell.y - 1; y <= cell.y + 1; ++y)
                for (int z = cell.z - 1; z <= cell.z + 1; ++z)
                {
                    const auto found = self_collision_grid_.find({x, y, z});
                    if (found != self_collision_grid_.end())
                    {
                        for (const int face_index : found->second)
                        {
                            const std::array<int, 3> &face =
                                self_collision_triangles_[static_cast<size_t>(face_index)];
                            candidates.insert(face[0]);
                            candidates.insert(face[1]);
                            candidates.insert(face[2]);
                        }
                    }
                }

        for (const int second : candidates)
        {
            if (second <= first ||
                self_collision_neighbors_[static_cast<size_t>(first)].count(second) != 0)
                continue;

            const Eigen::Vector3d difference = positions_.row(first) - positions_.row(second);
            const double distance = difference.norm();
            if (distance >= settings_.self_collision_distance)
                continue;

            Eigen::Vector3d normal = Eigen::Vector3d::UnitY();
            if (distance > 1e-10)
                normal = difference / distance;
            const double penetration = settings_.self_collision_distance - distance + 1e-6;
            const bool first_pinned = isPinned(first);
            const bool second_pinned = isPinned(second);
            if (first_pinned && second_pinned)
                continue;
            if (first_pinned)
                positions_.row(second) -= penetration * normal.transpose();
            else if (second_pinned)
                positions_.row(first) += penetration * normal.transpose();
            else
            {
                positions_.row(first) += 0.5 * penetration * normal.transpose();
                positions_.row(second) -= 0.5 * penetration * normal.transpose();
            }
        }
    }

    buildSelfCollisionGrid();

    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
            continue;

        const SpatialCell cell = cellFor(positions_.row(vertex));
        std::unordered_set<int> candidates;
        for (int x = cell.x - 1; x <= cell.x + 1; ++x)
            for (int y = cell.y - 1; y <= cell.y + 1; ++y)
                for (int z = cell.z - 1; z <= cell.z + 1; ++z)
                {
                    const auto found = self_collision_grid_.find({x, y, z});
                    if (found != self_collision_grid_.end())
                        candidates.insert(found->second.begin(), found->second.end());
                }

        for (const int face_index : candidates)
        {
            const std::array<int, 3> &face = self_collision_triangles_[static_cast<size_t>(face_index)];
            if (vertex == face[0] || vertex == face[1] || vertex == face[2])
                continue;

            const CollisionTriangle triangle{positions_.row(face[0]),
                                             positions_.row(face[1]),
                                             positions_.row(face[2])};
            const Eigen::Vector3d raw_normal =
                (triangle.second - triangle.first).cross(triangle.third - triangle.first);
            const double normal_length = raw_normal.norm();
            if (normal_length <= 1e-10)
                continue;

            const Eigen::Vector3d position = positions_.row(vertex);
            const Eigen::Vector3d closest = closestPointOnTriangle(position, triangle);
            const Eigen::Vector3d difference = position - closest;
            const double distance = difference.norm();
            if (distance >= settings_.self_collision_distance)
                continue;

            const Eigen::Vector3d unit_triangle_normal = raw_normal / normal_length;
            const double signed_distance = (position - triangle.first).dot(unit_triangle_normal);

            if (std::abs(signed_distance) < 1e-7)
                continue;

            Eigen::Vector3d normal = difference / std::max(distance, 1e-10);
            if (distance <= 1e-10)
                normal = signed_distance < 0.0 ? -unit_triangle_normal : unit_triangle_normal;

            const Eigen::Vector3d edge_one = triangle.second - triangle.first;
            const Eigen::Vector3d edge_two = triangle.third - triangle.first;
            const Eigen::Vector3d to_point = closest - triangle.first;
            const double denominator = edge_one.squaredNorm() * edge_two.squaredNorm() -
                                       edge_one.dot(edge_two) * edge_one.dot(edge_two);
            if (denominator <= 1e-14)
                continue;
            const double barycentric_second =
                (to_point.dot(edge_one) * edge_two.squaredNorm() -
                 to_point.dot(edge_two) * edge_one.dot(edge_two)) /
                denominator;
            const double barycentric_third =
                (to_point.dot(edge_two) * edge_one.squaredNorm() -
                 to_point.dot(edge_one) * edge_one.dot(edge_two)) /
                denominator;
            const double barycentric_first = 1.0 - barycentric_second - barycentric_third;
            const double barycentric[3] = {barycentric_first,
                                           barycentric_second,
                                           barycentric_third};

            double movable_triangle_weight = 0.0;
            for (int local = 0; local < 3; ++local)
            {
                if (!isPinned(face[local]))
                    movable_triangle_weight += std::max(0.0, barycentric[local]);
            }

            const double penetration = settings_.self_collision_distance - distance + 1e-6;
            if (movable_triangle_weight <= 1e-10)
            {
                positions_.row(vertex) += penetration * normal.transpose();
                continue;
            }

            const double denominator_weight = 1.0 + movable_triangle_weight;
            positions_.row(vertex) +=
                penetration * movable_triangle_weight / denominator_weight * normal.transpose();
            for (int local = 0; local < 3; ++local)
            {
                if (!isPinned(face[local]))
                {
                    positions_.row(face[local]) -=
                        penetration * std::max(0.0, barycentric[local]) /
                            denominator_weight * normal.transpose();
                }
            }
        }
    }

    for (size_t first_index = 0; first_index < self_collision_edges_.size(); ++first_index)
    {
        const std::array<int, 2> &first_edge = self_collision_edges_[first_index];
        const Eigen::Vector3d first_start = positions_.row(first_edge[0]);
        const Eigen::Vector3d first_end = positions_.row(first_edge[1]);
        const SpatialCell cell = cellFor(0.5 * (first_start + first_end));
        std::unordered_set<int> candidates;
        for (int x = cell.x - 1; x <= cell.x + 1; ++x)
            for (int y = cell.y - 1; y <= cell.y + 1; ++y)
                for (int z = cell.z - 1; z <= cell.z + 1; ++z)
                {
                    const auto found = self_edge_grid_.find({x, y, z});
                    if (found != self_edge_grid_.end())
                        candidates.insert(found->second.begin(), found->second.end());
                }

        for (const int second_index : candidates)
        {
            if (second_index <= static_cast<int>(first_index))
                continue;
            const std::array<int, 2> &second_edge =
                self_collision_edges_[static_cast<size_t>(second_index)];
            if (first_edge[0] == second_edge[0] || first_edge[0] == second_edge[1] ||
                first_edge[1] == second_edge[0] || first_edge[1] == second_edge[1])
                continue;

            const Eigen::Vector3d second_start = positions_.row(second_edge[0]);
            const Eigen::Vector3d second_end = positions_.row(second_edge[1]);
            double first_parameter = 0.0;
            double second_parameter = 0.0;
            Eigen::Vector3d first_point = Eigen::Vector3d::Zero();
            Eigen::Vector3d second_point = Eigen::Vector3d::Zero();
            const double distance = distanceBetweenSegments(first_start,
                                                             first_end,
                                                             second_start,
                                                             second_end,
                                                             first_parameter,
                                                             second_parameter,
                                                             first_point,
                                                             second_point);
            if (distance >= settings_.self_collision_distance)
                continue;

            Eigen::Vector3d normal = first_point - second_point;
            if (normal.norm() > 1e-10)
                normal.normalize();
            else
            {
                normal = (first_end - first_start).cross(second_end - second_start);
                if (normal.norm() <= 1e-10)
                    normal = Eigen::Vector3d::UnitY();
                else
                    normal.normalize();
            }

            const double first_weights[2] = {1.0 - first_parameter, first_parameter};
            const double second_weights[2] = {1.0 - second_parameter, second_parameter};
            double first_movable = 0.0;
            double second_movable = 0.0;
            for (int local = 0; local < 2; ++local)
            {
                if (!isPinned(first_edge[local]))
                    first_movable += first_weights[local];
                if (!isPinned(second_edge[local]))
                    second_movable += second_weights[local];
            }
            if (first_movable <= 1e-10 && second_movable <= 1e-10)
                continue;

            const double penetration = settings_.self_collision_distance - distance + 1e-6;
            const double total_movable = first_movable + second_movable;
            const double first_displacement = penetration * second_movable / total_movable;
            const double second_displacement = penetration * first_movable / total_movable;
            for (int local = 0; local < 2; ++local)
            {
                if (!isPinned(first_edge[local]) && first_movable > 1e-10)
                    positions_.row(first_edge[local]) +=
                        first_displacement * first_weights[local] / first_movable * normal.transpose();
                if (!isPinned(second_edge[local]) && second_movable > 1e-10)
                    positions_.row(second_edge[local]) -=
                        second_displacement * second_weights[local] / second_movable * normal.transpose();
            }
        }
    }
}

void ProjectiveDynamicsSolver::projectCollisions()
{
    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
            continue;
        const CollisionHit hit = collisionAt(positions_.row(vertex));
        if (hit.hit)
            positions_.row(vertex) += (hit.penetration + 1e-6) * hit.normal.transpose();
    }
}

void ProjectiveDynamicsSolver::applyCollisionResponse()
{
    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
            continue;
        const CollisionHit hit = collisionAt(positions_.row(vertex));
        if (!hit.hit)
            continue;

        Eigen::Vector3d velocity = velocities_.row(vertex).transpose();
        const double normal_velocity = velocity.dot(hit.normal);
        if (normal_velocity < 0.0)
        {
            velocity -= (1.0 + settings_.collision_restitution) * normal_velocity * hit.normal;
            const double corrected_normal_velocity = velocity.dot(hit.normal);
            const Eigen::Vector3d tangent = velocity - corrected_normal_velocity * hit.normal;
            velocity = corrected_normal_velocity * hit.normal +
                       std::max(0.0, 1.0 - settings_.collision_friction) * tangent;
            velocities_.row(vertex) = velocity.transpose();
        }
    }
}

double ProjectiveDynamicsSolver::groundHeightAt(const Eigen::Vector3d &position) const
{
    if (settings_.ground_height_function)
        return settings_.ground_height_function(position.x(), position.z());
    return settings_.ground_height;
}

void ProjectiveDynamicsSolver::projectGroundCollisions()
{

    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
            continue;
        const double ground_surface = groundHeightAt(positions_.row(vertex)) + settings_.collision_margin;
        if (positions_(vertex, 1) < ground_surface)
            positions_(vertex, 1) = ground_surface;
    }
}

void ProjectiveDynamicsSolver::projectBodyCollisions()
{

    const BodyProfile &body = settings_.body_profile;
    if (!settings_.collide_with_body || !body.radius)
        return;
    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        const double y = positions_(vertex, 1);
        if (isPinned(vertex) || y < body.y_min || y > body.y_max)
            continue;
        const double dx = positions_(vertex, 0) - body.center_x;
        const double dz = positions_(vertex, 2) - body.center_z;
        const double distance = std::hypot(dx, dz);
        if (distance < 1e-9)
            continue;
        const double surface = body.radius(y, std::atan2(dz, dx)) + settings_.collision_margin;
        if (distance < surface)
        {
            positions_(vertex, 0) = body.center_x + dx * surface / distance;
            positions_(vertex, 2) = body.center_z + dz * surface / distance;
        }
    }
}

void ProjectiveDynamicsSolver::applyGroundFriction(const Eigen::MatrixXd &previous_positions)
{

    for (int vertex = 0; vertex < positions_.rows(); ++vertex)
    {
        if (isPinned(vertex))
            continue;
        const double ground_surface = groundHeightAt(positions_.row(vertex)) + settings_.collision_margin;
        if (positions_(vertex, 1) <= ground_surface + 1e-9)
        {
            positions_(vertex, 0) -= settings_.collision_friction *
                                     (positions_(vertex, 0) - previous_positions(vertex, 0));
            positions_(vertex, 2) -= settings_.collision_friction *
                                     (positions_(vertex, 2) - previous_positions(vertex, 2));

            positions_(vertex, 1) = std::max(positions_(vertex, 1),
                                             groundHeightAt(positions_.row(vertex)) + settings_.collision_margin);
        }
    }
}

}
