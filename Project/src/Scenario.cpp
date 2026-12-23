#include "Scenario.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace frozen_storm
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

void validateResolution(const int slices, const int stacks)
{
    if (slices < 3 || stacks < 2)
        throw std::invalid_argument("Scenario primitives need at least three slices and two stacks.");
}

}

Mesh makeEllipsoid(const Eigen::Vector3d &center,
                   const Eigen::Vector3d &radii,
                   const int slices,
                   const int stacks)
{
    validateResolution(slices, stacks);
    if ((radii.array() <= 0.0).any())
        throw std::invalid_argument("Ellipsoid radii must be positive.");

    Mesh mesh;
    mesh.vertices.resize((stacks + 1) * (slices + 1), 3);
    mesh.faces.resize(stacks * slices * 2, 3);

    for (int stack = 0; stack <= stacks; ++stack)
    {
        const double phi = kPi * static_cast<double>(stack) / stacks;
        const double sin_phi = std::sin(phi);
        const double cos_phi = std::cos(phi);

        for (int slice = 0; slice <= slices; ++slice)
        {
            const double theta = 2.0 * kPi * static_cast<double>(slice) / slices;
            mesh.vertices.row(stack * (slices + 1) + slice)
                << center.x() + radii.x() * sin_phi * std::cos(theta),
                center.y() + radii.y() * cos_phi,
                center.z() + radii.z() * sin_phi * std::sin(theta);
        }
    }

    int face = 0;
    for (int stack = 0; stack < stacks; ++stack)
    {
        for (int slice = 0; slice < slices; ++slice)
        {
            const int current = stack * (slices + 1) + slice;
            const int next = current + slices + 1;
            mesh.faces.row(face++) << current, next, next + 1;
            mesh.faces.row(face++) << current, next + 1, current + 1;
        }
    }

    return mesh;
}

Mesh makeCylinder(const Eigen::Vector3d &start,
                  const Eigen::Vector3d &end,
                  const double radius,
                  const int sides)
{
    if (radius <= 0.0 || sides < 3)
        throw std::invalid_argument("Cylinder radius and resolution must be positive.");

    const Eigen::Vector3d axis = end - start;
    const double length = axis.norm();
    if (length <= 1e-8)
        throw std::invalid_argument("Cylinder endpoints must be different.");

    const Eigen::Vector3d direction = axis / length;
    Eigen::Vector3d reference = std::abs(direction.y()) < 0.9
                                    ? Eigen::Vector3d::UnitY()
                                    : Eigen::Vector3d::UnitX();
    Eigen::Vector3d u = direction.cross(reference).normalized();
    Eigen::Vector3d v = direction.cross(u).normalized();

    Mesh mesh;
    mesh.vertices.resize(2 * sides + 2, 3);
    mesh.faces.resize(4 * sides, 3);

    for (int side = 0; side < sides; ++side)
    {
        const double angle = 2.0 * kPi * static_cast<double>(side) / sides;
        const Eigen::Vector3d offset = radius * (std::cos(angle) * u + std::sin(angle) * v);
        mesh.vertices.row(side) = start + offset;
        mesh.vertices.row(sides + side) = end + offset;
    }

    mesh.vertices.row(2 * sides) = start;
    mesh.vertices.row(2 * sides + 1) = end;

    int face = 0;
    for (int side = 0; side < sides; ++side)
    {
        const int next = (side + 1) % sides;
        mesh.faces.row(face++) << side, next, sides + next;
        mesh.faces.row(face++) << side, sides + next, sides + side;
        mesh.faces.row(face++) << 2 * sides, next, side;
        mesh.faces.row(face++) << 2 * sides + 1, sides + side, sides + next;
    }

    return mesh;
}

Mesh makeFrustum(const double bottom_y,
                 const double top_y,
                 const double bottom_radius,
                 const double top_radius,
                 const double center_x,
                 const double center_z,
                 const int sides)
{
    if (bottom_radius <= 0.0 || top_radius <= 0.0 || sides < 3 || top_y <= bottom_y)
        throw std::invalid_argument("Frustum dimensions are invalid.");

    Mesh mesh;
    mesh.vertices.resize(2 * sides + 2, 3);
    mesh.faces.resize(4 * sides, 3);

    for (int side = 0; side < sides; ++side)
    {
        const double angle = 2.0 * kPi * static_cast<double>(side) / sides;
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        mesh.vertices.row(side) << center_x + bottom_radius * c, bottom_y, center_z + bottom_radius * s;
        mesh.vertices.row(sides + side) << center_x + top_radius * c, top_y, center_z + top_radius * s;
    }

    mesh.vertices.row(2 * sides) << center_x, bottom_y, center_z;
    mesh.vertices.row(2 * sides + 1) << center_x, top_y, center_z;

    int face = 0;
    for (int side = 0; side < sides; ++side)
    {
        const int next = (side + 1) % sides;
        mesh.faces.row(face++) << side, next, sides + next;
        mesh.faces.row(face++) << side, sides + next, sides + side;
        mesh.faces.row(face++) << 2 * sides, side, next;
        mesh.faces.row(face++) << 2 * sides + 1, sides + next, sides + side;
    }

    return mesh;
}

Mesh makeBox(const Eigen::Vector3d &center, const Eigen::Vector3d &half_extents)
{
    if ((half_extents.array() <= 0.0).any())
        throw std::invalid_argument("Box half-extents must be positive.");

    const double x = half_extents.x();
    const double y = half_extents.y();
    const double z = half_extents.z();

    Mesh mesh;
    mesh.vertices.resize(8, 3);
    mesh.vertices << center.x() - x, center.y() - y, center.z() - z,
        center.x() + x, center.y() - y, center.z() - z,
        center.x() + x, center.y() + y, center.z() - z,
        center.x() - x, center.y() + y, center.z() - z,
        center.x() - x, center.y() - y, center.z() + z,
        center.x() + x, center.y() - y, center.z() + z,
        center.x() + x, center.y() + y, center.z() + z,
        center.x() - x, center.y() + y, center.z() + z;

    mesh.faces.resize(12, 3);
    mesh.faces << 0, 1, 2,
        0, 2, 3,
        4, 6, 5,
        4, 7, 6,
        0, 4, 5,
        0, 5, 1,
        1, 5, 6,
        1, 6, 2,
        2, 6, 7,
        2, 7, 3,
        3, 7, 4,
        3, 4, 0;
    return mesh;
}

Mesh makeCapeMesh(const int columns,
                  const int rows,
                  const double width,
                  const double height,
                  const double top_y,
                  const double base_z)
{
    if (columns < 2 || rows < 2 || width <= 0.0 || height <= 0.0)
        throw std::invalid_argument("Cape dimensions and resolution are invalid.");

    Mesh mesh;
    mesh.vertices.resize(columns * rows, 3);
    mesh.faces.resize(2 * (columns - 1) * (rows - 1), 3);

    for (int row = 0; row < rows; ++row)
    {
        const double v = static_cast<double>(row) / (rows - 1);
        for (int column = 0; column < columns; ++column)
        {
            const double u = static_cast<double>(column) / (columns - 1);
            mesh.vertices.row(row * columns + column)
                << width * (u - 0.5), top_y - height * v, base_z;
        }
    }

    int face = 0;
    for (int row = 0; row < rows - 1; ++row)
    {
        for (int column = 0; column < columns - 1; ++column)
        {
            const int top_left = row * columns + column;
            const int top_right = top_left + 1;
            const int bottom_left = top_left + columns;
            const int bottom_right = bottom_left + 1;
            mesh.faces.row(face++) << top_left, bottom_left, top_right;
            mesh.faces.row(face++) << top_right, bottom_left, bottom_right;
        }
    }

    return mesh;
}

std::vector<ScenarioPart> makeAnnaCharacter()
{
    const Eigen::Vector3d hair(0.07, 0.025, 0.020);
    const Eigen::Vector3d skin(0.88, 0.56, 0.43);
    const Eigen::Vector3d dress(0.035, 0.16, 0.24);
    const Eigen::Vector3d dress_light(0.10, 0.34, 0.43);
    const Eigen::Vector3d cape_trim(0.72, 0.48, 0.90);
    const Eigen::Vector3d boot(0.035, 0.045, 0.065);
    const Eigen::Vector3d eye(0.012, 0.010, 0.015);
    const Eigen::Vector3d lip(0.42, 0.055, 0.060);

    std::vector<ScenarioPart> parts;
    auto add = [&parts](const std::string &name, Mesh mesh, const Eigen::Vector3d &color) {
        parts.push_back({name, std::move(mesh), color});
    };




    add("Anna hair cap", makeEllipsoid({0.0, 2.32, -0.045}, {0.245, 0.31, 0.19}), hair);
    add("Anna face", makeEllipsoid({0.0, 2.34, 0.095}, {0.19, 0.235, 0.17}), skin);
    add("Anna left hair lock", makeEllipsoid({-0.205, 2.24, 0.015}, {0.075, 0.25, 0.085}), hair);
    add("Anna right hair lock", makeEllipsoid({0.205, 2.24, 0.015}, {0.075, 0.25, 0.085}), hair);
    add("Anna left braid", makeCylinder({-0.235, 2.25, -0.015}, {-0.29, 1.78, -0.015}, 0.055), hair);
    add("Anna right braid", makeCylinder({0.235, 2.25, -0.015}, {0.29, 1.78, -0.015}, 0.055), hair);
    add("Anna left braid tie", makeEllipsoid({-0.29, 1.78, -0.015}, {0.07, 0.055, 0.07}), cape_trim);
    add("Anna right braid tie", makeEllipsoid({0.29, 1.78, -0.015}, {0.07, 0.055, 0.07}), cape_trim);

    add("Anna left eye", makeEllipsoid({-0.075, 2.38, 0.255}, eye), Eigen::Vector3d(0.015, 0.010, 0.012));
    add("Anna right eye", makeEllipsoid({0.075, 2.38, 0.255}, eye), Eigen::Vector3d(0.015, 0.010, 0.012));
    add("Anna nose", makeEllipsoid({0.0, 2.315, 0.265}, {0.025, 0.035, 0.035}), skin);
    add("Anna smile", makeEllipsoid({0.0, 2.245, 0.258}, {0.045, 0.014, 0.012}), lip);

    add("Anna dress skirt", makeFrustum(0.62, 1.64, 0.50, 0.255), dress);
    add("Anna dress bodice", makeFrustum(1.48, 1.87, 0.275, 0.205), dress_light);
    add("Anna belt", makeFrustum(1.43, 1.53, 0.30, 0.30), cape_trim);
    add("Anna left sleeve", makeCylinder({-0.22, 1.78, 0.0}, {-0.36, 1.46, 0.02}, 0.095), dress_light);
    add("Anna right sleeve", makeCylinder({0.22, 1.78, 0.0}, {0.36, 1.46, 0.02}, 0.095), dress_light);
    add("Anna left hand", makeEllipsoid({-0.38, 1.39, 0.025}, {0.075, 0.085, 0.075}), skin);
    add("Anna right hand", makeEllipsoid({0.38, 1.39, 0.025}, {0.075, 0.085, 0.075}), skin);
    add("Anna left boot", makeEllipsoid({-0.18, 0.48, 0.015}, {0.13, 0.25, 0.15}), boot);
    add("Anna right boot", makeEllipsoid({0.18, 0.48, 0.015}, {0.13, 0.25, 0.15}), boot);


    add("Anna cape collar", makeCylinder({-0.27, 1.82, -0.205}, {0.27, 1.82, -0.205}, 0.035), cape_trim);
    add("Anna cape clasp", makeEllipsoid({0.0, 1.82, -0.22}, {0.075, 0.075, 0.035}), cape_trim);

    return parts;
}

}
