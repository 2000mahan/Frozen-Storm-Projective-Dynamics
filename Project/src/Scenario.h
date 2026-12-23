#pragma once

#include "Mesh.h"

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

namespace frozen_storm
{

struct ScenarioPart
{
    std::string name;
    Mesh mesh;
    Eigen::Vector3d color;
};

Mesh makeEllipsoid(const Eigen::Vector3d &center,
                   const Eigen::Vector3d &radii,
                   int slices = 24,
                   int stacks = 12);

Mesh makeCylinder(const Eigen::Vector3d &start,
                  const Eigen::Vector3d &end,
                  double radius,
                  int sides = 16);

Mesh makeFrustum(double bottom_y,
                 double top_y,
                 double bottom_radius,
                 double top_radius,
                 double center_x = 0.0,
                 double center_z = 0.0,
                 int sides = 32);

Mesh makeBox(const Eigen::Vector3d &center, const Eigen::Vector3d &half_extents);

Mesh makeCapeMesh(int columns,
                  int rows,
                  double width,
                  double height,
                  double top_y,
                  double base_z);

std::vector<ScenarioPart> makeAnnaCharacter();

}
