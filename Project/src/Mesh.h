#pragma once

#include <Eigen/Core>

namespace frozen_storm
{

struct Mesh
{
    Eigen::MatrixXd vertices;
    Eigen::MatrixXi faces;
};





Mesh makeClothMesh(int vertices_x = 31,
                   int vertices_y = 31,
                   double width = 1.0,
                   double height = 1.0);

}
