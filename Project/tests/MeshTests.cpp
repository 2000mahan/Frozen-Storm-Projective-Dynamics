#include "Mesh.h"

#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <stdexcept>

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
        const frozen_storm::Mesh mesh = frozen_storm::makeClothMesh(4, 3, 2.0, 1.0);

        require(mesh.vertices.rows() == 12, "unexpected vertex count");
        require(mesh.vertices.cols() == 3, "unexpected vertex dimension");
        require(mesh.faces.rows() == 12, "unexpected face count");
        require(mesh.faces.cols() == 3, "unexpected face dimension");
        require(mesh.vertices.allFinite(), "mesh contains non-finite vertices");

        require((mesh.vertices.row(0) - Eigen::RowVector3d(-1.0, -0.5, 0.0)).norm() < 1e-12,
                "incorrect lower-left vertex");
        require((mesh.vertices.row(11) - Eigen::RowVector3d(1.0, 0.5, 0.0)).norm() < 1e-12,
                "incorrect upper-right vertex");

        const Eigen::Vector3d edge_a = mesh.vertices.row(mesh.faces(0, 1)) - mesh.vertices.row(mesh.faces(0, 0));
        const Eigen::Vector3d edge_b = mesh.vertices.row(mesh.faces(0, 2)) - mesh.vertices.row(mesh.faces(0, 0));
        require(edge_a.cross(edge_b).z() > 0.0, "cloth faces must face +Z");

        bool rejected = false;
        try
        {
            (void)frozen_storm::makeClothMesh(1, 4, 1.0, 1.0);
        }
        catch (const std::invalid_argument &)
        {
            rejected = true;
        }
        require(rejected, "invalid resolution should be rejected");

        std::cout << "FROZEN_STORM mesh tests passed.\n";
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "Mesh test failure: " << error.what() << '\n';
        return 1;
    }
}
