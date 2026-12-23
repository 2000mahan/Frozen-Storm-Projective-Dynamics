#include "Mesh.h"

#include <stdexcept>

namespace frozen_storm
{

Mesh makeClothMesh(const int vertices_x,
                   const int vertices_y,
                   const double width,
                   const double height)
{
    if (vertices_x < 2 || vertices_y < 2)
        throw std::invalid_argument("A cloth needs at least two vertices per axis.");
    if (!(width > 0.0) || !(height > 0.0))
        throw std::invalid_argument("Cloth dimensions must be positive.");

    const int vertex_count = vertices_x * vertices_y;
    const int face_count = 2 * (vertices_x - 1) * (vertices_y - 1);

    Mesh mesh;
    mesh.vertices.resize(vertex_count, 3);
    mesh.faces.resize(face_count, 3);

    for (int row = 0; row < vertices_y; ++row)
    {
        const double y = height * (static_cast<double>(row) / (vertices_y - 1) - 0.5);
        for (int column = 0; column < vertices_x; ++column)
        {
            const double x = width * (static_cast<double>(column) / (vertices_x - 1) - 0.5);
            mesh.vertices.row(row * vertices_x + column) << x, y, 0.0;
        }
    }

    int face = 0;
    for (int row = 0; row < vertices_y - 1; ++row)
    {
        for (int column = 0; column < vertices_x - 1; ++column)
        {
            const int lower_left = row * vertices_x + column;
            const int lower_right = lower_left + 1;
            const int upper_left = lower_left + vertices_x;
            const int upper_right = upper_left + 1;

            mesh.faces.row(face++) << lower_left, lower_right, upper_left;
            mesh.faces.row(face++) << lower_right, upper_right, upper_left;
        }
    }

    return mesh;
}

}
