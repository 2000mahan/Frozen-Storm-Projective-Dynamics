#include "GltfLoader.h"

#include <Eigen/Core>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

void writeScene(const frozen_storm::ImportedScene &scene, const std::string &path)
{
    std::ofstream output(path);
    if (!output)
        throw std::runtime_error("Could not write debug OBJ: " + path);

    output << std::fixed << std::setprecision(8);
    output << "# FROZEN_STORM headless character diagnostic\n";

    int vertex_offset = 1;
    for (size_t part_index = 0; part_index < scene.parts.size(); ++part_index)
    {
        const frozen_storm::ImportedPart &part = scene.parts[part_index];
        output << "o part_" << part_index << "\n";
        output << "g part_" << part_index << "\n";
        output << "usemtl part_" << part_index << "\n";
        for (int row = 0; row < part.mesh.vertices.rows(); ++row)
        {
            output << "v " << part.mesh.vertices(row, 0) << ' '
                   << part.mesh.vertices(row, 1) << ' '
                   << part.mesh.vertices(row, 2) << '\n';
        }
        for (int row = 0; row < part.mesh.faces.rows(); ++row)
        {
            output << "f " << part.mesh.faces(row, 0) + vertex_offset << ' '
                   << part.mesh.faces(row, 1) + vertex_offset << ' '
                   << part.mesh.faces(row, 2) + vertex_offset << '\n';
        }
        vertex_offset += part.mesh.vertices.rows();
    }
}

void printStats(const frozen_storm::ImportedScene &scene)
{
    Eigen::Vector3d lower = Eigen::Vector3d::Constant(1e30);
    Eigen::Vector3d upper = Eigen::Vector3d::Constant(-1e30);
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "parts=" << scene.parts.size() << '\n';
    for (size_t index = 0; index < scene.parts.size(); ++index)
    {
        const frozen_storm::ImportedPart &part = scene.parts[index];
        const Eigen::Vector3d part_lower = part.mesh.vertices.colwise().minCoeff().transpose();
        const Eigen::Vector3d part_upper = part.mesh.vertices.colwise().maxCoeff().transpose();
        lower = lower.cwiseMin(part_lower);
        upper = upper.cwiseMax(part_upper);
        std::cout << "part[" << index << "] " << part.name
                  << " material=" << part.material_name
                  << " vertices=" << part.mesh.vertices.rows()
                  << " faces=" << part.mesh.faces.rows()
                  << " deformable=" << (part.deformable ? "yes" : "no")
                  << " wind=" << (part.wind_deformable ? "yes" : "no")
                  << " bounds=" << part_lower.transpose() << " -> " << part_upper.transpose() << '\n';
    }
    std::cout << "scene_bounds=" << lower.transpose() << " -> " << upper.transpose() << '\n';
}

}

int main(int argc, char **argv)
{
    if (argc != 3)
    {
        std::cerr << "usage: frozen_storm_character_debug <asset.glb> <output.obj>\n";
        return 2;
    }

    try
    {
        const frozen_storm::ImportedScene scene = frozen_storm::loadGlbScene(
            argv[1], 2.75, {0.0, 0.36, -0.10});
        printStats(scene);
        writeScene(scene, argv[2]);
    }
    catch (const std::exception &error)
    {
        std::cerr << "character debug failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
