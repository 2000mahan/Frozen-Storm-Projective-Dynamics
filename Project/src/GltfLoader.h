#pragma once

#include "Mesh.h"

#include <Eigen/Core>

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <memory>
#include <string>
#include <vector>

namespace frozen_storm
{

struct ImportedTexture
{
    int width = 0;
    int height = 0;
    std::vector<glm::vec3> pixels;
    std::vector<float> alpha;
};

struct ImportedPart
{
    std::string name;
    std::string material_name;
    Mesh mesh;
    Eigen::Vector3d fallback_color = Eigen::Vector3d(0.7, 0.7, 0.7);
    std::vector<glm::vec2> corner_uvs;



    std::vector<float> corner_alpha;
    std::shared_ptr<ImportedTexture> texture;
    bool texture_alpha_enabled = false;
    bool deformable = false;
    bool wind_deformable = false;
};

struct ImportedScene
{
    std::vector<ImportedPart> parts;
};

ImportedScene loadGlbScene(const std::string &path,
                           double target_height,
                           const Eigen::Vector3d &ground_center);

}
