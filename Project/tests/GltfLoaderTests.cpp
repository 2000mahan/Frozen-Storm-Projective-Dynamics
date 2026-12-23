#include "GltfLoader.h"

#include <cassert>
#include <string>

int main()
{
    const std::string project_dir = FROZEN_STORM_PROJECT_DIR;
    const frozen_storm::ImportedScene anna = frozen_storm::loadGlbScene(
        project_dir + "/kh3-anna-frozen/source/kh3_anna_frozen.glb",
        2.75,
        {0.0, 0.36, -0.10});
    assert(anna.parts.size() >= 10);

    Eigen::Vector3d anna_minimum = Eigen::Vector3d::Constant(1e30);
    Eigen::Vector3d anna_maximum = Eigen::Vector3d::Constant(-1e30);
    for (const frozen_storm::ImportedPart &part : anna.parts)
    {
        anna_minimum = anna_minimum.cwiseMin(part.mesh.vertices.colwise().minCoeff().transpose());
        anna_maximum = anna_maximum.cwiseMax(part.mesh.vertices.colwise().maxCoeff().transpose());
        assert(part.mesh.vertices.rows() > 0);
        assert(part.mesh.faces.rows() > 0);
    }
    assert(anna_minimum.y() > 0.35);
    assert(anna_maximum.y() > 3.0);
    assert(anna_maximum.x() - anna_minimum.x() < 3.0);
    assert(anna.parts.front().texture != nullptr);
    assert(!anna.parts.front().texture->alpha.empty());
    bool anna_has_alpha_layer = false;
    for (const frozen_storm::ImportedPart &part : anna.parts)
    {
        anna_has_alpha_layer = anna_has_alpha_layer ||
                               (part.texture_alpha_enabled && part.corner_alpha.size() == part.corner_uvs.size());
    }
    assert(anna_has_alpha_layer);

    const frozen_storm::ImportedScene elsa = frozen_storm::loadGlbScene(
        project_dir + "/elsa_coronation_with_glove.glb",
        2.75,
        {0.0, 0.36, -0.10});
    assert(elsa.parts.size() >= 10);

    bool has_cape = false;
    bool has_texture = false;
    int wind_layers = 0;
    Eigen::Vector3d character_minimum = Eigen::Vector3d::Constant(1e30);
    Eigen::Vector3d character_maximum = Eigen::Vector3d::Constant(-1e30);
    for (const frozen_storm::ImportedPart &part : elsa.parts)
    {
        has_cape = has_cape || part.deformable;
        has_texture = has_texture || part.texture != nullptr;
        wind_layers += part.wind_deformable ? 1 : 0;
        character_minimum = character_minimum.cwiseMin(part.mesh.vertices.colwise().minCoeff().transpose());
        character_maximum = character_maximum.cwiseMax(part.mesh.vertices.colwise().maxCoeff().transpose());
        assert(part.mesh.vertices.rows() > 0);
        assert(part.mesh.faces.rows() > 0);
    }
    assert(has_cape);
    assert(has_texture);
    assert(wind_layers >= 3);
    assert(character_minimum.y() > 0.35);
    assert(character_maximum.y() > 3.0);
    assert(character_maximum.x() - character_minimum.x() < 3.0);
    assert(elsa.parts.front().texture != nullptr);
    assert(!elsa.parts.front().texture->alpha.empty());

    const frozen_storm::ImportedScene castle = frozen_storm::loadGlbScene(
        project_dir + "/frozen-castle/source/model.glb",
        2.35,
        {1.65, 0.36, -0.72});
    assert(!castle.parts.empty());
    assert(castle.parts.front().texture != nullptr);
    return 0;
}
