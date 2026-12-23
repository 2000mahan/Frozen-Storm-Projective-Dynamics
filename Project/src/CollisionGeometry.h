#pragma once

#include "GltfLoader.h"
#include "ProjectiveDynamicsSolver.h"

#include <string>
#include <vector>

namespace frozen_storm
{

struct CharacterCollisionGeometry
{
    std::vector<ProjectiveDynamicsSolver::CollisionSphere> spheres;
    std::vector<ProjectiveDynamicsSolver::CollisionCapsule> capsules;
    std::vector<ProjectiveDynamicsSolver::CollisionTriangle> triangles;
};

std::string lowercaseCopy(std::string value);
bool isElsaOuterGarment(const ImportedPart &part);
bool isElsaInnerGarment(const ImportedPart &part);
bool isAnnaOuterGarment(const ImportedPart &part);
bool isElsaCapePart(const ImportedPart &part);
bool isCosmeticPart(const ImportedPart &part);

void separateCapeFromElsa(const ImportedScene &scene, Mesh &cape);
double snowSurfaceHeight(double base_height, double x, double z);
Mesh makeSnowGround(const Eigen::Vector3d &center,
                    const Eigen::Vector3d &half_extents,
                    int segments_x = 64,
                    int segments_z = 64);

void appendImportedCollisionTriangles(
    const ImportedScene &scene,
    std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles,
    bool exclude_outer_garment);
void appendMeshCollisionTriangles(
    const Mesh &mesh,
    std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles);
void appendSceneBoundsCollisionHull(
    const ImportedScene &scene,
    std::vector<ProjectiveDynamicsSolver::CollisionTriangle> &triangles);

CharacterCollisionGeometry makeCharacterCollisionGeometry(const ImportedScene &scene);
ProjectiveDynamicsSolver::BodyProfile makeBodyProfile(const Mesh &body, double upper_fraction);
std::vector<int> selectAttachmentVertices(const Mesh &mesh);

}
