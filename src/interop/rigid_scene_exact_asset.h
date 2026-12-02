#ifndef BALL_RIGID_SCENE_EXACT_ASSET_H
#define BALL_RIGID_SCENE_EXACT_ASSET_H
#include "interop/rigid_scene_assets.h"
#include "physics/collision3d/collision_representation_artifact_3d.h"
/* Source-pinned reference corpus; runtime admission is a separately bounded profile. */
typedef struct BallRigidExactReference {
  const char *name, *source_sha256;
  size_t count;
  double boxes[3][6]; /* xmin,ymin,zmin,xmax,ymax,zmax in source metres */
  unsigned passage_axis;
  double passage_center[3], blocked_center[3];
} BallRigidExactReference;
bool ball_rigid_exact_reference(const char *name, BallRigidExactReference *out);
bool ball_rigid_exact_geometry(const BallRigidExactReference *ref,
                               const CoreMeshAssetRuntimeDocument *visible,
                               BallCollisionRepresentationArtifact3D *exact,
                               BallCollisionRepresentationArtifact3D *hull,
                               char *error, size_t size);
cJSON *ball_rigid_exact_geometry_report(
    const BallRigidExactReference *ref,
    const BallCollisionRepresentationArtifact3D *exact,
    const BallCollisionRepresentationArtifact3D *hull);
bool ball_rigid_exact_obj(
    const char *path, const BallCollisionRepresentationArtifact3D *artifact);
bool ball_rigid_scene_exact_prepare(const char *request, const char *out,
                                    char *error, size_t size);
bool ball_rigid_scene_exact_load(const char *root, const char *id,
    BallRigidSceneAsset *out, char *error, size_t size);
cJSON *ball_rigid_scene_exact_inspect(const char *root, char *error,
                                      size_t size);
#endif
