#ifndef BALL_RIGID_SCENE_ASSETS_H
#define BALL_RIGID_SCENE_ASSETS_H
#include "cJSON.h"
#include "core_mesh_asset.h"
#include "core_scene_rigid.h"
#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_convex_asset_principal_3d.h"
#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/collision3d/collision_vhacd_asset_3d.h"
#include "physics/collision3d/collision_static_mesh_bvh_3d.h"
#define BALL_RIGID_SCENE_MAX_CHILDREN 12
#define BALL_RIGID_SCENE_RUNTIME_CHILDREN BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN
#define BALL_RIGID_SCENE_MAX_ASSETS 32
#define BALL_RIGID_SCENE_ASSET_BYTES (1024u * 1024u)
typedef struct BallRigidSceneAsset {
  CoreSceneRigidAsset metadata;
  BallCollisionMeshSource3D static_source;
  BallCollisionStaticMesh3D static_surface;
  BallCollisionVhacdAsset3D *accepted;
  BallCollisionRepresentationArtifact3D *exact;
  /* Source-pinned exact regions are certificates, never solver replacements. */
  BallCollisionConvexAsset3D *source_regions;
  size_t source_region_count;
  BallCollisionConvexAsset3D *proxy_parts;
  size_t proxy_part_count;
  bool approximate_collision;
  bool proxy_mesh_cells;
  double proxy_overlap_upper_m3;
  uint64_t proxy_overlap_work;
  char proxy_profile[32], proxy_original_sha256[65];
  double proxy_radius_m, proxy_minimum_extent_m;
  double sphere_radius_m;
  CoreMeshAssetRuntimeDocument visible;
  BallCollisionConvexAsset3D principal;
  BallCollisionCompoundAsset3D compound;
  BallCollisionPrincipalFrame3D frame;
} BallRigidSceneAsset;
/* Offline preparation reuses this bounded STL -> unchanged visible mesh stage.
 * root must contain source.stl; this does not admit a collision representation. */
bool ball_rigid_scene_asset_import_source(const char *root, const char *id,
    BallRigidSceneAsset *out, char *error, size_t size);
void ball_rigid_scene_asset_free(BallRigidSceneAsset *asset);
bool ball_rigid_scene_asset_prepare(const char *source, const char *id,
                                    const char *out, char *error, size_t size);
bool ball_rigid_scene_asset_prepare_sphere(const char *source, double radius_m, const char *id, const char *out, char *error, size_t size);
bool ball_rigid_scene_asset_load(const char *directory, const char *id,
                                 BallRigidSceneAsset *out, char *error,
                                 size_t size);
bool ball_rigid_scene_asset_load_with_policy(const char *directory,const char *id,
    const char *proxy_policy,BallRigidSceneAsset *out,char *error,size_t size);
cJSON *ball_rigid_scene_asset_metadata(const BallRigidSceneAsset *asset);
#endif
