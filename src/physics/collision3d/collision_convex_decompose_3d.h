#ifndef BALL_COLLISION_CONVEX_DECOMPOSE_3D_H
#define BALL_COLLISION_CONVEX_DECOMPOSE_3D_H
#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include <stdint.h>
typedef struct BallCollisionConvexDecomposeConfig3D {
  int resolution;
  size_t maximum_parts;
  double maximum_relative_volume_error;
} BallCollisionConvexDecomposeConfig3D;
typedef enum BallCollisionConvexDecompose3DFailure {
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_NONE = 0,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_INVALID_INPUT,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_CONFIG,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ALLOCATION,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_EMPTY,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_PART_CAPACITY,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_VOLUME_BUDGET,
  BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET
} BallCollisionConvexDecompose3DFailure;
typedef struct BallCollisionConvexDecomposition3D {
  char asset_id[64];
  BallCollisionConvexDecomposeConfig3D config;
  bool exact_convex_fast_path;
  size_t occupied_cells, part_count;
  double source_volume_m3, decomposed_volume_m3, relative_volume_error;
  uint64_t source_hash, settings_hash;
  BallCollisionConvexAsset3D *parts;
  BallCollisionCompoundAsset3D compound;
} BallCollisionConvexDecomposition3D;
BallCollisionConvexDecomposeConfig3D
ball_collision_convex_decompose_3d_default_config(void);
void ball_collision_convex_decomposition_3d_init(
    BallCollisionConvexDecomposition3D *result);
void ball_collision_convex_decomposition_3d_free(
    BallCollisionConvexDecomposition3D *result);
bool ball_collision_convex_decompose_3d(
    const BallCollisionMeshSource3D *source,
    const BallCollisionConvexDecomposeConfig3D *config,
    BallCollisionConvexDecomposition3D *out,
    BallCollisionConvexDecompose3DFailure *failure);
const char *ball_collision_convex_decompose_3d_failure_name(
    BallCollisionConvexDecompose3DFailure failure);
#endif
