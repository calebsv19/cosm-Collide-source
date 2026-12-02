#ifndef BALL_RIGID_COMPOUND_CCD_3D_H
#define BALL_RIGID_COMPOUND_CCD_3D_H
#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_convex_cast_3d.h"
typedef struct BallRigidCompoundMotion3D {
  const BallCollisionCompoundAsset3D *compound;
  BallCollisionVec3 start_position_m, end_position_m;
  BallCollisionQuat3D start_orientation, end_orientation;
} BallRigidCompoundMotion3D;
typedef struct BallRigidCompoundCastResult3D {
  bool hit;
  size_t possible_child_pairs, pruned_child_pairs, cast_child_pairs;
  size_t earliest_child_a, earliest_child_b;
  size_t failed_child_a, failed_child_b;
  BallCollisionConvexCastFailure3D failure_kind;
  double toi_fraction;
  int distance_queries, interval_rescue_intervals;
  BallCollisionConvexCastResult3D earliest_cast;
} BallRigidCompoundCastResult3D;
bool ball_rigid3d_compound_cast_3d(
    const BallRigidCompoundMotion3D *a, const BallRigidCompoundMotion3D *b,
    const BallCollisionConvexCastConfig3D *config,
    BallRigidCompoundCastResult3D *out);
#endif
