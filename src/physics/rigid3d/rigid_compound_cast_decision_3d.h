#ifndef BALL_RIGID_COMPOUND_CAST_DECISION_3D_H
#define BALL_RIGID_COMPOUND_CAST_DECISION_3D_H
#include "physics/rigid3d/rigid_compound_ccd_3d.h"
typedef struct BallRigidCompoundCastDecision3D {
  BallCollisionConvexCastKind3D kind;
  BallCollisionConvexCastFailure3D failure_kind;
  double toi_fraction;
  size_t child_a, child_b;
  bool future_query_performed;
  /* Future-query diagnostics only; initial classifications use fields above. */
  BallRigidCompoundCastResult3D future_cast;
  size_t initial_pairs_tested;
  bool response_normal_valid;
  BallCollisionVec3 response_normal_from_a_to_b;
  double support_gap_m;
} BallRigidCompoundCastDecision3D;
/* Opt-in, translation-only principal-frame profile, <=3 children/body,
 * <=256 vertices/512 faces per child, unit quaternions within 1e-10. Does not step a world.
 * kind retains initial states at TOI=0, with overlap taking precedence over
 * touching at a tie. The legacy entry point is unchanged.
 * A successful query is not response permission: future hits require
 * response_normal_valid; initial overlap deliberately has no response normal.
 * Never substitute the future_cast witness normal for a missing response normal.
 * False is a query failure, never a clear-path fallback. Invalid inputs/config
 * preserve caller output. Other query failures return INVALID plus reason. */
bool ball_rigid3d_compound_cast_decision_3d(const BallRigidCompoundMotion3D *a,
    const BallRigidCompoundMotion3D *b,const BallCollisionConvexCastConfig3D *config,
    BallRigidCompoundCastDecision3D *out);
#endif
