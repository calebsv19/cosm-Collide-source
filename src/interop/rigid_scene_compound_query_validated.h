#ifndef BALL_RIGID_SCENE_COMPOUND_QUERY_VALIDATED_H
#define BALL_RIGID_SCENE_COMPOUND_QUERY_VALIDATED_H
#include "interop/rigid_scene_compound_query.h"
/* Internal: caller first validates the entire immutable query batch. */
bool ball_rigid_scene_pair_penetration_after_validation(
    const BallRigid3DCompoundBody *, const BallRigid3DCompoundBody *,
    BallConvexPenetrationResult3D *);
#endif
