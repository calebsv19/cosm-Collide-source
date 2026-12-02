#ifndef BALL_RIGID_SCENE_SLIDING_EDGE_H
#define BALL_RIGID_SCENE_SLIDING_EDGE_H
#include "interop/rigid_scene_runtime.h"
/* Switch only a captured flat sliding pair at loss of a realizable pressure
 * resultant. Caller owns the full tick transaction, including this state. */
bool ball_rigid_scene_sliding_edge(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *state,bool *handled,const char **error);
#endif
