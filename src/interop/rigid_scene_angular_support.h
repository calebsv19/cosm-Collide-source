#ifndef BALL_RIGID_SCENE_ANGULAR_SUPPORT_H
#define BALL_RIGID_SCENE_ANGULAR_SUPPORT_H
#include "interop/rigid_scene_runtime.h"
/* Separately certified box/finite-platform profiles; no general contact fallback. */
bool ball_rigid_scene_angular_support(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *state,bool *handled,const char **error);
#endif
