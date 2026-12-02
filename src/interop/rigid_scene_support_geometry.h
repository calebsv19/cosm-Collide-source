#ifndef BALL_RIGID_SCENE_SUPPORT_GEOMETRY_H
#define BALL_RIGID_SCENE_SUPPORT_GEOMETRY_H
#include "interop/rigid_scene_runtime.h"
bool ball_rigid_scene_support_box(const BallRigid3DCompoundBody *b,BallCollisionVec3 axes[3],double lo[3],double hi[3]);
double ball_rigid_scene_support_inertia(const BallRigidBody3D *b,BallCollisionVec3 axis);
#endif
