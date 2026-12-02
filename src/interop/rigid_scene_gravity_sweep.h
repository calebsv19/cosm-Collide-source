#ifndef BALL_RIGID_SCENE_GRAVITY_SWEEP_H
#define BALL_RIGID_SCENE_GRAVITY_SWEEP_H
#include "interop/rigid_scene_sweep_response.h"
/* App-private ballistic line profile; unhandled inputs retain the old owner. */
bool ball_rigid_scene_gravity_sweep_advance(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,
    bool *handled,const char **error);
bool ball_rigid_scene_gravity_gap_certify(double gap,double recession,
    double surface,double acceleration,double remaining);
#endif
