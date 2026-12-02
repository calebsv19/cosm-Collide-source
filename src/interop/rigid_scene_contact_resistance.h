#ifndef BALL_RIGID_SCENE_CONTACT_RESISTANCE_H
#define BALL_RIGID_SCENE_CONTACT_RESISTANCE_H
#include "interop/rigid_scene_runtime.h"
bool ball_rigid_scene_apply_contact_resistance(
    const BallRigidSceneRuntime *scene, BallRigid3DCompoundConstraintWorld *world);
#endif
