#ifndef BALL_RIGID_SCENE_SWEEP_ADMISSION_H
#define BALL_RIGID_SCENE_SWEEP_ADMISSION_H
#include "interop/rigid_scene_runtime.h"
#include "physics/rigid3d/rigid_compound_cast_decision_3d.h"
typedef struct BallRigidSceneSweepImpact {
    bool hit;
    size_t body_a,body_b;
    BallRigidCompoundCastDecision3D decision;
} BallRigidSceneSweepImpact;
bool ball_rigid_scene_sweep_find(const BallRigidSceneRuntime *scene,
    const BallRigid3DCompoundConstraintWorld *world,double dt,
    BallCollisionVec3 velocity_increment,BallRigidSceneSweepImpact *impact,
    const char **error);
/* Read-only admission for translation-only mesh pairs whose endpoint is clear.
 * Gravity is a velocity increment for this segment, not a second integration.
 * An intervening impact has no response owner yet and therefore refuses. */
bool ball_rigid_scene_sweep_admit(const BallRigidSceneRuntime *scene,
    const BallRigid3DCompoundConstraintWorld *world, double dt,
    BallCollisionVec3 velocity_increment, const char **error);
#endif
