#ifndef BALL_RIGID_SCENE_GRAVITY_CONTACT_H
#define BALL_RIGID_SCENE_GRAVITY_CONTACT_H
#include "interop/rigid_scene_sweep_response.h"
/* One static/dynamic frictionless face. Real return events consume the existing
 * 64-event budget; continuous support must stay within coordinate roundoff. */
bool ball_rigid_scene_gravity_contact_continue(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,unsigned long tick,
    const BallRigidSceneSweepImpact *impact,const BallRigid3DConvexManifoldSolverConfig *config,
    double remaining,double used[2],const double radius[2],double *support_work,
    const char **error);
void ball_rigid_scene_gravity_contact_capture(const BallRigidSceneRuntime *scene,
    const BallRigid3DCompoundConstraintWorld *world,double dt,
    BallRigidSceneGravityContactState *state);
bool ball_rigid_scene_gravity_contact_resume(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *state,const char **error);
bool ball_rigid_scene_gravity_pressure_certify(const BallConvexSupportManifold3D *patch,
    BallCollisionVec3 center,BallCollisionVec3 normal,double excursion);
#endif
