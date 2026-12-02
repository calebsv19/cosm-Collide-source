#ifndef BALL_RIGID_SCENE_FRICTION_SUPPORT_H
#define BALL_RIGID_SCENE_FRICTION_SUPPORT_H
#include "interop/rigid_scene_gravity_contact.h"
/* Constant Coulomb support segment. The force line passes through the COM;
 * its intersection with the actual contact hull must stay strictly internal.
 * Normal gravity only; a stop divides the interval at its physical time. */
bool ball_rigid_scene_friction_support(const BallConvexSupportManifold3D *patch,
    const BallRigidBody3D *body,BallCollisionVec3 up,BallCollisionVec3 gravity,
    double friction,double remaining,double surface,double *time,
    BallCollisionVec3 *reaction,BallCollisionVec3 *acceleration);
bool ball_rigid_scene_friction_impact(BallRigidBody3D *a,BallRigidBody3D *b,
    const BallConvexSupportManifold3D *patch,
    const BallRigid3DConvexManifoldSolverConfig *config,
    BallRigid3DConvexManifoldSolverResult *result);
#endif
