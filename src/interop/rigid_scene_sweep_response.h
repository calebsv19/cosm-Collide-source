#ifndef BALL_RIGID_SCENE_SWEEP_RESPONSE_H
#define BALL_RIGID_SCENE_SWEEP_RESPONSE_H
#include "interop/rigid_scene_sweep_admission.h"
/* Caller owns the staged transaction. Isolated zero-gravity translational
 * face impact, followed only by provably separating free continuation. */
bool ball_rigid_scene_sweep_response(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,
    const BallRigidSceneSweepImpact *impact,const char **error);
/* Internal ballistic line owner supplies a validated actual impact time. */
bool ball_rigid_scene_sweep_response_ballistic(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,
    const BallRigidSceneSweepImpact *impact,double elapsed,const char **error);
/* Internal shared pieces: unchanged whole-compound geometry and cold solver. */
double ball_rigid_scene_sweep_turn_bound(const BallRigidBody3D *body);
/* Tighter conserved-energy bound used by explicit bounded subsegments. */
double ball_rigid_scene_sweep_energy_turn_bound(const BallRigidBody3D *body);
bool ball_rigid_scene_sweep_plane_gap(const BallRigid3DCompoundBody *a,
    const BallRigid3DCompoundBody *b,BallCollisionVec3 normal,double *gap);
bool ball_rigid_scene_sweep_cold_impulse(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,unsigned long tick,
    const BallRigidSceneSweepImpact *impact,BallRigid3DConvexManifoldSolverConfig *config,
    const char **error);
bool ball_rigid_scene_sweep_support_impulse(const BallRigidSceneRuntime *scene,
    BallRigid3DCompoundConstraintWorld *world,unsigned long tick,
    const BallRigidSceneSweepImpact *impact,BallRigid3DConvexManifoldSolverConfig *config,
    const char **error);
#endif
