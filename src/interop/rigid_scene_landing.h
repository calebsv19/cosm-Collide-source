#ifndef BALL_RIGID_SCENE_LANDING_H
#define BALL_RIGID_SCENE_LANDING_H
#include "interop/rigid_scene_runtime.h"
typedef struct BallRigidSceneLandingReceiver {
 size_t moving, donor, receiver;
 double low[3], high[3], friction;
} BallRigidSceneLandingReceiver;
bool ball_rigid_scene_landing_route(const BallRigidSceneRuntime *s,
 BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,bool *handled,const char **error);
bool ball_rigid_scene_landing_advance(const BallRigidSceneRuntime *s,
 BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,const BallRigidSceneLandingReceiver *receiver,const char **error);
/* Native support/face switch under the caller's complete tick transaction. */
bool ball_rigid_scene_receiver_face(const BallRigidSceneSlidingEdgeState *a,
 const BallRigidSceneLandingReceiver *receiver,double mu,double floor,double y[9],
 double duration,double elapsed,double tick_dt,unsigned long tick,double radius,
 BallRigidSceneLandingState *landing,double *used,const char **error);
#endif
