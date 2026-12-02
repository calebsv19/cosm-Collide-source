#ifndef BALL_RIGID_SCENE_EDGE_DEPARTURE_H
#define BALL_RIGID_SCENE_EDGE_DEPARTURE_H
#include "interop/rigid_scene_runtime.h"
/* Principal-axis ballistic continuation, separated from the finite donor by
 * its outward trailing corner throughout the complete interval. */
bool ball_rigid_scene_edge_flight(BallRigidSceneSlidingEdgeState *a,double dt,
    double radius,BallCollisionVec3 *position,BallCollisionVec3 *velocity,double *travel);
#endif
