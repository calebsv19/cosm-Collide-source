#ifndef BALL_RIGID_COLLISION_SCENARIO_S0_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S0_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS0Result3D {
    BallRigidCollisionScenarioDescriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioAcceptance3D acceptance;
    BallConvexPenetrationKind3D observed_query_kind;
    double observed_penetration_depth_m;
    double characteristic_length_m;
} BallRigidCollisionScenarioS0Result3D;

bool ball_rigid_collision_scenario_s0_run_3d(
    const BallRigidCollisionScenarioDescriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* representation_set,
    BallRigidCollisionScenarioS0Result3D* output);

#endif
