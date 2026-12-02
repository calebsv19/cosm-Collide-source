#ifndef BALL_RIGID_COLLISION_SCENARIO_S2_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S2_3D_H

#include "physics/rigid3d/rigid_collision_scenario_s1_3d.h"

typedef enum BallRigidCollisionScenarioS2Case3D {
    BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE = 0,
    BALL_RIGID_COLLISION_SCENARIO_S2_3D_CORNER,
    BALL_RIGID_COLLISION_SCENARIO_S2_3D_CASE_COUNT
} BallRigidCollisionScenarioS2Case3D;

typedef struct BallRigidCollisionScenarioS2Descriptor3D {
    BallRigidCollisionScenarioS1Descriptor3D drop;
    BallRigidCollisionScenarioS2Case3D contact_case;
    double minimum_angular_speed_radps;
    double minimum_orientation_change_rad;
    double minimum_primary_axis_speed_radps;
    double minimum_secondary_axis_speed_radps;
} BallRigidCollisionScenarioS2Descriptor3D;

typedef struct BallRigidCollisionScenarioS2Result3D {
    BallRigidCollisionScenarioS2Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS1Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS2Result3D;

bool ball_rigid_collision_scenario_s2_descriptor_3d(
    BallRigidCollisionScenarioS2Case3D contact_case,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS2Descriptor3D* output);
bool ball_rigid_collision_scenario_s2_z_up_descriptor_3d(
    BallRigidCollisionScenarioS2Case3D contact_case,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS2Descriptor3D* output);
bool ball_rigid_collision_scenario_s2_descriptor_validate_3d(
    const BallRigidCollisionScenarioS2Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s2_run_3d(
    const BallRigidCollisionScenarioS2Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS2Result3D* output);

#endif
