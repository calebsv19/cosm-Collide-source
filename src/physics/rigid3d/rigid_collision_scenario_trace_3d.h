#ifndef BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"

enum { BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_MAX_EVENTS = 16 };

typedef enum BallRigidCollisionScenarioEventKind3D {
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED = 0,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_QUERY_CLASSIFIED,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_SUPPORT_ACQUIRED,
    BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_SLEEP_ENTERED
} BallRigidCollisionScenarioEventKind3D;

typedef struct BallRigidCollisionScenarioEvent3D {
    uint64_t tick;
    BallRigidCollisionScenarioEventKind3D kind;
    BallConvexPenetrationKind3D query_kind;
    char child_a_id[64];
    char child_b_id[64];
    double penetration_depth_m;
    double normal_impulse_kg_mps;
    double position_correction_m;
    double kinetic_energy_j;
    BallCollisionVec3 body_position_m;
    BallCollisionQuat3D body_orientation;
    BallCollisionVec3 body_velocity_mps;
    BallCollisionVec3 body_angular_velocity_radps;
} BallRigidCollisionScenarioEvent3D;

typedef struct BallRigidCollisionScenarioTrace3D {
    size_t event_count;
    BallRigidCollisionScenarioEvent3D events[BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_MAX_EVENTS];
} BallRigidCollisionScenarioTrace3D;

void ball_rigid_collision_scenario_trace_3d_init(
    BallRigidCollisionScenarioTrace3D* trace);
bool ball_rigid_collision_scenario_trace_3d_append(
    BallRigidCollisionScenarioTrace3D* trace,
    const BallRigidCollisionScenarioEvent3D* event);
bool ball_rigid_collision_scenario_trace_3d_validate(
    const BallRigidCollisionScenarioTrace3D* trace);

#endif
