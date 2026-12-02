#ifndef BALL_RIGID_COLLISION_SCENARIO_S5_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S5_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef enum BallRigidCollisionScenarioS5Variant3D {
    BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE = 0,
    BALL_RIGID_COLLISION_SCENARIO_S5_3D_CONTROLLED_WALL_HIT,
    BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL,
    BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE,
    BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT
} BallRigidCollisionScenarioS5Variant3D;

typedef struct BallRigidCollisionScenarioS5Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    BallRigidCollisionScenarioS5Variant3D variant;
    size_t authored_wall_region_index;
    BallCollisionVec3 source_cavity_center_m;
    BallCollisionVec3 source_path_direction;
    BallCollisionVec3 source_wall_offset_m;
    double probe_half_extent_relative;
    double path_half_distance_relative;
    double step_distance_relative;
    double fixed_dt_s;
    uint32_t expected_ticks;
    double minimum_wall_depth_relative;
    double maximum_wall_depth_relative;
    uint32_t maximum_contact_intervals;
} BallRigidCollisionScenarioS5Descriptor3D;

typedef struct BallRigidCollisionScenarioS5Evidence3D {
    uint64_t first_contact_tick;
    uint64_t maximum_compression_tick;
    uint64_t last_contact_tick;
    uint64_t contact_end_tick;
    uint64_t completion_tick;
    uint32_t query_ticks;
    uint32_t contact_ticks;
    uint32_t contact_intervals;
    uint64_t contacted_target_children_mask;
    double characteristic_length_m;
    double maximum_penetration_m;
    double final_progress_m;
    BallCollisionVec3 cavity_center_principal_m;
    BallCollisionVec3 path_direction_principal;
    BallCollisionVec3 offset_principal_m;
    char maximum_contact_id[64];
} BallRigidCollisionScenarioS5Evidence3D;

typedef struct BallRigidCollisionScenarioS5Result3D {
    BallRigidCollisionScenarioS5Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS5Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS5Result3D;

bool ball_rigid_collision_scenario_s5_descriptor_3d(
    BallRigidCollisionScenarioS5Variant3D variant,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS5Descriptor3D* output);
bool ball_rigid_collision_scenario_s5_z_up_descriptor_3d(
    BallRigidCollisionScenarioS5Variant3D variant,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS5Descriptor3D* output);
bool ball_rigid_collision_scenario_s5_descriptor_validate_3d(
    const BallRigidCollisionScenarioS5Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s5_run_3d(
    const BallRigidCollisionScenarioS5Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS5Result3D* output);

#endif
