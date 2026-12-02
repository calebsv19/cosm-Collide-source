#ifndef BALL_RIGID_COLLISION_SCENARIO_S7_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S7_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS7Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    double initial_gap_relative;
    double initial_floor_clearance_relative;
    double body_speed_mps;
    double body_mass_kg;
    BallCollisionVec3 gravity_mps2;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t sleep_candidate_ticks;
    uint32_t sleeping_hold_ticks;
    double restitution;
    double body_friction;
    double floor_friction;
    double linear_damping_per_s;
    double angular_damping_per_s;
    double sleep_linear_threshold_mps;
    double sleep_angular_threshold_radps;
    double minimum_support_margin_relative;
    double maximum_penetration_relative;
    double minimum_pair_impulse_kg_mps;
    double maximum_correction_relative;
    double maximum_energy_gain_relative;
    double maximum_sleep_drift_relative;
} BallRigidCollisionScenarioS7Descriptor3D;

typedef struct BallRigidCollisionScenarioS7Evidence3D {
    uint64_t first_pair_contact_tick;
    uint64_t maximum_compression_tick;
    uint64_t pair_contact_end_tick;
    uint64_t support_acquired_tick;
    uint64_t sleep_entered_tick;
    uint64_t completion_tick;
    double characteristic_length_m;
    double maximum_penetration_m;
    double maximum_pair_impulse_kg_mps;
    double maximum_position_correction_m;
    double initial_mechanical_energy_j;
    double maximum_mechanical_energy_j;
    double final_kinetic_energy_j;
    double minimum_support_margin_m;
    double maximum_sleep_position_drift_m;
    double maximum_sleep_orientation_drift_rad;
    uint32_t body_a_sleep_candidate_ticks;
    uint32_t body_b_sleep_candidate_ticks;
    uint32_t sleeping_hold_ticks;
    bool pair_contact_before_floor;
    bool both_direct_floor_support;
    char body_a_contact_child_id[64];
    char body_b_contact_child_id[64];
} BallRigidCollisionScenarioS7Evidence3D;

typedef struct BallRigidCollisionScenarioS7Result3D {
    BallRigidCollisionScenarioS7Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS7Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS7Result3D;

bool ball_rigid_collision_scenario_s7_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS7Descriptor3D* output);
bool ball_rigid_collision_scenario_s7_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS7Descriptor3D* output);
bool ball_rigid_collision_scenario_s7_descriptor_validate_3d(
    const BallRigidCollisionScenarioS7Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s7_run_3d(
    const BallRigidCollisionScenarioS7Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS7Result3D* output);

#endif
