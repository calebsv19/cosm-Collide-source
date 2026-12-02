#ifndef BALL_RIGID_COLLISION_SCENARIO_S6_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S6_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS6Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    double initial_gap_relative;
    double body_speed_mps;
    double body_mass_kg;
    double floor_clearance_relative;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t post_contact_ticks;
    double restitution;
    double friction;
    double maximum_penetration_relative;
    double minimum_response_impulse_kg_mps;
    double maximum_correction_relative;
    double maximum_energy_gain_relative;
    double maximum_momentum_error_kg_mps;
    double minimum_body_velocity_change_mps;
    double minimum_separation_speed_mps;
    double minimum_floor_clearance_relative;
} BallRigidCollisionScenarioS6Descriptor3D;

typedef struct BallRigidCollisionScenarioS6Evidence3D {
    uint64_t first_contact_tick;
    uint64_t maximum_compression_tick;
    uint64_t contact_end_tick;
    uint64_t completion_tick;
    double characteristic_length_m;
    double maximum_penetration_m;
    double maximum_normal_impulse_kg_mps;
    double maximum_position_correction_m;
    double initial_kinetic_energy_j;
    double maximum_kinetic_energy_j;
    double final_kinetic_energy_j;
    BallCollisionVec3 initial_linear_momentum_kg_mps;
    BallCollisionVec3 final_linear_momentum_kg_mps;
    double maximum_momentum_error_kg_mps;
    double body_a_velocity_change_mps;
    double body_b_velocity_change_mps;
    double final_separation_speed_mps;
    double minimum_floor_clearance_m;
    char body_a_contact_child_id[64];
    char body_b_contact_child_id[64];
} BallRigidCollisionScenarioS6Evidence3D;

typedef struct BallRigidCollisionScenarioS6Result3D {
    BallRigidCollisionScenarioS6Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS6Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS6Result3D;

bool ball_rigid_collision_scenario_s6_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS6Descriptor3D* output);
bool ball_rigid_collision_scenario_s6_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS6Descriptor3D* output);
bool ball_rigid_collision_scenario_s6_descriptor_validate_3d(
    const BallRigidCollisionScenarioS6Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s6_run_3d(
    const BallRigidCollisionScenarioS6Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS6Result3D* output);

#endif
