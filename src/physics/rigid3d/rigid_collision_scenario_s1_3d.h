#ifndef BALL_RIGID_COLLISION_SCENARIO_S1_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S1_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS1Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    BallCollisionQuat3D initial_orientation;
    BallCollisionVec3 initial_linear_velocity_mps;
    BallCollisionVec3 initial_angular_velocity_radps;
    BallCollisionVec3 gravity_mps2;
    double initial_clearance_relative;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t post_contact_ticks;
    double mass_kg;
    double restitution;
    double friction;
    double maximum_penetration_relative;
    double minimum_response_impulse_kg_mps;
    double maximum_correction_relative;
    double maximum_energy_gain_relative;
    double minimum_post_contact_upward_speed_mps;
} BallRigidCollisionScenarioS1Descriptor3D;

typedef struct BallRigidCollisionScenarioS1Evidence3D {
    uint64_t first_contact_tick;
    uint64_t maximum_compression_tick;
    uint64_t contact_end_tick;
    uint64_t completion_tick;
    double characteristic_length_m;
    double maximum_penetration_m;
    double maximum_normal_impulse_kg_mps;
    double maximum_position_correction_m;
    double initial_mechanical_energy_j;
    double maximum_mechanical_energy_j;
    double contact_end_upward_speed_mps;
    double maximum_angular_speed_radps;
    BallCollisionVec3 maximum_abs_angular_velocity_radps;
    double maximum_orientation_change_rad;
    char contact_child_id[64];
} BallRigidCollisionScenarioS1Evidence3D;

typedef struct BallRigidCollisionScenarioS1Result3D {
    BallRigidCollisionScenarioS1Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS1Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS1Result3D;

bool ball_rigid_collision_scenario_s1_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS1Descriptor3D* output);
bool ball_rigid_collision_scenario_s1_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS1Descriptor3D* output);
bool ball_rigid_collision_scenario_s1_descriptor_validate_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s1_run_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS1Result3D* output);
bool ball_rigid_collision_scenario_drop_run_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS1Result3D* output);

#endif
