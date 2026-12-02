#ifndef BALL_RIGID_COLLISION_SCENARIO_S3_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S3_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS3Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    double projectile_half_extent_relative;
    double initial_gap_relative;
    double projectile_speed_mps;
    double target_floor_clearance_relative;
    double target_strike_height_fraction;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t post_contact_ticks;
    double projectile_mass_kg;
    double restitution;
    double friction;
    double maximum_penetration_relative;
    double minimum_response_impulse_kg_mps;
    double maximum_correction_relative;
    double maximum_energy_gain_relative;
    double minimum_projectile_velocity_change_mps;
    double minimum_floor_clearance_relative;
} BallRigidCollisionScenarioS3Descriptor3D;

typedef struct BallRigidCollisionScenarioS3Evidence3D {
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
    double contact_end_projectile_velocity_x_mps;
    double projectile_velocity_change_mps;
    double minimum_floor_clearance_m;
    char target_contact_child_id[64];
} BallRigidCollisionScenarioS3Evidence3D;

typedef struct BallRigidCollisionScenarioS3Result3D {
    BallRigidCollisionScenarioS3Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS3Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS3Result3D;

bool ball_rigid_collision_scenario_s3_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS3Descriptor3D* output);
bool ball_rigid_collision_scenario_s3_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS3Descriptor3D* output);
bool ball_rigid_collision_scenario_s3_descriptor_validate_3d(
    const BallRigidCollisionScenarioS3Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s3_run_3d(
    const BallRigidCollisionScenarioS3Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS3Result3D* output);

#endif
