#ifndef BALL_RIGID_COLLISION_SCENARIO_S4_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_S4_3D_H

#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidCollisionScenarioS4Descriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    size_t authored_before_region_index;
    size_t authored_after_region_index;
    BallCollisionVec3 source_seam_anchor_m;
    BallCollisionVec3 source_path_direction;
    BallCollisionVec3 source_support_normal;
    double slider_half_extent_relative;
    double initial_overlap_relative;
    double pre_seam_distance_relative;
    double post_seam_distance_relative;
    double seam_band_relative;
    double initial_tangential_speed_mps;
    bool controlled_tangential_drive;
    double gravity_mps2;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t post_seam_hold_ticks;
    double slider_mass_kg;
    double restitution;
    double friction;
    double maximum_penetration_relative;
    double minimum_support_impulse_kg_mps;
    double maximum_support_impulse_kg_mps;
    double maximum_correction_relative;
    double maximum_energy_gain_relative;
    double minimum_post_seam_tangential_speed_mps;
    uint32_t maximum_contact_gap_ticks;
} BallRigidCollisionScenarioS4Descriptor3D;

typedef struct BallRigidCollisionScenarioS4Evidence3D {
    uint64_t first_contact_tick;
    uint64_t pre_seam_contact_tick;
    uint64_t seam_crossing_tick;
    uint64_t post_seam_contact_tick;
    uint64_t completion_tick;
    uint32_t geometric_seam_crossings;
    uint32_t contact_gap_ticks;
    uint64_t contacted_target_children_mask;
    double characteristic_length_m;
    double maximum_penetration_m;
    double maximum_normal_impulse_kg_mps;
    double maximum_position_correction_m;
    double initial_mechanical_energy_j;
    double maximum_mechanical_energy_j;
    double final_tangential_speed_mps;
    double final_progress_m;
    BallCollisionVec3 seam_anchor_principal_m;
    BallCollisionVec3 path_direction_principal;
    BallCollisionVec3 support_normal_principal;
    char pre_seam_contact_id[64];
    char seam_contact_id[64];
    char post_seam_contact_id[64];
} BallRigidCollisionScenarioS4Evidence3D;

typedef struct BallRigidCollisionScenarioS4Result3D {
    BallRigidCollisionScenarioS4Descriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionScenarioS4Evidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioS4Result3D;

bool ball_rigid_collision_scenario_s4_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS4Descriptor3D* output);
bool ball_rigid_collision_scenario_s4_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS4Descriptor3D* output);
bool ball_rigid_collision_scenario_s4_descriptor_validate_3d(
    const BallRigidCollisionScenarioS4Descriptor3D* descriptor);
bool ball_rigid_collision_scenario_s4_run_3d(
    const BallRigidCollisionScenarioS4Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS4Result3D* output);

#endif
