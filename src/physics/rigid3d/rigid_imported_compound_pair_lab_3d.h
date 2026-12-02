#ifndef BALL_RIGID_IMPORTED_COMPOUND_PAIR_LAB_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_PAIR_LAB_3D_H

#include "physics/collision3d/collision_vhacd_runtime_asset_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
#include "physics/rigid3d/rigid_imported_compound_pair_evidence_3d.h"
#include "physics/rigid3d/rigid_imported_compound_pair_ccd_3d.h"
#include "physics/rigid3d/rigid_support_patch_3d.h"

typedef enum BallRigid3DImportedCompoundPairExperiment {
    BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_CENTERED = 0,
    BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_OBLIQUE,
    BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP,
    BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT,
    BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS
} BallRigid3DImportedCompoundPairExperiment;

typedef struct BallRigid3DImportedCompoundPairLabState {
    const char* profile_name;
    const char* source_profile_name;
    const char* title;
    const char* coordinate_system;
    bool native_z_up;
    BallRigid3DImportedCompoundPairExperiment experiment;
    double dt_s;
    unsigned long frame;
    unsigned long solver_frame;
    BallCollisionVec3 gravity_mps2;
    bool gravity_enabled;
    size_t active_wrench_count;
    BallCollisionVhacdRuntimeAsset3D wrench_asset;
    BallCollisionConvexAsset3D room_convex[3];
    BallCollisionCompoundAsset3D room_compound[3];
    BallRigid3DCompoundBody bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallRigid3DCompoundConstraintWorld world;
    BallRigid3DCompoundWorldConfig world_config;
    BallRigid3DCompoundWorldStepResult latest_world_result;
    BallRigid3DImportedCompoundPairFrameEvidence spawn_evidence;
    BallRigid3DImportedCompoundPairFrameEvidence frame_evidence;
    BallRigid3DImportedCompoundPairCcdResult latest_ccd;
    size_t ccd_limited_substeps;
    size_t ccd_persistent_body_skips;
    size_t ccd_stationary_body_skips;
    size_t ccd_body_cast_failures;
    size_t ccd_persistent_floor_skips;
    double earliest_ccd_fraction;
    double maximum_geometric_floor_penetration_m;
    double maximum_exact_body_penetration_m;
    double maximum_floor_coincident_body_penetration_m;
    size_t floor_coincident_body_overlap_frames;
    int first_floor_coincident_body_overlap_frame;
    size_t deepest_body_overlap_child_a;
    size_t deepest_body_overlap_child_b;
    double first_contact_prior_aabb_gap_m;
    double first_contact_prior_floor_clearance_m[2];
    size_t unexpected_exact_overlap_frames;
    size_t exact_floor_split_corrections;
    double maximum_exact_floor_split_correction_m;
    size_t exact_room_boundary_corrections;
    double maximum_exact_room_boundary_correction_m;
    size_t support_face_manifold_refreshes;
    size_t support_boundary_manifold_refreshes;
    size_t support_point_manifold_refreshes;
    size_t support_edge_manifold_refreshes;
    size_t split_refresh_passes;
    size_t split_corrections;
    double maximum_split_correction_m;
    bool spawn_evidence_valid;
    bool first_contact_before_floor;
    int first_floor_contact_frame;
    size_t postcondition_challenge_frames;
    BallRigid3DSupportPatch support_patch[2];
    BallRigid3DSupportPatch observed_floor_patch[2];
    BallCollisionVec3 current_floor_normal[2];
    double current_floor_impulse_kg_mps[2];
    double current_floor_tangent_impulse_kg_mps[2];
    double current_floor_correction_m[2];
    double current_floor_closing_before_mps[2];
    double current_floor_closing_after_mps[2];
    double current_floor_penetration_m[2];
    bool direct_floor_support[2];
    bool pair_support[2];
    size_t support_candidate_frames[2];
    size_t quiet_floor_contact_frames[2];
    bool sleeping[2];
    bool both_sleeping;
    size_t sleeping_hold_frames;
    int first_wrench_contact_frame;
    int last_wrench_contact_frame;
    int collision_completion_frame;
    size_t wrench_separation_frames;
    bool collision_complete;
    size_t collision_hold_frames;
    size_t first_wrench_child_a, first_wrench_child_b;
    bool first_contact_snapshot_valid;
    BallCollisionVec3 first_contact_point_m;
    BallCollisionVec3 first_contact_normal_from_a_to_b;
    double first_contact_penetration_m;
    double first_contact_impulse_kg_mps;
    double first_contact_tangent_impulse_kg_mps;
    double first_contact_correction_m;
    double first_contact_closing_speed_before_mps;
    double first_contact_closing_speed_after_mps;
    size_t first_contact_raw_points;
    size_t first_contact_retained_points;
    BallCollisionVec3 first_linear_velocity_delta_a;
    BallCollisionVec3 first_linear_velocity_delta_b;
    BallCollisionVec3 first_angular_velocity_a;
    BallCollisionVec3 first_angular_velocity_b;
    BallCollisionVec3 first_angular_velocity_delta_a;
    BallCollisionVec3 first_angular_velocity_delta_b;
    bool stability_challenge_active;
    bool stability_challenge_passed;
    unsigned stability_challenge_body_mask;
    size_t stability_challenge_frames;
    size_t stability_challenge_attempts;
    size_t stability_challenge_failures;
    size_t edge_escape_successes;
    BallCollisionVec3 stability_reference_position[2];
    BallCollisionQuat3D stability_reference_orientation[2];
    BallCollisionVec3 stability_challenge_axis[2];
    double stability_final_position_error_m;
    double stability_final_orientation_error_rad;
    double long_axis_up_alignment[2];
    double broad_face_up_alignment[2];
    BallCollisionVec3 initial_total_momentum;
    double initial_mechanical_energy_j;
    double current_mechanical_energy_j;
    double maximum_mechanical_energy_j;
    double maximum_step_energy_growth_j;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
    BallCollisionVec3 peak_absolute_angular_velocity[2];
    double maximum_penetration_m;
    size_t body_body_contact_frames;
    size_t simultaneous_constraint_frames;
    size_t contact_capacity_pressure_frames;
    bool room_contained;
} BallRigid3DImportedCompoundPairLabState;

bool ball_rigid3d_imported_compound_pair_lab_profile(const char* profile_name);
bool ball_rigid3d_imported_compound_pair_lab_init(
    const char* profile_name, BallRigid3DImportedCompoundPairLabState* out_state);
bool ball_rigid3d_imported_compound_pair_lab_step(
    BallRigid3DImportedCompoundPairLabState* state);
bool ball_rigid3d_imported_compound_pair_lab_diagnostics_write(
    const BallRigid3DImportedCompoundPairLabState* state,
    char* buffer, size_t buffer_size);
void ball_rigid3d_imported_compound_pair_lab_free(
    BallRigid3DImportedCompoundPairLabState* state);

#endif
