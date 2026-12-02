#ifndef BALL_BOUNCE_RIGID_CONTACT_WORLD_2D_H
#define BALL_BOUNCE_RIGID_CONTACT_WORLD_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_contact_behavior_diagnostics_2d.h"
#include "physics/rigid2d/rigid_contact_cache_2d.h"
#include "physics/rigid2d/rigid_contact_solver_2d.h"
#include "physics/rigid2d/rigid_random_scene_2d.h"

enum {
    BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D = 32,
    BALL_RIGID_CONTACT_WORLD_DEBUG_MAX_CONTACTS_2D = 32
};

typedef struct BallRigidContactWorldContact2D {
    const char* fixture_name;
    const char* source_kind;
    const char* source_detail;
    int pre_solve;
    int response_deferred;
    BallContactManifold2D manifold;
} BallRigidContactWorldContact2D;

typedef struct BallRigidContactWorldCollectionSummary2D {
    int fixture_count;
    int contact_count;
    int wall_contact_count;
    int body_contact_count;
    int one_point_manifold_count;
    int two_point_manifold_count;
    int max_points_per_manifold;
    int solve_mutations;
    int proxy_aabb_contact_count;
    int analytic_support_contact_count;
    int exact_polygon_contact_count;
    int exact_compound_contact_count;
    int contact_source_upgrade_ready;
    BallRigidContactWorldContact2D contacts[BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D];
} BallRigidContactWorldCollectionSummary2D;

typedef struct BallRigidContactWorldCcdBridgeSummary2D {
    int fixture_ready;
    int dynamic_pair_candidates;
    int discrete_end_contacts;
    int discrete_miss;
    int toi_contacts;
    int exact_polygon_contacts;
    int solver_contacts;
    int solver_points;
    int normal_reoriented;
    int runtime_default_changed;
    int runtime_step_ready;
    int runtime_step_frames;
    int runtime_step_pair_candidates;
    int runtime_step_discrete_misses;
    int runtime_step_toi_contacts;
    int runtime_step_solver_contacts;
    int runtime_step_final_contacts;
    int runtime_step_proxy_box_contacts;
    int runtime_step_exact_polygon_contacts;
    int runtime_step_rotated_exact_polygon_contacts;
    int runtime_step_mixed_shape_exact_polygon_contacts;
    int runtime_step_compound_exact_polygon_contacts;
    int runtime_step_compound_part_tests;
    int runtime_step_compound_part_contacts;
    int runtime_step_compound_stored_contacts;
    int runtime_step_compound_reduced_contacts;
    int runtime_step_compound_pending_contacts;
    double frame_dt_s;
    double toi_s;
    double remaining_dt_s;
    double relative_speed_mps;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double restitution_bias_mps;
    double normal_impulse_kg_mps;
    double max_overlap_after_discrete_m;
    BallContactManifold2D staged_contact;
} BallRigidContactWorldCcdBridgeSummary2D;

typedef struct BallRigidContactWorldPhaseSummary2D {
    int external_forces;
    int velocity_integration;
    int contact_generation;
    int ccd_timing_source;
    int manifold_preservation;
    int cache_warm_start;
    int velocity_solve;
    int position_integration;
    int split_position_correction;
    int sleep_classification;
    int runtime_readback;
} BallRigidContactWorldPhaseSummary2D;

typedef struct BallRigidContactSleepBodySummary2D {
    int body_id;
    const char* fixture_name;
    int contact_points;
    int stable_frames;
    int low_linear_velocity;
    int low_angular_velocity;
    int low_overlap;
    int support_geometry_valid;
    int one_point_support;
    int sleep_eligible;
    const char* awake_reason;
} BallRigidContactSleepBodySummary2D;

typedef struct BallRigidContactSleepClassificationSummary2D {
    int body_count;
    int dynamic_body_count;
    int evaluated_contacts;
    int tracked_bodies;
    int stable_frame_threshold;
    int low_linear_velocity_bodies;
    int low_angular_velocity_bodies;
    int low_overlap_contacts;
    int support_contacts;
    int two_point_supports;
    int one_point_supports;
    int valid_support_geometry;
    int sleep_eligible_bodies;
    int awake_one_point_support_bodies;
    int awake_unstable_support_bodies;
    int awake_motion_bodies;
    int asleep_mutations;
    int manual_angular_damping;
    double linear_sleep_threshold_mps;
    double angular_sleep_threshold_radps;
    double support_margin_min_m;
    BallRigidContactSleepBodySummary2D bodies[8];
} BallRigidContactSleepClassificationSummary2D;

typedef struct BallRigidContactWorldSummary2D {
    BallRigidRandomScene2D scene;
    BallRigidContactSolverConfig2D solver_config;
    BallRigidContactCacheConfig2D cache_config;
    BallRigidContactWorldPhaseSummary2D phases;
    int frame_count;
    int body_count;
    int default_runtime_changed;
    int old_step_owner_present;
    int exact_split_present;
    int rollback_selector_planned;
    int module_boundary_ready;
    BallRigidContactWorldCollectionSummary2D collection;
    BallRigidContactWorldCcdBridgeSummary2D ccd_bridge;
    BallRigidContactVelocitySolveSummary2D velocity_solve;
    BallRigidContactPositionCorrectionSummary2D position_correction;
    BallRigidContactSleepClassificationSummary2D sleep_classification;
    BallRigidContactBehaviorDiagnostics2D behavior_diagnostics;
} BallRigidContactWorldSummary2D;

typedef struct BallRigidContactWorldDebugContact2D {
    const char* source_kind;
    const char* source_detail;
    int body_a_id;
    int body_b_id;
    int contact_point_count;
    double penetration_depth_m;
    BallCollisionVec2 normal_from_a_to_b;
    BallCollisionVec2 contact_points_m[BALL_CONTACT_MAX_POINTS_2D];
} BallRigidContactWorldDebugContact2D;

typedef struct BallRigidContactWorldDebugSnapshot2D {
    int frame_index;
    int contact_count;
    int wall_contact_count;
    int body_contact_count;
    int proxy_aabb_contact_count;
    int exact_polygon_contact_count;
    int exact_compound_contact_count;
    int compound_pending_contact_count;
    int velocity_solve_applied;
    BallRigidContactVelocitySolveSummary2D velocity_solve;
    BallRigidContactWorldDebugContact2D contacts[BALL_RIGID_CONTACT_WORLD_DEBUG_MAX_CONTACTS_2D];
} BallRigidContactWorldDebugSnapshot2D;

bool ball_rigid_contact_world_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidContactWorldSummary2D* out_summary);

bool ball_rigid_contact_world_summary_init_with_stage(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidContactWorldSummary2D* out_summary,
    const char** out_failure_stage);

bool ball_rigid_contact_world_summary_write(
    const BallRigidContactWorldSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_contact_world_runtime_step_random_scene(
    BallRigidRandomSceneRuntime2D* runtime);

bool ball_rigid_contact_world_runtime_step_random_scene_debug(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidContactWorldDebugSnapshot2D* out_debug_snapshot);

#endif
