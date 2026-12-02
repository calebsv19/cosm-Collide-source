#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_2D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/rigid2d/rigid_random_scene_exact_response_2d.h"
#include "physics/rigid2d/rigid_random_scene_resting_audit_2d.h"
#include "physics/rigid2d/rigid_world_2d.h"

enum {
    BALL_RIGID_RANDOM_SCENE_MAX_BODIES = 8,
    BALL_RIGID_RANDOM_SCENE_MAX_COMPOUNDS = 4,
    BALL_RIGID_RANDOM_SCENE_BODY_ID_BASE = 2401,
    BALL_RIGID_RANDOM_SCENE_STEP_FRAMES = 120,
    BALL_RIGID_RANDOM_SCENE_STEP_SAMPLE_STRIDE = 30,
    BALL_RIGID_RANDOM_SCENE_STEP_MAX_SAMPLES = 5,
    BALL_RIGID_RANDOM_SCENE_STEP_TRACE_MAX_FRAMES = 5,
    BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS = 8,
    BALL_RIGID_RANDOM_SCENE_FEEDBACK_MAX_TICKS_PER_RENDER = 8,
    BALL_RIGID_RANDOM_SCENE_RISK_KIND_NONE = 0,
    BALL_RIGID_RANDOM_SCENE_RISK_KIND_PAIR = 1,
    BALL_RIGID_RANDOM_SCENE_RISK_KIND_WALL = 2,
    BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE = 0,
    BALL_RIGID_RANDOM_SCENE_TOI_KIND_PAIR = 1,
    BALL_RIGID_RANDOM_SCENE_TOI_KIND_WALL = 2
};

typedef struct BallRigidRandomSceneConfig2D {
    uint64_t seed;
    const char* profile_name;
    int body_count_min;
    int body_count_max;
    double room_width_m;
    double room_height_m;
    double gravity_y_mps2;
    double fixed_dt_s;
    double density_kg_per_m2;
    double restitution;
    double friction;
} BallRigidRandomSceneConfig2D;

typedef struct BallRigidRandomSceneBodyDescriptor2D {
    int body_id;
    const char* role;
    const char* fixture_label;
    const char* shape_family;
    BallCollisionShapeKind2D world_shape_kind;
    BallCollisionShape2D exact_convex_shape;
    int exact_convex_available;
    int exact_compound_index;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    double angle_rad;
    double angular_velocity_radps;
    double mass_kg;
    double inverse_mass;
    double inertia_kg_m2;
    double inverse_inertia;
    BallCollisionVec2 local_center_of_mass_m;
    BallCollisionAabb2D local_aabb;
    int compound_part_count;
    int polygon_vertex_count;
} BallRigidRandomSceneBodyDescriptor2D;

typedef struct BallRigidRandomScene2D {
    BallRigidRandomSceneConfig2D config;
    BallRigidWorld2D world;
    int body_count;
    int compound_body_count;
    int polygon_body_count;
    int proxy_shape_count;
    uint64_t generator_final_state;
    BallRigidRandomSceneBodyDescriptor2D bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES];
    BallCollisionCompoundShape2D compounds[BALL_RIGID_RANDOM_SCENE_MAX_COMPOUNDS];
} BallRigidRandomScene2D;

typedef struct BallRigidRandomSceneStepSample2D {
    int frame_index;
    double time_s;
    int contact_count;
    BallCollisionVec2 first_body_position_m;
    BallCollisionVec2 first_body_velocity_mps;
    double first_body_angle_rad;
    double first_body_angular_velocity_radps;
    BallCollisionVec2 last_body_position_m;
    BallCollisionVec2 last_body_velocity_mps;
    double last_body_angle_rad;
    double last_body_angular_velocity_radps;
} BallRigidRandomSceneStepSample2D;

typedef struct BallRigidRandomSceneStepTraceFrame2D {
    int frame_index;
    double time_s;
    int contact_count;
    int risk_kind;
    int risk_body_a_id;
    int risk_body_b_id;
    int risk_wall_id;
    int recommended_substeps;
    double risk_score;
    double projected_overlap_m;
    double current_overlap_m;
    double first_body_x_m;
    double first_body_y_m;
    double first_body_vx_mps;
    double first_body_vy_mps;
    double first_body_angle_rad;
    double first_body_angular_velocity_radps;
    double last_body_x_m;
    double last_body_y_m;
    double last_body_vx_mps;
    double last_body_vy_mps;
    double last_body_angle_rad;
    double last_body_angular_velocity_radps;
} BallRigidRandomSceneStepTraceFrame2D;

typedef struct BallRigidRandomSceneRiskFrame2D {
    int frame_index;
    double time_s;
    double fixed_dt_s;
    int pair_count;
    int wall_candidate_count;
    int current_overlap_count;
    int projected_overlap_count;
    int worst_kind;
    int worst_body_a_id;
    int worst_body_b_id;
    int worst_wall_id;
    int recommended_substeps;
    double worst_score;
    double max_relative_speed_mps;
    double max_motion_fraction;
    double worst_gap_m;
    double worst_projected_overlap_m;
    double worst_current_overlap_m;
    double smallest_extent_m;
} BallRigidRandomSceneRiskFrame2D;

typedef struct BallRigidRandomSceneRiskSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int risk_frame_count;
    int medium_risk_frame_count;
    int high_risk_frame_count;
    BallRigidRandomSceneRiskFrame2D worst_frame;
} BallRigidRandomSceneRiskSummary2D;

typedef struct BallRigidRandomSceneAdaptiveFrame2D {
    int frame_index;
    int requested_substeps;
    int applied_substeps;
    int contact_count;
    double fixed_dt_s;
    double substep_dt_s;
    double pre_max_overlap_m;
    double post_max_overlap_m;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    BallRigidRandomSceneRiskFrame2D risk_frame;
} BallRigidRandomSceneAdaptiveFrame2D;

typedef struct BallRigidRandomSceneAdaptiveSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int adaptive_frame_count;
    int medium_adaptive_frame_count;
    int high_adaptive_frame_count;
    int adaptive_substep_total;
    int max_adaptive_substeps;
    int fixed_total_contacts_solved;
    int adaptive_total_contacts_solved;
    double fixed_max_overlap_m;
    double adaptive_max_overlap_m;
    double max_overlap_reduction_m;
    BallRigidRandomSceneAdaptiveFrame2D worst_adaptive_frame;
    BallRigidRandomSceneRiskFrame2D worst_risk_frame;
} BallRigidRandomSceneAdaptiveSummary2D;

typedef struct BallRigidRandomSceneToiFrame2D {
    int frame_index;
    int hit_kind;
    int body_a_id;
    int body_b_id;
    int wall_id;
    int candidate_count;
    int used_toi;
    int fallback_used;
    int contact_count;
    int first_segment_contact_count;
    int staged_contact_count;
    int exact_source_selected;
    int proxy_guard_selected;
    int fallback_substeps;
    double fixed_dt_s;
    double toi_s;
    double first_segment_dt_s;
    double remaining_dt_s;
    double pre_max_overlap_m;
    double post_max_overlap_m;
    double risk_score;
    double staged_solve_impulse_kg_mps;
    double staged_solve_correction_m;
} BallRigidRandomSceneToiFrame2D;

typedef struct BallRigidRandomSceneToiSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int toi_frame_count;
    int toi_hit_frame_count;
    int fallback_frame_count;
    int fixed_total_contacts_solved;
    int adaptive_total_contacts_solved;
    int toi_total_contacts_solved;
    double fixed_max_overlap_m;
    double adaptive_max_overlap_m;
    double toi_max_overlap_m;
    double adaptive_to_toi_reduction_m;
    BallRigidRandomSceneToiFrame2D worst_toi_frame;
    BallRigidRandomSceneRiskFrame2D worst_risk_frame;
} BallRigidRandomSceneToiSummary2D;

typedef struct BallRigidRandomSceneFeedbackSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int adaptive_feedback_frame_count;
    int high_effort_frame_count;
    int toi_feedback_frame_count;
    int fallback_feedback_frame_count;
    int max_adaptive_substeps;
    int max_ticks_per_render;
    int slowdown_event_count;
    int dropped_tick_count;
    double dropped_time_s;
    double max_overlap_m;
} BallRigidRandomSceneFeedbackSummary2D;

typedef struct BallRigidRandomSceneExactCcdSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int body_count;
    int exact_source_body_count;
    int convex_source_count;
    int compound_source_count;
    int proxy_only_body_count;
    int convex_vertex_total;
    int compound_part_total;
    int pair_candidate_count;
    int wall_candidate_count;
    int exact_ca_frame_count;
    int exact_ca_hit_frame_count;
    int exact_ca_fallback_frame_count;
    int exact_ca_pair_candidate_count;
    int exact_ca_wall_candidate_count;
    int exact_ca_exact_source_selected_count;
    int exact_ca_proxy_guard_selected_count;
    int exact_ca_response_ready_frame_count;
    int exact_ca_response_miss_frame_count;
    int exact_ca_staged_response_frame_count;
    int exact_ca_unstaged_response_miss_frame_count;
    int fixed_total_contacts_solved;
    int adaptive_total_contacts_solved;
    int proxy_toi_total_contacts_solved;
    int exact_ca_total_contacts_solved;
    int exact_ca_staged_solve_frame_count;
    int exact_ca_staged_solve_contact_count;
    int exact_ca_shadow_response_stable;
    int exact_ca_shadow_overlap_improved;
    int exact_ca_shadow_visual_gate_ready;
    double fixed_max_overlap_m;
    double adaptive_max_overlap_m;
    double proxy_toi_max_overlap_m;
    double exact_ca_max_overlap_m;
    double exact_ca_to_proxy_reduction_m;
    double exact_ca_staged_solve_impulse_kg_mps;
    double exact_ca_staged_solve_correction_m;
    BallRigidRandomSceneToiFrame2D worst_exact_ca_frame;
    int hardening_seed_count;
    int hardening_improved_seed_count;
    int hardening_parity_seed_count;
    int hardening_regressed_seed_count;
    uint64_t hardening_worst_seed;
    uint64_t response_miss_worst_seed;
    double hardening_best_reduction_m;
    double hardening_worst_regression_m;
    int hardening_response_miss_seed_count;
    int hardening_staged_response_seed_count;
    int hardening_unstaged_response_miss_seed_count;
    int hardening_shadow_stable_seed_count;
    int response_staging_required;
    int response_staging_clears_current_seed;
    BallRigidRandomSceneGlancingResponseSummary2D glancing_response;
    BallRigidRandomSceneRestingAuditSummary2D resting_audit;
    BallRigidRandomSceneRestingSolverSummary2D resting_solver;
    int visual_long_window_count;
    int visual_long_frame_count;
    int visual_long_attempt_count;
    int visual_long_solve_count;
    int visual_long_proxy_fallback_count;
    int visual_long_miss_count;
    int visual_long_invalid_number_count;
    int visual_long_accounted;
    int visual_long_resting_solver_frame_count;
    int visual_long_resting_solver_contact_count;
    int visual_long_resting_solver_warm_start_count;
    int visual_long_resting_solver_static_hold_count;
    int visual_long_resting_solver_sleep_eligible_count;
    int visual_long_wall_resting_solver_frame_count;
    int visual_long_wall_resting_solver_contact_count;
    int visual_long_wall_resting_solver_multi_point_count;
    int visual_long_wall_resting_solver_static_hold_count;
    int visual_long_wall_resting_solver_angular_reduced_count;
    int visual_long_wall_resting_solver_sleep_eligible_count;
    double visual_long_wall_resting_solver_max_abs_angular_before_radps;
    double visual_long_wall_resting_solver_max_abs_angular_after_radps;
    int visual_long_resting_scan_pair_candidates;
    int visual_long_resting_scan_no_contact;
    int visual_long_resting_scan_static_or_wall;
    int visual_long_resting_scan_penetration_too_deep;
    int visual_long_resting_scan_normal_speed_too_fast;
    int visual_long_resting_scan_relative_speed_too_fast;
    int visual_long_resting_scan_angular_too_fast;
    int visual_long_resting_scan_one_point_contact;
    int visual_long_resting_scan_applied;
    double visual_long_resting_scan_max_abs_angular_radps;
    int visual_resting_fixture_ready;
    int visual_resting_fixture_frames;
    int visual_resting_fixture_contacts;
    int visual_resting_fixture_warm_started;
    int visual_resting_fixture_static_hold;
    int visual_resting_fixture_sleep_eligible;
    int visual_resting_wall_gap_ready;
    int visual_resting_wall_gap_exact_contacts;
    int visual_resting_wall_gap_runtime_wall_points;
    int visual_resting_wall_gap_static_or_wall;
    double visual_resting_wall_gap_angular_before_radps;
    int visual_resting_wall_gap_solver_frames;
    int visual_resting_wall_gap_solver_contacts;
    int visual_resting_wall_gap_solver_multi_point;
    int visual_resting_wall_gap_solver_static_hold;
    int visual_resting_wall_gap_solver_angular_reduced;
    double visual_resting_wall_gap_angular_after_radps;
    int runtime_cutover_ready;
    int runtime_behavior_changed;
} BallRigidRandomSceneExactCcdSummary2D;

typedef struct BallRigidRandomSceneStepSummary2D {
    BallRigidRandomScene2D scene;
    int frame_count;
    int sample_stride;
    int sample_count;
    int frames_with_contacts;
    int max_contacts_per_frame;
    int final_contact_count;
    int escaped_body_count;
    int invalid_number_count;
    int total_contacts_solved;
    double max_overlap_m;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    int contact_world_ccd_pair_candidate_count;
    int contact_world_ccd_pair_discrete_miss_count;
    int contact_world_ccd_pair_toi_contact_count;
    int contact_world_ccd_pair_solver_contact_count;
    int contact_world_ccd_pair_frame_count;
    int contact_world_ccd_pair_proxy_box_contact_count;
    int contact_world_ccd_pair_exact_polygon_contact_count;
    int contact_world_ccd_pair_rotated_exact_polygon_contact_count;
    int contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count;
    int contact_world_ccd_pair_compound_exact_polygon_contact_count;
    int contact_world_ccd_pair_compound_part_test_count;
    int contact_world_ccd_pair_compound_part_contact_count;
    int contact_world_ccd_pair_compound_stored_contact_count;
    int contact_world_ccd_pair_compound_reduced_contact_count;
    int contact_world_ccd_pair_compound_pending_count;
    double kinetic_energy_initial_j;
    double kinetic_energy_final_j;
    double kinetic_energy_ratio;
    int risk_frame_count;
    int medium_risk_frame_count;
    int high_risk_frame_count;
    BallRigidRandomSceneRiskFrame2D worst_risk_frame;
    int trace_frame_count;
    BallRigidRandomSceneStepTraceFrame2D trace_frames[BALL_RIGID_RANDOM_SCENE_STEP_TRACE_MAX_FRAMES];
    BallRigidRandomSceneStepSample2D samples[BALL_RIGID_RANDOM_SCENE_STEP_MAX_SAMPLES];
} BallRigidRandomSceneStepSummary2D;

typedef struct BallRigidRandomSceneRuntime2D {
    BallRigidRandomScene2D scene;
    BallRigidBody2D bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES];
    int frame_index;
    int last_contact_count;
    int total_contacts_solved;
    int escaped_body_count;
    int invalid_number_count;
    double max_overlap_m;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    int contact_world_ccd_pair_candidate_count;
    int contact_world_ccd_pair_discrete_miss_count;
    int contact_world_ccd_pair_toi_contact_count;
    int contact_world_ccd_pair_solver_contact_count;
    int contact_world_ccd_pair_frame_count;
    int contact_world_ccd_pair_proxy_box_contact_count;
    int contact_world_ccd_pair_exact_polygon_contact_count;
    int contact_world_ccd_pair_rotated_exact_polygon_contact_count;
    int contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count;
    int contact_world_ccd_pair_compound_exact_polygon_contact_count;
    int contact_world_ccd_pair_compound_part_test_count;
    int contact_world_ccd_pair_compound_part_contact_count;
    int contact_world_ccd_pair_compound_stored_contact_count;
    int contact_world_ccd_pair_compound_reduced_contact_count;
    int contact_world_ccd_pair_compound_pending_count;
    int risk_frame_count;
    int medium_risk_frame_count;
    int high_risk_frame_count;
    BallRigidRandomSceneRiskFrame2D current_risk_frame;
    BallRigidRandomSceneRiskFrame2D worst_risk_frame;
    int adaptive_frame_count;
    int medium_adaptive_frame_count;
    int high_adaptive_frame_count;
    int adaptive_substep_total;
    int max_adaptive_substeps;
    int last_adaptive_substeps;
    BallRigidRandomSceneAdaptiveFrame2D current_adaptive_frame;
    BallRigidRandomSceneAdaptiveFrame2D worst_adaptive_frame;
    int toi_frame_count;
    int toi_hit_frame_count;
    int toi_fallback_frame_count;
    BallRigidRandomSceneToiFrame2D current_toi_frame;
    BallRigidRandomSceneToiFrame2D worst_toi_frame;
    int exact_ccd_visual_policy_enabled;
    int exact_ccd_attempt_frame_count;
    int exact_ccd_solve_frame_count;
    int exact_ccd_proxy_fallback_frame_count;
    int exact_ccd_miss_frame_count;
    int exact_ccd_resting_solver_frame_count;
    int exact_ccd_resting_solver_contact_count;
    int exact_ccd_resting_solver_warm_start_count;
    int exact_ccd_resting_solver_static_hold_count;
    int exact_ccd_resting_solver_sleep_eligible_count;
    int exact_ccd_wall_resting_solver_frame_count;
    int exact_ccd_wall_resting_solver_contact_count;
    int exact_ccd_wall_resting_solver_multi_point_count;
    int exact_ccd_wall_resting_solver_static_hold_count;
    int exact_ccd_wall_resting_solver_angular_reduced_count;
    int exact_ccd_wall_resting_solver_sleep_eligible_count;
    double exact_ccd_wall_resting_solver_max_abs_angular_before_radps;
    double exact_ccd_wall_resting_solver_max_abs_angular_after_radps;
    int exact_ccd_resting_scan_pair_candidates;
    int exact_ccd_resting_scan_no_contact;
    int exact_ccd_resting_scan_static_or_wall;
    int exact_ccd_resting_scan_penetration_too_deep;
    int exact_ccd_resting_scan_normal_speed_too_fast;
    int exact_ccd_resting_scan_relative_speed_too_fast;
    int exact_ccd_resting_scan_angular_too_fast;
    int exact_ccd_resting_scan_one_point_contact;
    int exact_ccd_resting_scan_applied;
    double exact_ccd_resting_scan_max_abs_angular_radps;
    int exact_ccd_resting_cache_body_a_id;
    int exact_ccd_resting_cache_body_b_id;
    int exact_ccd_resting_cache_contact_count;
    double exact_ccd_resting_cache_normal_impulse_kg_mps;
    double exact_ccd_resting_cache_tangent_impulse_kg_mps;
    int feedback_render_frame_count;
    int feedback_last_ticks_this_render;
    int feedback_max_ticks_this_render;
    int feedback_max_ticks_per_render;
    int feedback_slowdown_event_count;
    int feedback_dropped_tick_count;
    double feedback_last_dropped_time_s;
    double feedback_dropped_time_s;
} BallRigidRandomSceneRuntime2D;

BallRigidRandomSceneConfig2D ball_rigid_random_scene_config_default(void);
const char* ball_rigid_random_scene_default_profile_name(void);
uint64_t ball_rigid_random_scene_default_seed(void);

bool ball_rigid_random_scene_parse_seed(const char* text, uint64_t* out_seed);
bool ball_rigid_random_scene_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomScene2D* out_scene);
bool ball_rigid_random_scene_write_summary(
    const BallRigidRandomScene2D* scene,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_step_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneStepSummary2D* out_summary);
bool ball_rigid_random_scene_step_summary_write(
    const BallRigidRandomSceneStepSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_risk_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneRiskSummary2D* out_summary);
bool ball_rigid_random_scene_risk_summary_write(
    const BallRigidRandomSceneRiskSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_adaptive_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneAdaptiveSummary2D* out_summary);
bool ball_rigid_random_scene_adaptive_summary_write(
    const BallRigidRandomSceneAdaptiveSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_toi_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneToiSummary2D* out_summary);
bool ball_rigid_random_scene_toi_summary_write(
    const BallRigidRandomSceneToiSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_feedback_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneFeedbackSummary2D* out_summary);
bool ball_rigid_random_scene_feedback_summary_write(
    const BallRigidRandomSceneFeedbackSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_exact_ccd_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneExactCcdSummary2D* out_summary);
bool ball_rigid_random_scene_exact_ccd_summary_write(
    const BallRigidRandomSceneExactCcdSummary2D* summary,
    char* buffer,
    size_t buffer_size);
void ball_rigid_random_scene_feedback_observe_render(
    BallRigidRandomSceneRuntime2D* runtime,
    int ticks_this_render,
    double dropped_time_s);
bool ball_rigid_random_scene_runtime_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneRuntime2D* out_runtime);
bool ball_rigid_random_scene_runtime_step(BallRigidRandomSceneRuntime2D* runtime);
bool ball_rigid_random_scene_runtime_step_adaptive(BallRigidRandomSceneRuntime2D* runtime);
bool ball_rigid_random_scene_runtime_step_toi(BallRigidRandomSceneRuntime2D* runtime);
bool ball_rigid_random_scene_runtime_step_exact_ccd(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidRandomSceneToiFrame2D* out_frame);
bool ball_rigid_random_scene_runtime_step_visual_exact_ccd(BallRigidRandomSceneRuntime2D* runtime);
bool ball_rigid_random_scene_runtime_integrate_dt(
    BallRigidRandomSceneRuntime2D* runtime,
    double dt_s,
    int* out_contact_count);
bool ball_rigid_random_scene_runtime_report_write(
    const BallRigidRandomSceneRuntime2D* runtime,
    const char* reason,
    char* buffer,
    size_t buffer_size);

#endif
