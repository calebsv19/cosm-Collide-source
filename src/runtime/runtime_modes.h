#ifndef BALL_BOUNCE_SIM_RUNTIME_MODES_H
#define BALL_BOUNCE_SIM_RUNTIME_MODES_H

#include <stdio.h>

int run_headless_summary_mode(FILE* stream, int scenario_index, int wall_solver_mode);
int run_rigid_state_summary_mode(FILE* stream, int scenario_index);
int run_rigid_runtime_summary_mode(FILE* stream, int scenario_index);
int run_rigid_polygon_runtime_summary_mode(FILE* stream, int scenario_index);
int run_rigid_compound_runtime_summary_mode(FILE* stream, int scenario_index);
int run_rigid_compound_contact_summary_mode(FILE* stream, int scenario_index);
int run_rigid_compound_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_pair_circle_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_pair_square_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_pair_hex_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_pair_compound_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_agent_scene_expectation_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_summary_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_pair_candidates_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_broadphase_filter_review_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_filtered_candidates_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_filtered_contact_census_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_part_collection_review_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_contact_census_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_response_summary_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_timeline_mode(FILE* stream, const char* set_name);
int run_rigid_multi_scene_review_artifacts_mode(FILE* stream, const char* set_name, const char* output_dir);
int run_rigid_runtime_world_body_set_mode(FILE* stream, const char* set_name);
int run_rigid_runtime_world_response_summary_mode(FILE* stream, const char* set_name);
int run_rigid_random_scene_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_step_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_risk_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_adaptive_step_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_toi_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_feedback_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_exact_ccd_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_contact_world_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile);
int run_rigid_random_scene_contact_audit_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile,
    const char* output_dir);
int run_rigid_random_scene_temporal_scan_mode(FILE* stream, const char* profile_name);
int run_rigid_contact_lab_audit_mode(FILE* stream, const char* lab_name, const char* output_dir);
int run_rigid_3d_foundation_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_contact_generation_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_contact_world_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_solver_response_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_two_sphere_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_view_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_view_fixture_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_runtime_view_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_two_sphere_view_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_view_artifact_mode(FILE* stream, const char* profile_name, const char* output_dir);
int run_rigid_3d_runtime_step_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_runtime_box_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_two_sphere_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_multi_sphere_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_mixed_shape_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_mixed_shape_diagnostic_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_sphere_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_rotating_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_sphere_rotating_box_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_box_box_dynamic_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_multi_box_oriented_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_world_runtime_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_foundation_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_temporal_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_multibody_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_contact_churn_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_degeneracy_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_perturbation_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_differential_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_sphere_polytope_differential_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_sphere_polytope_witness_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_polytope_manifold_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_polytope_manifold_persistence_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_polytope_persistence_trajectory_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_persistence_stress_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_mixed_convex_persistence_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_motion_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_cast_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_shadow_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_response_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_runtime_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_rotation_stress_audit_mode(FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_rotation_runtime_stress_audit_mode(
    FILE* stream, const char* profile_name);
int run_rigid_3d_convex_ccd_visual_compare_summary_mode(FILE* stream, const char* profile_name);
int run_rigid_generated_pair_fixture_summary_mode(FILE* stream, const char* set_name);
int run_rigid_generated_pair_contact_summary_mode(FILE* stream, const char* set_name);
int run_rigid_generated_pair_curated_contact_summary_mode(FILE* stream, const char* set_name);
int run_rigid_generated_pair_response_summary_mode(FILE* stream, const char* set_name);
int run_rigid_generated_pair_curated_response_summary_mode(FILE* stream, const char* set_name);
int run_rigid_generated_pair_visual_scene_mode(FILE* stream, const char* scene_name, const char* output_dir);
int run_rigid_pair_visual_scene_mode(FILE* stream, const char* scene_name, const char* output_dir);
int run_rigid_collision_timeline_mode(FILE* stream, const char* profile_name, const char* output_dir);
int run_rigid_polygon_contact_summary_mode(FILE* stream, int scenario_index);
int run_rigid_polygon_response_summary_mode(FILE* stream, int scenario_index);
int run_rigid_box_runtime_gate_summary_mode(FILE* stream, int scenario_index);
int run_rigid_box_angular_summary_mode(FILE* stream, int scenario_index);
int run_rigid_box_friction_summary_mode(FILE* stream, int scenario_index);
int run_contact_debug_summary_mode(FILE* stream, int scenario_index);
int run_collider_mask_fixture_summary_mode(FILE* stream, const char* fixture_name);
int run_collider_mask_outline_summary_mode(FILE* stream, const char* fixture_name);
int run_collider_mask_curated_fixture_summary_mode(FILE* stream, const char* set_name);
int run_collider_mask_decomposition_summary_mode(FILE* stream, const char* fixture_name);
int run_collider_mask_curated_decomposition_summary_mode(FILE* stream, const char* set_name);
int run_collider_mask_compound_summary_mode(FILE* stream, int scenario_index);
int run_collider_mask_curated_compound_summary_mode(FILE* stream, const char* set_name);
int run_collider_mask_runtime_contact_summary_mode(FILE* stream, int scenario_index);
int run_collider_mask_curated_runtime_contact_summary_mode(FILE* stream, const char* set_name);
int run_collider_mask_response_summary_mode(FILE* stream, int scenario_index);
int run_collider_mask_curated_response_summary_mode(FILE* stream, const char* set_name);
int run_headless_artifact_mode(
    int scenario_index,
    const char* output_dir,
    int wall_solver_mode,
    int rigid_runtime_render_mode);

#endif
