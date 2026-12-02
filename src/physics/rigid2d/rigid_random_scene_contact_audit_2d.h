#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_CONTACT_AUDIT_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_CONTACT_AUDIT_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid2d/rigid_contact_world_2d.h"
#include "physics/rigid2d/rigid_random_scene_2d.h"

enum {
    BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_PRE_FRAMES = 5,
    BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_POST_FRAMES = 5,
    BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_MAX_FRAMES = 19,
    BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_SCAN_FRAMES = 180
};

typedef struct BallRigidRandomSceneContactAuditFrame2D {
    const char* fixture_name;
    const char* expected_source_bucket;
    double expected_max_depth_m;
    BallCollisionVec2 expected_normal_from_a_to_b;
    double expected_min_normal_dot;
    int expected_min_contact_points;
    int expected_max_contact_points;
    double solver_baseline_position_slop_m;
    double solver_tuned_position_slop_m;
    double solver_baseline_max_depth_after_m;
    double solver_tuned_max_depth_after_m;
    double solver_depth_improvement_m;
    int solver_velocity_solve_applied;
    int solver_velocity_point_count;
    int solver_velocity_prepared_constraints;
    int solver_velocity_normal_impulse_points;
    int solver_velocity_tangent_impulse_points;
    int solver_velocity_friction_clamp_count;
    int solver_velocity_restitution_bias_points;
    int solver_velocity_restitution_suppressed_points;
    int solver_velocity_angular_changed_bodies;
    double solver_velocity_total_abs_tangent_impulse_kg_mps;
    double solver_velocity_total_friction_capacity_kg_mps;
    double solver_velocity_friction_capacity_utilization;
    double solver_velocity_worst_normal_speed_after_mps;
    double solver_velocity_max_abs_tangent_speed_before_mps;
    double solver_velocity_max_abs_tangent_speed_without_friction_mps;
    double solver_velocity_max_abs_tangent_speed_after_mps;
    double temporal_response_normal_impulse_delta_kg_mps;
    double temporal_response_correction_depth_delta_m;
    int temporal_contact_generated;
    int temporal_response_applied;
    int temporal_same_frame_response;
    int temporal_late_response_candidate;
    int temporal_response_without_contact_candidate;
    int frame_index;
    int relative_index;
    double time_s;
    int contact_count;
    int event_frame;
    int toi_contact_delta;
    int proxy_box_contact_delta;
    int exact_polygon_contact_delta;
    int compound_exact_polygon_contact_delta;
    int compound_part_contact_delta;
    int compound_pending_delta;
    int risk_kind;
    int risk_body_a_id;
    int risk_body_b_id;
    double risk_score;
    double current_overlap_m;
    double projected_overlap_m;
    double max_overlap_m;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    BallRigidContactWorldDebugSnapshot2D contact_debug;
    BallRigidBody2D bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES];
} BallRigidRandomSceneContactAuditFrame2D;

typedef struct BallRigidRandomSceneContactAudit2D {
    const char* profile_name;
    uint64_t seed;
    int scan_frame_count;
    int event_found;
    int event_frame_index;
    const char* event_kind;
    const char* event_source_bucket;
    int frame_count;
    int body_count;
    int first_relative_frame;
    int last_relative_frame;
    int contact_frames_in_window;
    int max_contacts_in_window;
    int toi_contact_count;
    int proxy_box_contact_count;
    int exact_polygon_contact_count;
    int compound_exact_polygon_contact_count;
    int compound_part_contact_count;
    int compound_pending_count;
    double max_overlap_m;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    BallRigidRandomScene2D scene;
    BallRigidRandomSceneContactAuditFrame2D frames[BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_MAX_FRAMES];
} BallRigidRandomSceneContactAudit2D;

bool ball_rigid_random_scene_contact_audit_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneContactAudit2D* out_audit);

bool ball_rigid_random_scene_contact_audit_write_summary(
    const BallRigidRandomSceneContactAudit2D* audit,
    char* buffer,
    size_t buffer_size);

#endif
