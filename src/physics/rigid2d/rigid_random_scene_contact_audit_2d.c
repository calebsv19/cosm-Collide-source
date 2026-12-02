// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_contact_audit_2d.h"

#include "physics/rigid2d/rigid_contact_world_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

#include <stdio.h>
#include <string.h>

typedef struct BallRigidRandomSceneContactAuditScanFrame2D {
    BallRigidRandomSceneContactAuditFrame2D frame;
    int event_candidate;
    const char* event_kind;
    const char* event_source_bucket;
} BallRigidRandomSceneContactAuditScanFrame2D;

static void audit_capture_velocity_summary(
    const BallRigidContactVelocitySolveSummary2D* summary,
    BallRigidRandomSceneContactAuditFrame2D* out_frame);
static bool audit_record_position_solve_comparison_for_contacts(
    BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallContactManifold2D* contacts,
    int contact_count,
    int body_count);

static bool audit_init_runtime_stack_fixture(BallRigidRandomSceneContactAudit2D* out_audit);
static bool audit_init_runtime_stack_drift_stress_fixture(BallRigidRandomSceneContactAudit2D* out_audit);
static bool audit_init_runtime_stack_tilt_breakaway_fixture(BallRigidRandomSceneContactAudit2D* out_audit);
static bool audit_init_runtime_stack_topple_followthrough_fixture(BallRigidRandomSceneContactAudit2D* out_audit);

typedef enum BallRuntimeStackFixtureMode2D {
    BALL_RUNTIME_STACK_FIXTURE_STRAIGHT = 0,
    BALL_RUNTIME_STACK_FIXTURE_DRIFT_STRESS = 1,
    BALL_RUNTIME_STACK_FIXTURE_TILT_BREAKAWAY = 2,
    BALL_RUNTIME_STACK_FIXTURE_TOPPLE_FOLLOWTHROUGH = 3
} BallRuntimeStackFixtureMode2D;

static const char* audit_source_bucket(
    int proxy_box_delta,
    int exact_polygon_delta,
    int compound_exact_delta,
    int compound_part_delta,
    int compound_pending_delta,
    int toi_delta,
    int contact_count) {
    if (compound_exact_delta > 0 || compound_part_delta > 0) {
        return "exact_compound";
    }
    if (exact_polygon_delta > 0) {
        return "exact_polygon";
    }
    if (proxy_box_delta > 0) {
        return "proxy_aabb";
    }
    if (compound_pending_delta > 0) {
        return "compound_pending";
    }
    if (toi_delta > 0) {
        return "toi_unknown_source";
    }
    if (contact_count > 0) {
        return "discrete_source_pending";
    }
    return "none";
}

static const char* audit_source_bucket_from_debug(
    const BallRigidContactWorldDebugSnapshot2D* snapshot,
    const char* fallback) {
    if (snapshot == NULL || snapshot->contact_count <= 0) {
        return fallback != NULL ? fallback : "none";
    }
    if (snapshot->exact_compound_contact_count > 0) {
        return "exact_compound";
    }
    if (snapshot->exact_polygon_contact_count > 0) {
        return "exact_polygon";
    }
    if (snapshot->proxy_aabb_contact_count > 0) {
        return "proxy_aabb";
    }
    if (snapshot->compound_pending_contact_count > 0) {
        return "compound_pending";
    }
    return snapshot->contacts[0].source_detail != NULL
        ? snapshot->contacts[0].source_detail
        : (fallback != NULL ? fallback : "unknown");
}

static void audit_capture_frame(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidContactWorldDebugSnapshot2D* debug_snapshot,
    int step_frame_index,
    int event_frame,
    int toi_delta,
    int proxy_box_delta,
    int exact_polygon_delta,
    int compound_exact_delta,
    int compound_part_delta,
    int compound_pending_delta,
    double response_normal_impulse_delta_kg_mps,
    double response_correction_depth_delta_m,
    BallRigidRandomSceneContactAuditFrame2D* out_frame) {
    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->frame_index = step_frame_index;
    out_frame->relative_index = 0;
    out_frame->time_s = (double)step_frame_index * runtime->scene.config.fixed_dt_s;
    out_frame->contact_count = runtime->last_contact_count;
    out_frame->event_frame = event_frame;
    out_frame->toi_contact_delta = toi_delta;
    out_frame->proxy_box_contact_delta = proxy_box_delta;
    out_frame->exact_polygon_contact_delta = exact_polygon_delta;
    out_frame->compound_exact_polygon_contact_delta = compound_exact_delta;
    out_frame->compound_part_contact_delta = compound_part_delta;
    out_frame->compound_pending_delta = compound_pending_delta;
    out_frame->risk_kind = runtime->current_risk_frame.worst_kind;
    out_frame->risk_body_a_id = runtime->current_risk_frame.worst_body_a_id;
    out_frame->risk_body_b_id = runtime->current_risk_frame.worst_body_b_id;
    out_frame->risk_score = runtime->current_risk_frame.worst_score;
    out_frame->current_overlap_m = runtime->current_risk_frame.worst_current_overlap_m;
    out_frame->projected_overlap_m = runtime->current_risk_frame.worst_projected_overlap_m;
    out_frame->max_overlap_m = runtime->max_overlap_m;
    out_frame->total_normal_impulse_kg_mps = runtime->total_normal_impulse_kg_mps;
    out_frame->total_correction_depth_m = runtime->total_correction_depth_m;
    out_frame->temporal_response_normal_impulse_delta_kg_mps = response_normal_impulse_delta_kg_mps;
    out_frame->temporal_response_correction_depth_delta_m = response_correction_depth_delta_m;
    if (debug_snapshot != NULL) {
        out_frame->contact_debug = *debug_snapshot;
        if (debug_snapshot->velocity_solve_applied) {
            audit_capture_velocity_summary(&debug_snapshot->velocity_solve, out_frame);
        }
    }
    out_frame->temporal_contact_generated =
        out_frame->contact_count > 0 ||
        out_frame->contact_debug.contact_count > 0 ||
        toi_delta > 0 ||
        proxy_box_delta > 0 ||
        exact_polygon_delta > 0 ||
        compound_exact_delta > 0 ||
        compound_part_delta > 0 ||
        compound_pending_delta > 0;
    out_frame->temporal_response_applied =
        response_normal_impulse_delta_kg_mps > 0.000001 ||
        response_correction_depth_delta_m > 0.000001;
    out_frame->temporal_same_frame_response =
        out_frame->temporal_contact_generated && out_frame->temporal_response_applied;
    out_frame->temporal_late_response_candidate =
        out_frame->temporal_contact_generated && !out_frame->temporal_response_applied;
    out_frame->temporal_response_without_contact_candidate =
        out_frame->temporal_response_applied && !out_frame->temporal_contact_generated;
    for (int i = 0; i < runtime->scene.body_count; ++i) {
        out_frame->bodies[i] = runtime->bodies[i];
    }
}

static void audit_append_summary_line(char** cursor, size_t* remaining, const char* line) {
    if (cursor == NULL || *cursor == NULL || remaining == NULL || *remaining == 0 || line == NULL) {
        return;
    }
    const int written = snprintf(*cursor, *remaining, "%s", line);
    if (written < 0 || (size_t)written >= *remaining) {
        *remaining = 0;
        return;
    }
    *cursor += written;
    *remaining -= (size_t)written;
}

static void audit_capture_velocity_summary(
    const BallRigidContactVelocitySolveSummary2D* summary,
    BallRigidRandomSceneContactAuditFrame2D* out_frame) {
    if (summary == NULL || out_frame == NULL) {
        return;
    }
    out_frame->solver_velocity_solve_applied = 1;
    out_frame->solver_velocity_point_count = summary->point_count;
    out_frame->solver_velocity_prepared_constraints = summary->prepared_constraints;
    out_frame->solver_velocity_normal_impulse_points = summary->normal_impulse_points;
    out_frame->solver_velocity_tangent_impulse_points = summary->tangent_impulse_points;
    out_frame->solver_velocity_friction_clamp_count = summary->friction_clamp_count;
    out_frame->solver_velocity_restitution_bias_points = summary->restitution_bias_points;
    out_frame->solver_velocity_restitution_suppressed_points = summary->restitution_suppressed_points;
    out_frame->solver_velocity_angular_changed_bodies = summary->angular_velocity_changed_bodies;
    out_frame->solver_velocity_total_abs_tangent_impulse_kg_mps =
        summary->total_abs_tangent_impulse_kg_mps;
    out_frame->solver_velocity_total_friction_capacity_kg_mps =
        summary->friction_coefficient * summary->total_normal_impulse_kg_mps;
    out_frame->solver_velocity_friction_capacity_utilization =
        out_frame->solver_velocity_total_friction_capacity_kg_mps > 0.0
            ? out_frame->solver_velocity_total_abs_tangent_impulse_kg_mps /
                out_frame->solver_velocity_total_friction_capacity_kg_mps
            : 0.0;
    out_frame->solver_velocity_worst_normal_speed_after_mps = 0.0;
    out_frame->solver_velocity_max_abs_tangent_speed_before_mps = 0.0;
    out_frame->solver_velocity_max_abs_tangent_speed_without_friction_mps = 0.0;
    out_frame->solver_velocity_max_abs_tangent_speed_after_mps = 0.0;
    for (int i = 0; i < summary->point_count && i < BALL_RIGID_CONTACT_SOLVER_MAX_POINTS_2D; ++i) {
        const BallRigidContactVelocityPointSummary2D* point = &summary->points[i];
        const double tangent_before = point->tangent_speed_before_mps < 0.0
            ? -point->tangent_speed_before_mps
            : point->tangent_speed_before_mps;
        const double tangent_after = point->tangent_speed_after_mps < 0.0
            ? -point->tangent_speed_after_mps
            : point->tangent_speed_after_mps;
        if (point->normal_speed_after_mps < out_frame->solver_velocity_worst_normal_speed_after_mps) {
            out_frame->solver_velocity_worst_normal_speed_after_mps = point->normal_speed_after_mps;
        }
        if (tangent_before > out_frame->solver_velocity_max_abs_tangent_speed_before_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_before_mps = tangent_before;
        }
        if (tangent_before > out_frame->solver_velocity_max_abs_tangent_speed_without_friction_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_without_friction_mps = tangent_before;
        }
        if (tangent_after > out_frame->solver_velocity_max_abs_tangent_speed_after_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_after_mps = tangent_after;
        }
    }
}

static bool audit_record_position_solve_comparison_for_contacts(
    BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallContactManifold2D* contacts,
    int contact_count,
    int body_count) {
    if (frame == NULL ||
        contacts == NULL ||
        contact_count <= 0 ||
        body_count <= 0 ||
        body_count > BALL_RIGID_RANDOM_SCENE_MAX_BODIES) {
        return false;
    }

    BallRigidBody2D baseline_bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES] = {0};
    BallRigidBody2D tuned_bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES] = {0};
    BallRigidContactSolverConfig2D baseline_config = ball_rigid_contact_solver_config_default();
    BallRigidContactSolverConfig2D tuned_config = ball_rigid_contact_solver_config_default();
    BallRigidContactPositionCorrectionSummary2D baseline_summary;
    BallRigidContactPositionCorrectionSummary2D tuned_summary;

    for (int i = 0; i < body_count; ++i) {
        baseline_bodies[i] = frame->bodies[i];
        tuned_bodies[i] = frame->bodies[i];
    }

    baseline_config.position_slop_m = 0.001;
    tuned_config.position_slop_m = 0.0005;

    if (!ball_rigid_contact_solver_solve_position(
            baseline_bodies,
            body_count,
            contacts,
            contact_count,
            baseline_config,
            &baseline_summary) ||
        !ball_rigid_contact_solver_solve_position(
            tuned_bodies,
            body_count,
            contacts,
            contact_count,
            tuned_config,
            &tuned_summary)) {
        return false;
    }

    frame->solver_baseline_position_slop_m = baseline_config.position_slop_m;
    frame->solver_tuned_position_slop_m = tuned_config.position_slop_m;
    frame->solver_baseline_max_depth_after_m = baseline_summary.max_depth_after_m;
    frame->solver_tuned_max_depth_after_m = tuned_summary.max_depth_after_m;
    frame->solver_depth_improvement_m =
        baseline_summary.max_depth_after_m - tuned_summary.max_depth_after_m;
    return true;
}

static BallCollisionShape2D audit_polygon_box(double half_width_m, double half_height_m) {
    const BallCollisionVec2 vertices[4] = {
        {-half_width_m, -half_height_m},
        {half_width_m, -half_height_m},
        {half_width_m, half_height_m},
        {-half_width_m, half_height_m},
    };
    return ball_collision_shape_convex_polygon(vertices, 4);
}

static bool audit_make_dynamic_body(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    return shape != NULL &&
        ball_rigid_body_init_dynamic_shape(
            out_body,
            id,
            shape,
            position_m,
            velocity_mps,
            1.0,
            ball_rigid_body_material(0.2, 0.5));
}

static bool audit_make_static_body(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m) {
    return shape != NULL &&
        ball_rigid_body_init_static(
            out_body,
            id,
            *shape,
            position_m,
            0.0,
            ball_rigid_body_material(0.2, 0.5));
}

static void audit_debug_snapshot_append_body_contact(
    BallRigidContactWorldDebugSnapshot2D* snapshot,
    const BallContactManifold2D* manifold,
    const char* source_detail) {
    if (snapshot == NULL ||
        manifold == NULL ||
        source_detail == NULL ||
        manifold->contact_point_count <= 0 ||
        snapshot->contact_count >= BALL_RIGID_CONTACT_WORLD_DEBUG_MAX_CONTACTS_2D) {
        return;
    }

    BallRigidContactWorldDebugContact2D* contact = &snapshot->contacts[snapshot->contact_count++];
    memset(contact, 0, sizeof(*contact));
    contact->source_kind = "body";
    contact->source_detail = source_detail;
    contact->body_a_id = manifold->body_a_id;
    contact->body_b_id = manifold->body_b_id;
    contact->contact_point_count = manifold->contact_point_count;
    contact->penetration_depth_m = manifold->penetration_depth_m;
    contact->normal_from_a_to_b = manifold->normal_from_a_to_b;
    for (int i = 0; i < manifold->contact_point_count && i < BALL_CONTACT_MAX_POINTS_2D; ++i) {
        contact->contact_points_m[i] = manifold->contact_points_m[i];
    }
    snapshot->body_contact_count = snapshot->contact_count;
    if (strcmp(source_detail, "exact_polygon") == 0) {
        ++snapshot->exact_polygon_contact_count;
    } else if (strcmp(source_detail, "exact_compound") == 0) {
        ++snapshot->exact_compound_contact_count;
    } else if (strcmp(source_detail, "proxy_aabb") == 0) {
        ++snapshot->proxy_aabb_contact_count;
    }
}

static bool audit_collect_runtime_stack_fixture_frame(
    int frame_index,
    int step_index,
    BallRuntimeStackFixtureMode2D fixture_mode,
    BallRigidRandomSceneContactAuditFrame2D* out_frame) {
    if (out_frame == NULL || step_index < 0) {
        return false;
    }

    const int drift_stress = fixture_mode == BALL_RUNTIME_STACK_FIXTURE_DRIFT_STRESS;
    const int tilt_breakaway = fixture_mode == BALL_RUNTIME_STACK_FIXTURE_TILT_BREAKAWAY;
    const int topple_followthrough = fixture_mode == BALL_RUNTIME_STACK_FIXTURE_TOPPLE_FOLLOWTHROUGH;
    const BallCollisionShape2D base_shape = audit_polygon_box(0.62, 0.25);
    const BallCollisionShape2D middle_shape = audit_polygon_box(0.54, 0.25);
    const BallCollisionShape2D top_shape = audit_polygon_box(0.48, 0.24);
    const double x_drift_m = topple_followthrough
        ? 0.008 * (double)step_index
        : (tilt_breakaway
        ? 0.006 * (double)step_index
        : (drift_stress ? 0.004 * (double)step_index : 0.002 * (double)step_index));
    const double top_offset_m = topple_followthrough
        ? 0.540 + 0.025 * (double)step_index
        : (tilt_breakaway
        ? 0.360 + 0.030 * (double)step_index
        : (drift_stress ? 0.060 + 0.004 * (double)step_index : 0.5 * x_drift_m));
    const double middle_angle_rad = topple_followthrough
        ? 0.040 + 0.003 * (double)step_index
        : (tilt_breakaway ? 0.030 : (drift_stress ? 0.020 : 0.0));
    const double top_angle_rad = topple_followthrough
        ? -0.172 - 0.010 * (double)step_index
        : (tilt_breakaway
        ? -0.100 - 0.012 * (double)step_index
        : (drift_stress ? -0.030 : 0.0));
    const BallCollisionVec2 base_position_m = {5.80, 2.60};
    const BallCollisionVec2 middle_position_m = {5.80 + x_drift_m, 3.08};
    const BallCollisionVec2 top_position_m = {
        middle_position_m.x + top_offset_m,
        topple_followthrough ? 3.558 : (tilt_breakaway ? 3.565 : 3.55)};
    const BallCollisionVec2 middle_velocity_mps = {
        topple_followthrough ? 0.020 : (tilt_breakaway ? 0.015 : (drift_stress ? 0.010 : 0.0)),
        topple_followthrough ? -0.070 : -0.080};
    const BallCollisionVec2 top_velocity_mps = {
        topple_followthrough
            ? 0.080 + 0.004 * (double)step_index
            : (tilt_breakaway ? 0.055 : (drift_stress ? 0.030 : 0.0)),
        (tilt_breakaway || topple_followthrough) ? -0.160 : -0.140};
    const int base_id = 9301;
    const int middle_id = 9302;
    const int top_id = 9303;
    BallContactManifold2D contacts[2];
    memset(contacts, 0, sizeof(contacts));

    if (!ball_contact_convex_polygon_polygon(
            middle_id,
            base_id,
            middle_shape.data.polygon.vertices,
            middle_shape.data.polygon.vertex_count,
            middle_position_m,
            middle_angle_rad,
            base_shape.data.polygon.vertices,
            base_shape.data.polygon.vertex_count,
            base_position_m,
            0.0,
            &contacts[0]) ||
        !ball_contact_convex_polygon_polygon(
            top_id,
            middle_id,
            top_shape.data.polygon.vertices,
            top_shape.data.polygon.vertex_count,
            top_position_m,
            top_angle_rad,
            middle_shape.data.polygon.vertices,
            middle_shape.data.polygon.vertex_count,
            middle_position_m,
            middle_angle_rad,
            &contacts[1])) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->expected_source_bucket = "exact_polygon";
    out_frame->expected_max_depth_m = topple_followthrough ? 0.06 : 0.05;
    out_frame->expected_normal_from_a_to_b = (BallCollisionVec2){0.0, -1.0};
    out_frame->expected_min_normal_dot = topple_followthrough ? 0.90 : (tilt_breakaway ? 0.94 : 0.98);
    out_frame->expected_min_contact_points = (drift_stress || tilt_breakaway || topple_followthrough) ? 1 : 2;
    out_frame->expected_max_contact_points = 2;
    out_frame->frame_index = frame_index;
    out_frame->relative_index = frame_index;
    out_frame->time_s = (double)frame_index * 0.25;
    out_frame->contact_count = 2;
    out_frame->event_frame = frame_index == 0 ? 1 : 0;
    out_frame->risk_kind = BALL_RIGID_RANDOM_SCENE_RISK_KIND_PAIR;
    out_frame->risk_body_a_id = top_id;
    out_frame->risk_body_b_id = middle_id;
    out_frame->risk_score = 1.0;
    out_frame->current_overlap_m =
        contacts[0].penetration_depth_m > contacts[1].penetration_depth_m
            ? contacts[0].penetration_depth_m
            : contacts[1].penetration_depth_m;
    out_frame->projected_overlap_m = out_frame->current_overlap_m;
    out_frame->max_overlap_m = out_frame->current_overlap_m;
    out_frame->total_correction_depth_m =
        contacts[0].penetration_depth_m + contacts[1].penetration_depth_m;
    out_frame->temporal_response_correction_depth_delta_m = out_frame->total_correction_depth_m;
    out_frame->temporal_contact_generated = 1;

    audit_debug_snapshot_append_body_contact(&out_frame->contact_debug, &contacts[0], "exact_polygon");
    audit_debug_snapshot_append_body_contact(&out_frame->contact_debug, &contacts[1], "exact_polygon");

    if (!audit_make_static_body(&out_frame->bodies[0], base_id, &base_shape, base_position_m) ||
        !audit_make_dynamic_body(
            &out_frame->bodies[1],
            middle_id,
            &middle_shape,
            middle_position_m,
            middle_velocity_mps) ||
        !audit_make_dynamic_body(
            &out_frame->bodies[2],
            top_id,
            &top_shape,
            top_position_m,
            top_velocity_mps)) {
        return false;
    }
    out_frame->bodies[1].angle_rad = middle_angle_rad;
    out_frame->bodies[2].angle_rad = top_angle_rad;
    if (topple_followthrough) {
        out_frame->bodies[1].angular_velocity_radps = 0.020 + 0.004 * (double)step_index;
        out_frame->bodies[2].angular_velocity_radps = -0.120 - 0.025 * (double)step_index;
    }
    if (!audit_record_position_solve_comparison_for_contacts(out_frame, contacts, 2, 3)) {
        return false;
    }

    BallRigidBody2D solver_bodies[3] = {
        out_frame->bodies[0],
        out_frame->bodies[1],
        out_frame->bodies[2],
    };
    BallRigidContactVelocitySolveSummary2D velocity_summary;
    if (!ball_rigid_contact_solver_solve_velocity(
            solver_bodies,
            3,
            contacts,
            2,
            ball_rigid_contact_solver_config_default(),
            0.2,
            0.5,
            &velocity_summary)) {
        return false;
    }

    out_frame->bodies[0] = solver_bodies[0];
    out_frame->bodies[1] = solver_bodies[1];
    out_frame->bodies[2] = solver_bodies[2];
    out_frame->total_normal_impulse_kg_mps = velocity_summary.total_normal_impulse_kg_mps;
    out_frame->temporal_response_normal_impulse_delta_kg_mps =
        velocity_summary.total_normal_impulse_kg_mps;
    audit_capture_velocity_summary(&velocity_summary, out_frame);
    out_frame->contact_debug.velocity_solve_applied = 1;
    out_frame->contact_debug.velocity_solve = velocity_summary;
    out_frame->temporal_response_applied =
        out_frame->total_normal_impulse_kg_mps > 0.0 ||
        out_frame->total_correction_depth_m > 0.0;
    out_frame->temporal_same_frame_response =
        out_frame->temporal_contact_generated && out_frame->temporal_response_applied;
    out_frame->temporal_late_response_candidate =
        out_frame->temporal_contact_generated && !out_frame->temporal_response_applied;
    out_frame->temporal_response_without_contact_candidate =
        out_frame->temporal_response_applied && !out_frame->temporal_contact_generated;
    return true;
}

static bool audit_init_runtime_stack_fixture(BallRigidRandomSceneContactAudit2D* out_audit) {
    if (out_audit == NULL) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->profile_name = "runtime_stack_fixture_v1";
    out_audit->seed = 0;
    out_audit->event_found = 1;
    out_audit->event_frame_index = 0;
    out_audit->event_kind = "runtime_stack_scene_fixture";
    out_audit->event_source_bucket = "exact_polygon";
    out_audit->body_count = 3;
    out_audit->frame_count = 8;
    out_audit->scan_frame_count = 8;
    out_audit->first_relative_frame = 0;
    out_audit->last_relative_frame = 7;
    out_audit->scene.config = ball_rigid_random_scene_config_default();
    out_audit->scene.config.profile_name = "runtime_stack_fixture_v1";
    out_audit->scene.config.seed = 0;
    out_audit->scene.config.room_width_m = 7.0;
    out_audit->scene.config.room_height_m = 6.0;
    out_audit->scene.body_count = 3;

    for (int i = 0; i < out_audit->frame_count; ++i) {
        if (!audit_collect_runtime_stack_fixture_frame(
                i,
                i,
                BALL_RUNTIME_STACK_FIXTURE_STRAIGHT,
                &out_audit->frames[i])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[i].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[i].contact_count;
        }
        if (out_audit->frames[i].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[i].max_overlap_m;
        }
        out_audit->exact_polygon_contact_count +=
            out_audit->frames[i].contact_debug.exact_polygon_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[i].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[i].total_correction_depth_m;
    }

    return true;
}

static bool audit_init_runtime_stack_drift_stress_fixture(BallRigidRandomSceneContactAudit2D* out_audit) {
    if (out_audit == NULL) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->profile_name = "runtime_stack_drift_stress_fixture_v1";
    out_audit->seed = 0;
    out_audit->event_found = 1;
    out_audit->event_frame_index = 0;
    out_audit->event_kind = "runtime_stack_drift_stress_fixture";
    out_audit->event_source_bucket = "exact_polygon";
    out_audit->body_count = 3;
    out_audit->frame_count = 8;
    out_audit->scan_frame_count = 8;
    out_audit->first_relative_frame = 0;
    out_audit->last_relative_frame = 7;
    out_audit->scene.config = ball_rigid_random_scene_config_default();
    out_audit->scene.config.profile_name = "runtime_stack_drift_stress_fixture_v1";
    out_audit->scene.config.seed = 0;
    out_audit->scene.config.room_width_m = 7.0;
    out_audit->scene.config.room_height_m = 6.0;
    out_audit->scene.body_count = 3;

    for (int i = 0; i < out_audit->frame_count; ++i) {
        if (!audit_collect_runtime_stack_fixture_frame(
                i,
                i,
                BALL_RUNTIME_STACK_FIXTURE_DRIFT_STRESS,
                &out_audit->frames[i])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[i].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[i].contact_count;
        }
        if (out_audit->frames[i].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[i].max_overlap_m;
        }
        out_audit->exact_polygon_contact_count +=
            out_audit->frames[i].contact_debug.exact_polygon_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[i].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[i].total_correction_depth_m;
    }

    return true;
}

static bool audit_init_runtime_stack_tilt_breakaway_fixture(BallRigidRandomSceneContactAudit2D* out_audit) {
    if (out_audit == NULL) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->profile_name = "runtime_stack_tilt_breakaway_fixture_v1";
    out_audit->seed = 0;
    out_audit->event_found = 1;
    out_audit->event_frame_index = 0;
    out_audit->event_kind = "runtime_stack_tilt_breakaway_fixture";
    out_audit->event_source_bucket = "exact_polygon";
    out_audit->body_count = 3;
    out_audit->frame_count = 8;
    out_audit->scan_frame_count = 8;
    out_audit->first_relative_frame = 0;
    out_audit->last_relative_frame = 7;
    out_audit->scene.config = ball_rigid_random_scene_config_default();
    out_audit->scene.config.profile_name = "runtime_stack_tilt_breakaway_fixture_v1";
    out_audit->scene.config.seed = 0;
    out_audit->scene.config.room_width_m = 7.0;
    out_audit->scene.config.room_height_m = 6.0;
    out_audit->scene.body_count = 3;

    for (int i = 0; i < out_audit->frame_count; ++i) {
        if (!audit_collect_runtime_stack_fixture_frame(
                i,
                i,
                BALL_RUNTIME_STACK_FIXTURE_TILT_BREAKAWAY,
                &out_audit->frames[i])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[i].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[i].contact_count;
        }
        if (out_audit->frames[i].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[i].max_overlap_m;
        }
        out_audit->exact_polygon_contact_count +=
            out_audit->frames[i].contact_debug.exact_polygon_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[i].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[i].total_correction_depth_m;
    }

    return true;
}

static bool audit_init_runtime_stack_topple_followthrough_fixture(BallRigidRandomSceneContactAudit2D* out_audit) {
    if (out_audit == NULL) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->profile_name = "runtime_stack_topple_followthrough_fixture_v1";
    out_audit->seed = 0;
    out_audit->event_found = 1;
    out_audit->event_frame_index = 0;
    out_audit->event_kind = "runtime_stack_topple_followthrough_fixture";
    out_audit->event_source_bucket = "exact_polygon";
    out_audit->body_count = 3;
    out_audit->frame_count = 8;
    out_audit->scan_frame_count = 8;
    out_audit->first_relative_frame = 0;
    out_audit->last_relative_frame = 7;
    out_audit->scene.config = ball_rigid_random_scene_config_default();
    out_audit->scene.config.profile_name = "runtime_stack_topple_followthrough_fixture_v1";
    out_audit->scene.config.seed = 0;
    out_audit->scene.config.room_width_m = 7.0;
    out_audit->scene.config.room_height_m = 6.0;
    out_audit->scene.body_count = 3;

    for (int i = 0; i < out_audit->frame_count; ++i) {
        if (!audit_collect_runtime_stack_fixture_frame(
                i,
                i,
                BALL_RUNTIME_STACK_FIXTURE_TOPPLE_FOLLOWTHROUGH,
                &out_audit->frames[i])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[i].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[i].contact_count;
        }
        if (out_audit->frames[i].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[i].max_overlap_m;
        }
        out_audit->exact_polygon_contact_count +=
            out_audit->frames[i].contact_debug.exact_polygon_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[i].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[i].total_correction_depth_m;
    }

    return true;
}

bool ball_rigid_random_scene_contact_audit_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneContactAudit2D* out_audit) {
    if (config == NULL || out_audit == NULL) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    if (config->profile_name != NULL && strcmp(config->profile_name, "runtime_stack_fixture_v1") == 0) {
        return audit_init_runtime_stack_fixture(out_audit);
    }
    if (config->profile_name != NULL && strcmp(config->profile_name, "runtime_stack_drift_stress_fixture_v1") == 0) {
        return audit_init_runtime_stack_drift_stress_fixture(out_audit);
    }
    if (config->profile_name != NULL && strcmp(config->profile_name, "runtime_stack_tilt_breakaway_fixture_v1") == 0) {
        return audit_init_runtime_stack_tilt_breakaway_fixture(out_audit);
    }
    if (config->profile_name != NULL && strcmp(config->profile_name, "runtime_stack_topple_followthrough_fixture_v1") == 0) {
        return audit_init_runtime_stack_topple_followthrough_fixture(out_audit);
    }

    BallRigidRandomSceneRuntime2D runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &runtime)) {
        return false;
    }

    BallRigidRandomSceneContactAuditScanFrame2D scan[BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_SCAN_FRAMES];
    memset(scan, 0, sizeof(scan));
    int scan_count = 0;
    int event_scan_index = -1;
    const char* event_kind = "none";
    const char* event_source_bucket = "none";

    for (int frame = 0; frame < BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_SCAN_FRAMES; ++frame) {
        const int prev_toi = runtime.contact_world_ccd_pair_toi_contact_count;
        const int prev_proxy = runtime.contact_world_ccd_pair_proxy_box_contact_count;
        const int prev_exact = runtime.contact_world_ccd_pair_exact_polygon_contact_count;
        const int prev_compound_exact = runtime.contact_world_ccd_pair_compound_exact_polygon_contact_count;
        const int prev_compound_part = runtime.contact_world_ccd_pair_compound_part_contact_count;
        const int prev_compound_pending = runtime.contact_world_ccd_pair_compound_pending_count;
        const double prev_normal_impulse = runtime.total_normal_impulse_kg_mps;
        const double prev_correction_depth = runtime.total_correction_depth_m;
        const int step_frame_index = runtime.frame_index;
        BallRigidContactWorldDebugSnapshot2D debug_snapshot;

        if (!ball_rigid_contact_world_runtime_step_random_scene_debug(&runtime, &debug_snapshot)) {
            return false;
        }

        const int toi_delta = runtime.contact_world_ccd_pair_toi_contact_count - prev_toi;
        const int proxy_delta = runtime.contact_world_ccd_pair_proxy_box_contact_count - prev_proxy;
        const int exact_delta = runtime.contact_world_ccd_pair_exact_polygon_contact_count - prev_exact;
        const int compound_exact_delta =
            runtime.contact_world_ccd_pair_compound_exact_polygon_contact_count - prev_compound_exact;
        const int compound_part_delta =
            runtime.contact_world_ccd_pair_compound_part_contact_count - prev_compound_part;
        const int compound_pending_delta =
            runtime.contact_world_ccd_pair_compound_pending_count - prev_compound_pending;
        const double normal_impulse_delta = runtime.total_normal_impulse_kg_mps - prev_normal_impulse;
        const double correction_depth_delta = runtime.total_correction_depth_m - prev_correction_depth;
        const int event_candidate = runtime.last_contact_count > 0 || toi_delta > 0;

        audit_capture_frame(
            &runtime,
            &debug_snapshot,
            step_frame_index,
            0,
            toi_delta,
            proxy_delta,
            exact_delta,
            compound_exact_delta,
            compound_part_delta,
            compound_pending_delta,
            normal_impulse_delta,
            correction_depth_delta,
            &scan[scan_count].frame);
        scan[scan_count].event_candidate = event_candidate;
        scan[scan_count].event_kind = toi_delta > 0 ? "ccd_toi_contact" :
            (runtime.last_contact_count > 0 ? "contact_world_contact" : "none");
        scan[scan_count].event_source_bucket = audit_source_bucket_from_debug(
            &debug_snapshot,
            audit_source_bucket(
            proxy_delta,
            exact_delta,
            compound_exact_delta,
            compound_part_delta,
            compound_pending_delta,
            toi_delta,
            runtime.last_contact_count));

        if (event_candidate && event_scan_index < 0) {
            event_scan_index = scan_count;
            event_kind = scan[scan_count].event_kind;
            event_source_bucket = scan[scan_count].event_source_bucket;
        }
        ++scan_count;

        if (event_scan_index >= 0 &&
            scan_count > event_scan_index + BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_POST_FRAMES) {
            break;
        }
    }

    out_audit->scene = runtime.scene;
    out_audit->profile_name = runtime.scene.config.profile_name;
    out_audit->seed = runtime.scene.config.seed;
    out_audit->scan_frame_count = scan_count;
    out_audit->event_found = event_scan_index >= 0 ? 1 : 0;
    out_audit->event_frame_index = event_scan_index >= 0 ? scan[event_scan_index].frame.frame_index : -1;
    out_audit->event_kind = event_kind;
    out_audit->event_source_bucket = event_source_bucket;
    out_audit->body_count = runtime.scene.body_count;

    if (event_scan_index < 0) {
        return true;
    }

    int first = event_scan_index - BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_PRE_FRAMES;
    if (first < 0) {
        first = 0;
    }
    int last = event_scan_index + BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_POST_FRAMES;
    if (last >= scan_count) {
        last = scan_count - 1;
    }

    out_audit->first_relative_frame = scan[first].frame.frame_index - out_audit->event_frame_index;
    out_audit->last_relative_frame = scan[last].frame.frame_index - out_audit->event_frame_index;
    for (int i = first; i <= last && out_audit->frame_count < BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_MAX_FRAMES; ++i) {
        BallRigidRandomSceneContactAuditFrame2D* dst = &out_audit->frames[out_audit->frame_count];
        *dst = scan[i].frame;
        dst->relative_index = dst->frame_index - out_audit->event_frame_index;
        dst->event_frame = i == event_scan_index ? 1 : 0;
        if (dst->contact_count > 0) {
            ++out_audit->contact_frames_in_window;
        }
        if (dst->contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = dst->contact_count;
        }
        if (dst->max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = dst->max_overlap_m;
        }
        out_audit->toi_contact_count += dst->toi_contact_delta;
        if (dst->contact_debug.contact_count > 0) {
            out_audit->proxy_box_contact_count += dst->contact_debug.proxy_aabb_contact_count;
            out_audit->exact_polygon_contact_count += dst->contact_debug.exact_polygon_contact_count;
            out_audit->compound_exact_polygon_contact_count += dst->contact_debug.exact_compound_contact_count;
            out_audit->compound_pending_count += dst->contact_debug.compound_pending_contact_count;
        } else {
            out_audit->proxy_box_contact_count += dst->proxy_box_contact_delta;
            out_audit->exact_polygon_contact_count += dst->exact_polygon_contact_delta;
            out_audit->compound_exact_polygon_contact_count += dst->compound_exact_polygon_contact_delta;
            out_audit->compound_pending_count += dst->compound_pending_delta;
        }
        out_audit->compound_part_contact_count += dst->compound_part_contact_delta;
        out_audit->total_normal_impulse_kg_mps = dst->total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m = dst->total_correction_depth_m;
        ++out_audit->frame_count;
    }

    return true;
}

bool ball_rigid_random_scene_contact_audit_write_summary(
    const BallRigidRandomSceneContactAudit2D* audit,
    char* buffer,
    size_t buffer_size) {
    if (audit == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    buffer[0] = '\0';
    char* cursor = buffer;
    size_t remaining = buffer_size;
    char line[512];

    snprintf(
        line,
        sizeof(line),
        "random_scene_contact_audit profile=%s seed=0x%016llx event_found=%d event_frame=%d event_kind=%s source=%s frames=%d relative_window=%d..%d body_count=%d\n",
        audit->profile_name != NULL ? audit->profile_name : "(null)",
        (unsigned long long)audit->seed,
        audit->event_found,
        audit->event_frame_index,
        audit->event_kind != NULL ? audit->event_kind : "(null)",
        audit->event_source_bucket != NULL ? audit->event_source_bucket : "(null)",
        audit->frame_count,
        audit->first_relative_frame,
        audit->last_relative_frame,
        audit->body_count);
    audit_append_summary_line(&cursor, &remaining, line);

    snprintf(
        line,
        sizeof(line),
        "random_scene_contact_audit_metrics contact_frames=%d max_contacts=%d max_overlap=%.6fm normal_impulse=%.6fkg_mps correction=%.6fm toi_contacts=%d proxy_box=%d exact_polygon=%d exact_compound=%d compound_part_contacts=%d compound_pending=%d\n",
        audit->contact_frames_in_window,
        audit->max_contacts_in_window,
        audit->max_overlap_m,
        audit->total_normal_impulse_kg_mps,
        audit->total_correction_depth_m,
        audit->toi_contact_count,
        audit->proxy_box_contact_count,
        audit->exact_polygon_contact_count,
        audit->compound_exact_polygon_contact_count,
        audit->compound_part_contact_count,
        audit->compound_pending_count);
    audit_append_summary_line(&cursor, &remaining, line);

    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        snprintf(
            line,
            sizeof(line),
            "random_scene_contact_audit_frame[%d]=frame=%d rel=%d event=%d contacts=%d debug_contacts=%d source=%s toi_delta=%d source_delta proxy=%d exact_polygon=%d exact_compound=%d compound_parts=%d temporal_same_frame=%d late_candidate=%d response_without_contact=%d risk_kind=%d risk_pair=%d/%d risk_score=%.6f current_overlap=%.6fm projected_overlap=%.6fm\n",
            i,
            frame->frame_index,
            frame->relative_index,
            frame->event_frame,
            frame->contact_count,
            frame->contact_debug.contact_count,
            audit_source_bucket_from_debug(&frame->contact_debug, "none"),
            frame->toi_contact_delta,
            frame->proxy_box_contact_delta,
            frame->exact_polygon_contact_delta,
            frame->compound_exact_polygon_contact_delta,
            frame->compound_part_contact_delta,
            frame->temporal_same_frame_response,
            frame->temporal_late_response_candidate,
            frame->temporal_response_without_contact_candidate,
            frame->risk_kind,
            frame->risk_body_a_id,
            frame->risk_body_b_id,
            frame->risk_score,
            frame->current_overlap_m,
            frame->projected_overlap_m);
        audit_append_summary_line(&cursor, &remaining, line);
    }

    return remaining > 0;
}
