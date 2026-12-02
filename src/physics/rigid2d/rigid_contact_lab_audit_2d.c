// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_contact_lab_audit_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_contact_solver_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct BallRigidContactLabFixture2D {
    const char* name;
    const char* source_detail;
    const char* persistence_group;
    BallCollisionShape2D shape_a;
    BallCollisionShape2D shape_b;
    BallCollisionVec2 position_a_m;
    BallCollisionVec2 position_b_m;
    BallCollisionVec2 velocity_a_mps;
    BallCollisionVec2 velocity_b_mps;
    double angle_a_rad;
    double angle_b_rad;
    double expected_max_depth_m;
    BallCollisionVec2 expected_normal_from_a_to_b;
    double expected_min_normal_dot;
    int expected_min_contact_points;
    int expected_max_contact_points;
    int body_a_id;
    int body_b_id;
    int use_exact_polygon;
} BallRigidContactLabFixture2D;

static BallCollisionShape2D lab_polygon_box(double half_width_m, double half_height_m) {
    const BallCollisionVec2 vertices[4] = {
        {-half_width_m, -half_height_m},
        {half_width_m, -half_height_m},
        {half_width_m, half_height_m},
        {-half_width_m, half_height_m},
    };
    return ball_collision_shape_convex_polygon(vertices, 4);
}

static BallCollisionShape2D lab_polygon_hex(double radius_m) {
    const BallCollisionVec2 vertices[6] = {
        {radius_m, 0.0},
        {radius_m * 0.5, radius_m * 0.8660254037844386},
        {-radius_m * 0.5, radius_m * 0.8660254037844386},
        {-radius_m, 0.0},
        {-radius_m * 0.5, -radius_m * 0.8660254037844386},
        {radius_m * 0.5, -radius_m * 0.8660254037844386},
    };
    return ball_collision_shape_convex_polygon(vertices, 6);
}

static void lab_append_summary_line(char** cursor, size_t* remaining, const char* line) {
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

static void lab_debug_snapshot_reset(BallRigidContactWorldDebugSnapshot2D* snapshot) {
    memset(snapshot, 0, sizeof(*snapshot));
}

static void lab_debug_snapshot_append(
    BallRigidContactWorldDebugSnapshot2D* snapshot,
    const BallContactManifold2D* manifold,
    const char* source_detail) {
    if (snapshot == NULL || manifold == NULL || source_detail == NULL || manifold->contact_point_count <= 0) {
        return;
    }
    if (snapshot->contact_count >= BALL_RIGID_CONTACT_WORLD_DEBUG_MAX_CONTACTS_2D) {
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

    if (strcmp(source_detail, "proxy_aabb") == 0) {
        ++snapshot->proxy_aabb_contact_count;
    } else if (strcmp(source_detail, "exact_polygon") == 0) {
        ++snapshot->exact_polygon_contact_count;
    } else if (strcmp(source_detail, "exact_compound") == 0) {
        ++snapshot->exact_compound_contact_count;
    } else if (strcmp(source_detail, "compound_pending") == 0) {
        ++snapshot->compound_pending_contact_count;
    }
}

static bool lab_make_body(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad) {
    if (!ball_rigid_body_init_dynamic_shape(
            out_body,
            id,
            shape,
            position_m,
            velocity_mps,
            1.0,
            ball_rigid_body_material(0.2, 0.5))) {
        return false;
    }
    out_body->angle_rad = angle_rad;
    return true;
}

static bool lab_make_static_body(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    double angle_rad) {
    if (shape == NULL) {
        return false;
    }
    return ball_rigid_body_init_static(
        out_body,
        id,
        *shape,
        position_m,
        angle_rad,
        ball_rigid_body_material(0.2, 0.5));
}

static int lab_fixture_has_velocity_solve(const BallRigidContactLabFixture2D* fixture) {
    if (fixture == NULL) {
        return 0;
    }
    return fixture->velocity_a_mps.x != 0.0 ||
        fixture->velocity_a_mps.y != 0.0 ||
        fixture->velocity_b_mps.x != 0.0 ||
        fixture->velocity_b_mps.y != 0.0;
}

static bool lab_record_velocity_solve_response(
    const BallRigidContactLabFixture2D* fixture,
    BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallContactManifold2D* manifold) {
    if (fixture == NULL || frame == NULL || manifold == NULL) {
        return false;
    }
    if (!lab_fixture_has_velocity_solve(fixture)) {
        return true;
    }

    BallRigidBody2D no_friction_bodies[2] = {frame->bodies[0], frame->bodies[1]};
    BallRigidBody2D friction_bodies[2] = {frame->bodies[0], frame->bodies[1]};
    BallRigidContactVelocitySolveSummary2D no_friction_summary;
    BallRigidContactVelocitySolveSummary2D velocity_summary;
    if (!ball_rigid_contact_solver_solve_velocity(
            no_friction_bodies,
            2,
            manifold,
            1,
            ball_rigid_contact_solver_config_default(),
            0.2,
            0.0,
            &no_friction_summary)) {
        return false;
    }
    if (!ball_rigid_contact_solver_solve_velocity(
            friction_bodies,
            2,
            manifold,
            1,
            ball_rigid_contact_solver_config_default(),
            0.2,
            0.5,
            &velocity_summary)) {
        return false;
    }
    frame->bodies[0] = friction_bodies[0];
    frame->bodies[1] = friction_bodies[1];

    frame->solver_velocity_solve_applied = 1;
    frame->solver_velocity_point_count = velocity_summary.point_count;
    frame->solver_velocity_prepared_constraints = velocity_summary.prepared_constraints;
    frame->solver_velocity_normal_impulse_points = velocity_summary.normal_impulse_points;
    frame->solver_velocity_tangent_impulse_points = velocity_summary.tangent_impulse_points;
    frame->solver_velocity_friction_clamp_count = velocity_summary.friction_clamp_count;
    frame->solver_velocity_restitution_bias_points = velocity_summary.restitution_bias_points;
    frame->solver_velocity_restitution_suppressed_points = velocity_summary.restitution_suppressed_points;
    frame->solver_velocity_angular_changed_bodies = velocity_summary.angular_velocity_changed_bodies;
    frame->total_normal_impulse_kg_mps = velocity_summary.total_normal_impulse_kg_mps;
    frame->solver_velocity_total_abs_tangent_impulse_kg_mps =
        velocity_summary.total_abs_tangent_impulse_kg_mps;
    frame->solver_velocity_total_friction_capacity_kg_mps =
        velocity_summary.friction_coefficient * velocity_summary.total_normal_impulse_kg_mps;
    frame->solver_velocity_friction_capacity_utilization =
        frame->solver_velocity_total_friction_capacity_kg_mps > 0.0
            ? frame->solver_velocity_total_abs_tangent_impulse_kg_mps /
                frame->solver_velocity_total_friction_capacity_kg_mps
            : 0.0;
    frame->solver_velocity_worst_normal_speed_after_mps = 0.0;
    frame->solver_velocity_max_abs_tangent_speed_before_mps = 0.0;
    frame->solver_velocity_max_abs_tangent_speed_without_friction_mps = 0.0;
    frame->solver_velocity_max_abs_tangent_speed_after_mps = 0.0;
    for (int i = 0; i < no_friction_summary.point_count; ++i) {
        const double abs_tangent_speed_without_friction_mps =
            fabs(no_friction_summary.points[i].tangent_speed_after_mps);
        if (abs_tangent_speed_without_friction_mps >
            frame->solver_velocity_max_abs_tangent_speed_without_friction_mps) {
            frame->solver_velocity_max_abs_tangent_speed_without_friction_mps =
                abs_tangent_speed_without_friction_mps;
        }
    }
    for (int i = 0; i < velocity_summary.point_count; ++i) {
        if (velocity_summary.points[i].normal_speed_after_mps < frame->solver_velocity_worst_normal_speed_after_mps) {
            frame->solver_velocity_worst_normal_speed_after_mps = velocity_summary.points[i].normal_speed_after_mps;
        }
        const double abs_tangent_speed_before_mps = fabs(velocity_summary.points[i].tangent_speed_before_mps);
        if (abs_tangent_speed_before_mps > frame->solver_velocity_max_abs_tangent_speed_before_mps) {
            frame->solver_velocity_max_abs_tangent_speed_before_mps = abs_tangent_speed_before_mps;
        }
        const double abs_tangent_speed_after_mps = fabs(velocity_summary.points[i].tangent_speed_after_mps);
        if (abs_tangent_speed_after_mps > frame->solver_velocity_max_abs_tangent_speed_after_mps) {
            frame->solver_velocity_max_abs_tangent_speed_after_mps = abs_tangent_speed_after_mps;
        }
    }
    frame->temporal_response_normal_impulse_delta_kg_mps =
        velocity_summary.total_normal_impulse_kg_mps;
    return true;
}

static bool lab_record_position_solve_comparison_for_contacts(
    BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallContactManifold2D* contacts,
    int contact_count,
    int body_count) {
    if (frame == NULL || contacts == NULL || contact_count <= 0 || body_count <= 0) {
        return false;
    }

    BallRigidBody2D baseline_bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES] = {0};
    BallRigidBody2D tuned_bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES] = {0};
    BallRigidContactSolverConfig2D baseline_config = ball_rigid_contact_solver_config_default();
    BallRigidContactSolverConfig2D tuned_config = ball_rigid_contact_solver_config_default();
    BallRigidContactPositionCorrectionSummary2D baseline_summary;
    BallRigidContactPositionCorrectionSummary2D tuned_summary;

    for (int i = 0; i < body_count && i < BALL_RIGID_RANDOM_SCENE_MAX_BODIES; ++i) {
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

static bool lab_record_position_solve_comparison(
    BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallContactManifold2D* manifold) {
    return lab_record_position_solve_comparison_for_contacts(frame, manifold, 1, 2);
}

static bool lab_collect_fixture_contact(
    const BallRigidContactLabFixture2D* fixture,
    int fixture_index,
    BallRigidRandomSceneContactAuditFrame2D* out_frame) {
    if (fixture == NULL || out_frame == NULL) {
        return false;
    }

    const int body_a_id = fixture->body_a_id > 0 ? fixture->body_a_id : 8000 + fixture_index * 2 + 1;
    const int body_b_id = fixture->body_b_id > 0 ? fixture->body_b_id : 8000 + fixture_index * 2 + 2;
    BallContactManifold2D manifold;
    memset(&manifold, 0, sizeof(manifold));

    int has_contact = 0;
    if (fixture->use_exact_polygon) {
        has_contact = ball_contact_convex_polygon_polygon(
            body_a_id,
            body_b_id,
            fixture->shape_a.data.polygon.vertices,
            fixture->shape_a.data.polygon.vertex_count,
            fixture->position_a_m,
            fixture->angle_a_rad,
            fixture->shape_b.data.polygon.vertices,
            fixture->shape_b.data.polygon.vertex_count,
            fixture->position_b_m,
            fixture->angle_b_rad,
            &manifold);
    } else {
        has_contact = ball_contact_box_box_axis_aligned(
            body_a_id,
            body_b_id,
            fixture->position_a_m,
            fixture->shape_a.data.box.half_width_m,
            fixture->shape_a.data.box.half_height_m,
            fixture->position_b_m,
            fixture->shape_b.data.box.half_width_m,
            fixture->shape_b.data.box.half_height_m,
            &manifold);
    }
    if (!has_contact) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->fixture_name = fixture->name;
    out_frame->expected_source_bucket = fixture->source_detail;
    out_frame->expected_max_depth_m = fixture->expected_max_depth_m;
    out_frame->expected_normal_from_a_to_b = fixture->expected_normal_from_a_to_b;
    out_frame->expected_min_normal_dot = fixture->expected_min_normal_dot;
    out_frame->expected_min_contact_points = fixture->expected_min_contact_points;
    out_frame->expected_max_contact_points = fixture->expected_max_contact_points;
    out_frame->frame_index = fixture_index;
    out_frame->relative_index = fixture_index;
    out_frame->time_s = (double)fixture_index * 0.25;
    out_frame->contact_count = 1;
    out_frame->event_frame = 1;
    out_frame->risk_kind = 1;
    out_frame->risk_body_a_id = body_a_id;
    out_frame->risk_body_b_id = body_b_id;
    out_frame->risk_score = 1.0;
    out_frame->current_overlap_m = manifold.penetration_depth_m;
    out_frame->projected_overlap_m = manifold.penetration_depth_m;
    out_frame->max_overlap_m = manifold.penetration_depth_m;
    out_frame->total_normal_impulse_kg_mps = manifold.contact_point_count > 0 ? 1.0 : 0.0;
    out_frame->total_correction_depth_m = manifold.penetration_depth_m;
    out_frame->temporal_response_normal_impulse_delta_kg_mps = out_frame->total_normal_impulse_kg_mps;
    out_frame->temporal_response_correction_depth_delta_m = out_frame->total_correction_depth_m;
    out_frame->temporal_contact_generated = 1;
    out_frame->temporal_response_applied =
        out_frame->total_normal_impulse_kg_mps > 0.0 || out_frame->total_correction_depth_m > 0.0;
    out_frame->temporal_same_frame_response =
        out_frame->temporal_contact_generated && out_frame->temporal_response_applied;
    out_frame->temporal_late_response_candidate =
        out_frame->temporal_contact_generated && !out_frame->temporal_response_applied;
    out_frame->temporal_response_without_contact_candidate =
        out_frame->temporal_response_applied && !out_frame->temporal_contact_generated;
    lab_debug_snapshot_reset(&out_frame->contact_debug);
    lab_debug_snapshot_append(&out_frame->contact_debug, &manifold, fixture->source_detail);

    if (!lab_make_body(
            &out_frame->bodies[0],
            body_a_id,
            &fixture->shape_a,
            fixture->position_a_m,
            fixture->velocity_a_mps,
            fixture->angle_a_rad) ||
        !lab_make_body(
            &out_frame->bodies[1],
            body_b_id,
            &fixture->shape_b,
            fixture->position_b_m,
            fixture->velocity_b_mps,
            fixture->angle_b_rad)) {
        return false;
    }
    if (!lab_record_velocity_solve_response(fixture, out_frame, &manifold)) {
        return false;
    }
    out_frame->temporal_response_applied =
        out_frame->total_normal_impulse_kg_mps > 0.0 || out_frame->total_correction_depth_m > 0.0;
    out_frame->temporal_same_frame_response =
        out_frame->temporal_contact_generated && out_frame->temporal_response_applied;
    out_frame->temporal_late_response_candidate =
        out_frame->temporal_contact_generated && !out_frame->temporal_response_applied;
    out_frame->temporal_response_without_contact_candidate =
        out_frame->temporal_response_applied && !out_frame->temporal_contact_generated;
    if (!lab_record_position_solve_comparison(out_frame, &manifold)) {
        return false;
    }
    return true;
}

static bool lab_collect_dynamic_stack_frame(
    int frame_index,
    int step_index,
    BallRigidRandomSceneContactAuditFrame2D* out_frame) {
    if (out_frame == NULL || step_index < 0) {
        return false;
    }

    const BallCollisionShape2D base_shape = lab_polygon_box(0.62, 0.25);
    const BallCollisionShape2D middle_shape = lab_polygon_box(0.54, 0.25);
    const BallCollisionShape2D top_shape = lab_polygon_box(0.48, 0.24);
    const double x_drift_m = 0.002 * (double)step_index;
    const BallCollisionVec2 base_position_m = {5.80, 2.60};
    const BallCollisionVec2 middle_position_m = {5.80 + x_drift_m, 3.08};
    const BallCollisionVec2 top_position_m = {5.80 + x_drift_m * 1.5, 3.55};
    const BallCollisionVec2 middle_velocity_mps = {0.0, -0.080};
    const BallCollisionVec2 top_velocity_mps = {0.0, -0.140};
    const int base_id = 8301;
    const int middle_id = 8302;
    const int top_id = 8303;
    BallContactManifold2D contacts[2];
    memset(contacts, 0, sizeof(contacts));

    if (!ball_contact_convex_polygon_polygon(
            middle_id,
            base_id,
            middle_shape.data.polygon.vertices,
            middle_shape.data.polygon.vertex_count,
            middle_position_m,
            0.0,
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
            0.0,
            middle_shape.data.polygon.vertices,
            middle_shape.data.polygon.vertex_count,
            middle_position_m,
            0.0,
            &contacts[1])) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    static const char* kDynamicStackFixtureNames[4] = {
        "dynamic_stack_three_body_exact_polygon_v1_t0",
        "dynamic_stack_three_body_exact_polygon_v1_t1",
        "dynamic_stack_three_body_exact_polygon_v1_t2",
        "dynamic_stack_three_body_exact_polygon_v1_t3",
    };
    out_frame->fixture_name = kDynamicStackFixtureNames[step_index < 4 ? step_index : 3];
    out_frame->expected_source_bucket = "exact_polygon";
    out_frame->expected_max_depth_m = 0.05;
    out_frame->expected_normal_from_a_to_b = (BallCollisionVec2){0.0, -1.0};
    out_frame->expected_min_normal_dot = 0.98;
    out_frame->expected_min_contact_points = 2;
    out_frame->expected_max_contact_points = 2;
    out_frame->frame_index = frame_index;
    out_frame->relative_index = frame_index;
    out_frame->time_s = (double)frame_index * 0.25;
    out_frame->contact_count = 2;
    out_frame->event_frame = 1;
    out_frame->risk_kind = 1;
    out_frame->risk_body_a_id = top_id;
    out_frame->risk_body_b_id = middle_id;
    out_frame->risk_score = 1.0;
    out_frame->current_overlap_m =
        contacts[0].penetration_depth_m > contacts[1].penetration_depth_m
            ? contacts[0].penetration_depth_m
            : contacts[1].penetration_depth_m;
    out_frame->projected_overlap_m = out_frame->current_overlap_m;
    out_frame->max_overlap_m = out_frame->current_overlap_m;
    out_frame->total_correction_depth_m = contacts[0].penetration_depth_m + contacts[1].penetration_depth_m;
    out_frame->temporal_response_correction_depth_delta_m = out_frame->total_correction_depth_m;
    out_frame->temporal_contact_generated = 1;

    lab_debug_snapshot_reset(&out_frame->contact_debug);
    lab_debug_snapshot_append(&out_frame->contact_debug, &contacts[0], "exact_polygon");
    lab_debug_snapshot_append(&out_frame->contact_debug, &contacts[1], "exact_polygon");

    if (!lab_make_static_body(&out_frame->bodies[0], base_id, &base_shape, base_position_m, 0.0) ||
        !lab_make_body(
            &out_frame->bodies[1],
            middle_id,
            &middle_shape,
            middle_position_m,
            middle_velocity_mps,
            0.0) ||
        !lab_make_body(
            &out_frame->bodies[2],
            top_id,
            &top_shape,
            top_position_m,
            top_velocity_mps,
            0.0)) {
        return false;
    }

    BallRigidBody2D no_friction_bodies[3] = {
        out_frame->bodies[0],
        out_frame->bodies[1],
        out_frame->bodies[2],
    };
    BallRigidBody2D friction_bodies[3] = {
        out_frame->bodies[0],
        out_frame->bodies[1],
        out_frame->bodies[2],
    };
    BallRigidContactVelocitySolveSummary2D no_friction_summary;
    BallRigidContactVelocitySolveSummary2D velocity_summary;
    if (!ball_rigid_contact_solver_solve_velocity(
            no_friction_bodies,
            3,
            contacts,
            2,
            ball_rigid_contact_solver_config_default(),
            0.2,
            0.0,
            &no_friction_summary) ||
        !ball_rigid_contact_solver_solve_velocity(
            friction_bodies,
            3,
            contacts,
            2,
            ball_rigid_contact_solver_config_default(),
            0.2,
            0.5,
            &velocity_summary)) {
        return false;
    }

    out_frame->bodies[0] = friction_bodies[0];
    out_frame->bodies[1] = friction_bodies[1];
    out_frame->bodies[2] = friction_bodies[2];
    out_frame->solver_velocity_solve_applied = 1;
    out_frame->solver_velocity_point_count = velocity_summary.point_count;
    out_frame->solver_velocity_prepared_constraints = velocity_summary.prepared_constraints;
    out_frame->solver_velocity_normal_impulse_points = velocity_summary.normal_impulse_points;
    out_frame->solver_velocity_tangent_impulse_points = velocity_summary.tangent_impulse_points;
    out_frame->solver_velocity_friction_clamp_count = velocity_summary.friction_clamp_count;
    out_frame->solver_velocity_restitution_bias_points = velocity_summary.restitution_bias_points;
    out_frame->solver_velocity_restitution_suppressed_points = velocity_summary.restitution_suppressed_points;
    out_frame->solver_velocity_angular_changed_bodies = velocity_summary.angular_velocity_changed_bodies;
    out_frame->total_normal_impulse_kg_mps = velocity_summary.total_normal_impulse_kg_mps;
    out_frame->solver_velocity_total_abs_tangent_impulse_kg_mps =
        velocity_summary.total_abs_tangent_impulse_kg_mps;
    out_frame->solver_velocity_total_friction_capacity_kg_mps =
        velocity_summary.friction_coefficient * velocity_summary.total_normal_impulse_kg_mps;
    out_frame->solver_velocity_friction_capacity_utilization =
        out_frame->solver_velocity_total_friction_capacity_kg_mps > 0.0
            ? out_frame->solver_velocity_total_abs_tangent_impulse_kg_mps /
                out_frame->solver_velocity_total_friction_capacity_kg_mps
            : 0.0;
    out_frame->solver_velocity_worst_normal_speed_after_mps = 0.0;
    for (int i = 0; i < no_friction_summary.point_count; ++i) {
        const double abs_tangent_speed_without_friction_mps =
            fabs(no_friction_summary.points[i].tangent_speed_after_mps);
        if (abs_tangent_speed_without_friction_mps >
            out_frame->solver_velocity_max_abs_tangent_speed_without_friction_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_without_friction_mps =
                abs_tangent_speed_without_friction_mps;
        }
    }
    for (int i = 0; i < velocity_summary.point_count; ++i) {
        if (velocity_summary.points[i].normal_speed_after_mps <
            out_frame->solver_velocity_worst_normal_speed_after_mps) {
            out_frame->solver_velocity_worst_normal_speed_after_mps =
                velocity_summary.points[i].normal_speed_after_mps;
        }
        const double abs_tangent_speed_before_mps = fabs(velocity_summary.points[i].tangent_speed_before_mps);
        if (abs_tangent_speed_before_mps > out_frame->solver_velocity_max_abs_tangent_speed_before_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_before_mps = abs_tangent_speed_before_mps;
        }
        const double abs_tangent_speed_after_mps = fabs(velocity_summary.points[i].tangent_speed_after_mps);
        if (abs_tangent_speed_after_mps > out_frame->solver_velocity_max_abs_tangent_speed_after_mps) {
            out_frame->solver_velocity_max_abs_tangent_speed_after_mps = abs_tangent_speed_after_mps;
        }
    }
    out_frame->temporal_response_normal_impulse_delta_kg_mps = velocity_summary.total_normal_impulse_kg_mps;
    out_frame->temporal_response_applied =
        out_frame->total_normal_impulse_kg_mps > 0.0 || out_frame->total_correction_depth_m > 0.0;
    out_frame->temporal_same_frame_response =
        out_frame->temporal_contact_generated && out_frame->temporal_response_applied;
    out_frame->temporal_late_response_candidate =
        out_frame->temporal_contact_generated && !out_frame->temporal_response_applied;
    out_frame->temporal_response_without_contact_candidate =
        out_frame->temporal_response_applied && !out_frame->temporal_contact_generated;

    return lab_record_position_solve_comparison_for_contacts(out_frame, contacts, 2, 3);
}

bool ball_rigid_contact_lab_audit_init(
    const char* lab_name,
    BallRigidRandomSceneContactAudit2D* out_audit) {
    if (out_audit == NULL) {
        return false;
    }
    const char* resolved_lab = lab_name != NULL && lab_name[0] != '\0'
        ? lab_name
        : "curated_contact_lab_v1";
    if (strcmp(resolved_lab, "curated_contact_lab_v1") != 0) {
        return false;
    }

    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->profile_name = "curated_contact_lab_v1";
    out_audit->seed = 0;
    out_audit->event_found = 1;
    out_audit->event_frame_index = 0;
    out_audit->event_kind = "curated_contact_lab";
    out_audit->event_source_bucket = "mixed_curated_sources";
    out_audit->body_count = 3;
    out_audit->first_relative_frame = 0;

    BallRigidContactLabFixture2D fixtures[15] = {
        {
            .name = "edge_into_edge_proxy_aabb_v1",
            .source_detail = "proxy_aabb",
            .shape_a = ball_collision_shape_box(0.55, 0.35),
            .shape_b = ball_collision_shape_box(0.50, 0.35),
            .position_a_m = {3.05, 3.00},
            .position_b_m = {3.98, 3.00},
            .expected_max_depth_m = 0.16,
            .expected_normal_from_a_to_b = {1.0, 0.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .use_exact_polygon = 0,
        },
        {
            .name = "edge_into_edge_exact_polygon_v1",
            .source_detail = "exact_polygon",
            .shape_a = lab_polygon_box(0.55, 0.35),
            .shape_b = lab_polygon_box(0.50, 0.35),
            .position_a_m = {3.05, 3.00},
            .position_b_m = {3.98, 3.00},
            .expected_max_depth_m = 0.16,
            .expected_normal_from_a_to_b = {1.0, 0.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .use_exact_polygon = 1,
        },
        {
            .name = "flat_box_side_to_wall_exact_polygon_v1",
            .source_detail = "exact_polygon",
            .shape_a = lab_polygon_box(0.45, 0.32),
            .shape_b = lab_polygon_box(0.12, 1.10),
            .position_a_m = {2.95, 3.00},
            .position_b_m = {3.48, 3.00},
            .velocity_a_mps = {0.80, 0.12},
            .expected_max_depth_m = 0.06,
            .expected_normal_from_a_to_b = {1.0, 0.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .use_exact_polygon = 1,
        },
        {
            .name = "angled_box_corner_to_wall_edge_exact_polygon_v1",
            .source_detail = "exact_polygon",
            .shape_a = lab_polygon_box(0.46, 0.30),
            .shape_b = lab_polygon_box(0.12, 1.10),
            .position_a_m = {2.98, 3.03},
            .position_b_m = {3.48, 3.00},
            .velocity_a_mps = {0.90, -0.20},
            .angle_a_rad = 0.48,
            .expected_max_depth_m = 0.20,
            .expected_normal_from_a_to_b = {1.0, 0.0},
            .expected_min_normal_dot = 0.80,
            .expected_min_contact_points = 1,
            .expected_max_contact_points = 2,
            .use_exact_polygon = 1,
        },
        {
            .name = "glancing_corner_exact_polygon_v1",
            .source_detail = "exact_polygon",
            .shape_a = lab_polygon_box(0.50, 0.32),
            .shape_b = lab_polygon_box(0.50, 0.32),
            .position_a_m = {3.00, 3.00},
            .position_b_m = {3.74, 3.42},
            .velocity_a_mps = {0.853, 0.523},
            .angle_a_rad = 0.55,
            .angle_b_rad = -0.18,
            .expected_max_depth_m = 0.28,
            .expected_normal_from_a_to_b = {0.853, 0.523},
            .expected_min_normal_dot = 0.95,
            .expected_min_contact_points = 1,
            .expected_max_contact_points = 1,
            .use_exact_polygon = 1,
        },
        {
            .name = "rotated_side_swipe_exact_polygon_v1",
            .source_detail = "exact_polygon",
            .shape_a = lab_polygon_box(0.65, 0.24),
            .shape_b = lab_polygon_box(0.65, 0.24),
            .position_a_m = {3.10, 3.00},
            .position_b_m = {3.95, 3.12},
            .velocity_a_mps = {0.199, -0.980},
            .angle_a_rad = 0.20,
            .angle_b_rad = 0.20,
            .expected_max_depth_m = 0.45,
            .expected_normal_from_a_to_b = {0.199, -0.980},
            .expected_min_normal_dot = 0.95,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .use_exact_polygon = 1,
        },
        {
            .name = "compound_part_corner_hit_v1",
            .source_detail = "exact_compound",
            .shape_a = lab_polygon_hex(0.42),
            .shape_b = lab_polygon_box(0.48, 0.28),
            .position_a_m = {3.10, 3.00},
            .position_b_m = {3.78, 3.25},
            .velocity_a_mps = {0.997, -0.074},
            .angle_a_rad = 0.45,
            .angle_b_rad = -0.12,
            .expected_max_depth_m = 0.24,
            .expected_normal_from_a_to_b = {0.997, -0.074},
            .expected_min_normal_dot = 0.95,
            .expected_min_contact_points = 1,
            .expected_max_contact_points = 1,
            .use_exact_polygon = 1,
        },
        {
            .name = "resting_support_exact_polygon_v1_t0",
            .source_detail = "exact_polygon",
            .persistence_group = "resting_support_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.55, 0.30),
            .shape_b = lab_polygon_box(0.80, 0.18),
            .position_a_m = {3.45, 3.38},
            .position_b_m = {3.45, 2.92},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8101,
            .body_b_id = 8102,
            .use_exact_polygon = 1,
        },
        {
            .name = "resting_support_exact_polygon_v1_t1",
            .source_detail = "exact_polygon",
            .persistence_group = "resting_support_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.55, 0.30),
            .shape_b = lab_polygon_box(0.80, 0.18),
            .position_a_m = {3.455, 3.38},
            .position_b_m = {3.45, 2.92},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8101,
            .body_b_id = 8102,
            .use_exact_polygon = 1,
        },
        {
            .name = "resting_support_exact_polygon_v1_t2",
            .source_detail = "exact_polygon",
            .persistence_group = "resting_support_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.55, 0.30),
            .shape_b = lab_polygon_box(0.80, 0.18),
            .position_a_m = {3.460, 3.38},
            .position_b_m = {3.45, 2.92},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8101,
            .body_b_id = 8102,
            .use_exact_polygon = 1,
        },
        {
            .name = "resting_support_exact_polygon_v1_t3",
            .source_detail = "exact_polygon",
            .persistence_group = "resting_support_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.55, 0.30),
            .shape_b = lab_polygon_box(0.80, 0.18),
            .position_a_m = {3.465, 3.38},
            .position_b_m = {3.45, 2.92},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8101,
            .body_b_id = 8102,
            .use_exact_polygon = 1,
        },
        {
            .name = "stack_resting_pair_exact_polygon_v1_t0",
            .source_detail = "exact_polygon",
            .persistence_group = "stack_resting_pair_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.45, 0.26),
            .shape_b = lab_polygon_box(0.56, 0.28),
            .position_a_m = {4.65, 3.54},
            .position_b_m = {4.65, 3.02},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8201,
            .body_b_id = 8202,
            .use_exact_polygon = 1,
        },
        {
            .name = "stack_resting_pair_exact_polygon_v1_t1",
            .source_detail = "exact_polygon",
            .persistence_group = "stack_resting_pair_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.45, 0.26),
            .shape_b = lab_polygon_box(0.56, 0.28),
            .position_a_m = {4.655, 3.54},
            .position_b_m = {4.65, 3.02},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8201,
            .body_b_id = 8202,
            .use_exact_polygon = 1,
        },
        {
            .name = "stack_resting_pair_exact_polygon_v1_t2",
            .source_detail = "exact_polygon",
            .persistence_group = "stack_resting_pair_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.45, 0.26),
            .shape_b = lab_polygon_box(0.56, 0.28),
            .position_a_m = {4.660, 3.54},
            .position_b_m = {4.65, 3.02},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8201,
            .body_b_id = 8202,
            .use_exact_polygon = 1,
        },
        {
            .name = "stack_resting_pair_exact_polygon_v1_t3",
            .source_detail = "exact_polygon",
            .persistence_group = "stack_resting_pair_exact_polygon_v1",
            .shape_a = lab_polygon_box(0.45, 0.26),
            .shape_b = lab_polygon_box(0.56, 0.28),
            .position_a_m = {4.665, 3.54},
            .position_b_m = {4.65, 3.02},
            .expected_max_depth_m = 0.05,
            .expected_normal_from_a_to_b = {0.0, -1.0},
            .expected_min_normal_dot = 0.98,
            .expected_min_contact_points = 2,
            .expected_max_contact_points = 2,
            .body_a_id = 8201,
            .body_b_id = 8202,
            .use_exact_polygon = 1,
        },
    };

    const int fixture_count = (int)(sizeof(fixtures) / sizeof(fixtures[0]));
    const int dynamic_stack_frame_count = 4;
    const int total_frame_count = fixture_count + dynamic_stack_frame_count;
    if (total_frame_count > BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_MAX_FRAMES) {
        return false;
    }
    out_audit->frame_count = total_frame_count;
    out_audit->scan_frame_count = total_frame_count;
    out_audit->last_relative_frame = total_frame_count - 1;
    out_audit->scene.config = ball_rigid_random_scene_config_default();
    out_audit->scene.config.profile_name = "curated_contact_lab_v1";
    out_audit->scene.config.seed = 0;
    out_audit->scene.config.room_width_m = 7.0;
    out_audit->scene.config.room_height_m = 6.0;
    out_audit->scene.body_count = 3;

    for (int i = 0; i < fixture_count; ++i) {
        if (!lab_collect_fixture_contact(&fixtures[i], i, &out_audit->frames[i])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[i].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[i].contact_count;
        }
        if (out_audit->frames[i].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[i].max_overlap_m;
        }
        out_audit->proxy_box_contact_count += out_audit->frames[i].contact_debug.proxy_aabb_contact_count;
        out_audit->exact_polygon_contact_count += out_audit->frames[i].contact_debug.exact_polygon_contact_count;
        out_audit->compound_exact_polygon_contact_count += out_audit->frames[i].contact_debug.exact_compound_contact_count;
        out_audit->compound_pending_count += out_audit->frames[i].contact_debug.compound_pending_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[i].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[i].total_correction_depth_m;
    }
    for (int i = 0; i < dynamic_stack_frame_count; ++i) {
        const int frame_index = fixture_count + i;
        if (!lab_collect_dynamic_stack_frame(frame_index, i, &out_audit->frames[frame_index])) {
            return false;
        }
        ++out_audit->contact_frames_in_window;
        if (out_audit->frames[frame_index].contact_count > out_audit->max_contacts_in_window) {
            out_audit->max_contacts_in_window = out_audit->frames[frame_index].contact_count;
        }
        if (out_audit->frames[frame_index].max_overlap_m > out_audit->max_overlap_m) {
            out_audit->max_overlap_m = out_audit->frames[frame_index].max_overlap_m;
        }
        out_audit->proxy_box_contact_count += out_audit->frames[frame_index].contact_debug.proxy_aabb_contact_count;
        out_audit->exact_polygon_contact_count += out_audit->frames[frame_index].contact_debug.exact_polygon_contact_count;
        out_audit->compound_exact_polygon_contact_count +=
            out_audit->frames[frame_index].contact_debug.exact_compound_contact_count;
        out_audit->compound_pending_count += out_audit->frames[frame_index].contact_debug.compound_pending_contact_count;
        out_audit->total_normal_impulse_kg_mps += out_audit->frames[frame_index].total_normal_impulse_kg_mps;
        out_audit->total_correction_depth_m += out_audit->frames[frame_index].total_correction_depth_m;
    }

    return true;
}

bool ball_rigid_contact_lab_audit_write_summary(
    const BallRigidRandomSceneContactAudit2D* audit,
    char* buffer,
    size_t buffer_size) {
    if (audit == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    buffer[0] = '\0';
    char* cursor = buffer;
    size_t remaining = buffer_size;
    char line[1024];

    snprintf(
        line,
        sizeof(line),
        "contact_lab_audit lab=%s fixtures=%d event_found=%d frames=%d body_count=%d analysis=artifact_json\n",
        audit->profile_name != NULL ? audit->profile_name : "(null)",
        audit->frame_count,
        audit->event_found,
        audit->frame_count,
        audit->body_count);
    lab_append_summary_line(&cursor, &remaining, line);

    snprintf(
        line,
        sizeof(line),
        "contact_lab_audit_metrics contact_frames=%d max_contacts=%d proxy_aabb=%d exact_polygon=%d exact_compound=%d compound_pending=%d max_overlap=%.6fm correction=%.6fm\n",
        audit->contact_frames_in_window,
        audit->max_contacts_in_window,
        audit->proxy_box_contact_count,
        audit->exact_polygon_contact_count,
        audit->compound_exact_polygon_contact_count,
        audit->compound_pending_count,
        audit->max_overlap_m,
        audit->total_correction_depth_m);
    lab_append_summary_line(&cursor, &remaining, line);

    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        snprintf(
            line,
            sizeof(line),
            "contact_lab_fixture[%d]=name=%s source=%s contacts=%d points=%d expected_points=%d..%d normal=(%.3f,%.3f) depth=%.6fm expected=%s max_depth=%.3fm min_normal_dot=%.2f baseline_after=%.6fm tuned_after=%.6fm improvement=%.6fm solver_points=%d normal_impulse_points=%d tangent_before=%.6fmps tangent_without_friction=%.6fmps tangent_after=%.6fmps friction_capacity=%.6fkg_mps friction_utilization=%.6f worst_normal_after=%.6fmps temporal_same_frame=%d late_candidate=%d response_without_contact=%d\n",
            i,
            frame->fixture_name != NULL ? frame->fixture_name : "(null)",
            frame->contact_debug.contact_count > 0 && frame->contact_debug.contacts[0].source_detail != NULL
                ? frame->contact_debug.contacts[0].source_detail
                : "none",
            frame->contact_debug.contact_count,
            frame->contact_debug.contact_count > 0 ? frame->contact_debug.contacts[0].contact_point_count : 0,
            frame->expected_min_contact_points,
            frame->expected_max_contact_points,
            frame->contact_debug.contact_count > 0 ? frame->contact_debug.contacts[0].normal_from_a_to_b.x : 0.0,
            frame->contact_debug.contact_count > 0 ? frame->contact_debug.contacts[0].normal_from_a_to_b.y : 0.0,
            frame->contact_debug.contact_count > 0 ? frame->contact_debug.contacts[0].penetration_depth_m : 0.0,
            frame->expected_source_bucket != NULL ? frame->expected_source_bucket : "none",
            frame->expected_max_depth_m,
            frame->expected_min_normal_dot,
            frame->solver_baseline_max_depth_after_m,
            frame->solver_tuned_max_depth_after_m,
            frame->solver_depth_improvement_m,
            frame->solver_velocity_point_count,
            frame->solver_velocity_normal_impulse_points,
            frame->solver_velocity_max_abs_tangent_speed_before_mps,
            frame->solver_velocity_max_abs_tangent_speed_without_friction_mps,
            frame->solver_velocity_max_abs_tangent_speed_after_mps,
            frame->solver_velocity_total_friction_capacity_kg_mps,
            frame->solver_velocity_friction_capacity_utilization,
            frame->solver_velocity_worst_normal_speed_after_mps,
            frame->temporal_same_frame_response,
            frame->temporal_late_response_candidate,
            frame->temporal_response_without_contact_candidate);
        lab_append_summary_line(&cursor, &remaining, line);
    }

    snprintf(
        line,
        sizeof(line),
        "contact_lab_audit_scope mode=curated_fixture_artifacts random_scene=unchanged exact_polygon=artifact_proven classifier=contact_analysis_json solver_tuning=velocity_iterations_64_position_slop_0.001_to_0.0005 temporal_metric=same_frame_response_v1\n");
    lab_append_summary_line(&cursor, &remaining, line);

    return remaining > 0;
}
