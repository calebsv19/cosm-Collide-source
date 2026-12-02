// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid_random_scene_contact_audit_artifacts.h"

#include "artifacts/rigid_random_scene_contact_audit_frame_bmp.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

static BallCollisionVec2 frame_body_velocity_at_point(
    const BallRigidBody2D* body,
    BallCollisionVec2 point_m);

static int ensure_directory_exists(const char* path) {
    char buffer[PATH_MAX];
    size_t len;
    char* cursor;

    if (path == NULL || path[0] == '\0') {
        errno = EINVAL;
        return -1;
    }
    len = strlen(path);
    if (len >= sizeof(buffer)) {
        errno = ENAMETOOLONG;
        return -1;
    }
    memcpy(buffer, path, len + 1);
    for (cursor = buffer + 1; *cursor != '\0'; ++cursor) {
        if (*cursor == '/') {
            *cursor = '\0';
            if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
                return -1;
            }
            *cursor = '/';
        }
    }
    if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
        return -1;
    }
    return 0;
}

static void print_artifact_errno_failure(const char* stage, const char* path) {
    fprintf(
        stderr,
        "rigid random scene contact audit artifact %s failed path=%s error=%s\n",
        stage ? stage : "operation",
        path ? path : "(null)",
        strerror(errno));
}

static int audit_is_runtime_stack_drift_stress(const BallRigidRandomSceneContactAudit2D* audit) {
    return audit != NULL &&
        audit->profile_name != NULL &&
        strcmp(audit->profile_name, "runtime_stack_drift_stress_fixture_v1") == 0;
}

static int audit_is_runtime_stack_tilt_breakaway(const BallRigidRandomSceneContactAudit2D* audit) {
    return audit != NULL &&
        audit->profile_name != NULL &&
        strcmp(audit->profile_name, "runtime_stack_tilt_breakaway_fixture_v1") == 0;
}

static int audit_is_runtime_stack_topple_followthrough(const BallRigidRandomSceneContactAudit2D* audit) {
    return audit != NULL &&
        audit->profile_name != NULL &&
        strcmp(audit->profile_name, "runtime_stack_topple_followthrough_fixture_v1") == 0;
}

static int write_audit_json(
    const BallRigidRandomSceneContactAudit2D* audit,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.random_scene_contact_audit.v1\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", audit->profile_name ? audit->profile_name : "");
    fprintf(stream, "  \"seed\": \"0x%016llx\",\n", (unsigned long long)audit->seed);
    fprintf(stream, "  \"event_found\": %s,\n", audit->event_found ? "true" : "false");
    fprintf(stream, "  \"event_frame\": %d,\n", audit->event_frame_index);
    fprintf(stream, "  \"event_kind\": \"%s\",\n", audit->event_kind ? audit->event_kind : "");
    fprintf(stream, "  \"event_source_bucket\": \"%s\",\n", audit->event_source_bucket ? audit->event_source_bucket : "");
    fprintf(stream, "  \"frame_count\": %d,\n", audit->frame_count);
    fprintf(stream, "  \"body_count\": %d,\n", audit->body_count);
    fprintf(stream, "  \"metrics\": {\n");
    fprintf(stream, "    \"contact_frames\": %d,\n", audit->contact_frames_in_window);
    fprintf(stream, "    \"max_contacts\": %d,\n", audit->max_contacts_in_window);
    fprintf(stream, "    \"max_overlap_m\": %.6f,\n", audit->max_overlap_m);
    fprintf(stream, "    \"toi_contacts\": %d,\n", audit->toi_contact_count);
    fprintf(stream, "    \"proxy_box_contacts\": %d,\n", audit->proxy_box_contact_count);
    fprintf(stream, "    \"exact_polygon_contacts\": %d,\n", audit->exact_polygon_contact_count);
    fprintf(stream, "    \"exact_compound_contacts\": %d,\n", audit->compound_exact_polygon_contact_count);
    fprintf(stream, "    \"compound_part_contacts\": %d\n", audit->compound_part_contact_count);
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"frames\": [\n");
    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        fprintf(stream, "    {\n");
        fprintf(stream, "      \"fixture\": \"%s\",\n", frame->fixture_name ? frame->fixture_name : "");
        fprintf(
            stream,
            "      \"expected_source_bucket\": \"%s\",\n",
            frame->expected_source_bucket ? frame->expected_source_bucket : "");
        fprintf(stream, "      \"expected_max_depth_m\": %.6f,\n", frame->expected_max_depth_m);
        fprintf(
            stream,
            "      \"expected_normal\": [%.6f, %.6f],\n",
            frame->expected_normal_from_a_to_b.x,
            frame->expected_normal_from_a_to_b.y);
        fprintf(stream, "      \"expected_min_normal_dot\": %.6f,\n", frame->expected_min_normal_dot);
        fprintf(stream, "      \"solver_baseline_position_slop_m\": %.6f,\n", frame->solver_baseline_position_slop_m);
        fprintf(stream, "      \"solver_tuned_position_slop_m\": %.6f,\n", frame->solver_tuned_position_slop_m);
        fprintf(
            stream,
            "      \"solver_baseline_max_depth_after_m\": %.6f,\n",
            frame->solver_baseline_max_depth_after_m);
        fprintf(
            stream,
            "      \"solver_tuned_max_depth_after_m\": %.6f,\n",
            frame->solver_tuned_max_depth_after_m);
        fprintf(stream, "      \"solver_depth_improvement_m\": %.6f,\n", frame->solver_depth_improvement_m);
        fprintf(
            stream,
            "      \"temporal_response_normal_impulse_delta_kg_mps\": %.6f,\n",
            frame->temporal_response_normal_impulse_delta_kg_mps);
        fprintf(
            stream,
            "      \"temporal_response_correction_depth_delta_m\": %.6f,\n",
            frame->temporal_response_correction_depth_delta_m);
        fprintf(stream, "      \"temporal_contact_generated\": %s,\n", frame->temporal_contact_generated ? "true" : "false");
        fprintf(stream, "      \"temporal_response_applied\": %s,\n", frame->temporal_response_applied ? "true" : "false");
        fprintf(stream, "      \"temporal_same_frame_response\": %s,\n", frame->temporal_same_frame_response ? "true" : "false");
        fprintf(
            stream,
            "      \"temporal_late_response_candidate\": %s,\n",
            frame->temporal_late_response_candidate ? "true" : "false");
        fprintf(
            stream,
            "      \"temporal_response_without_contact_candidate\": %s,\n",
            frame->temporal_response_without_contact_candidate ? "true" : "false");
        fprintf(stream, "      \"frame\": %d,\n", frame->frame_index);
        fprintf(stream, "      \"relative\": %d,\n", frame->relative_index);
        fprintf(stream, "      \"event\": %s,\n", frame->event_frame ? "true" : "false");
        fprintf(stream, "      \"contact_count\": %d,\n", frame->contact_count);
        fprintf(stream, "      \"debug_contact_count\": %d,\n", frame->contact_debug.contact_count);
        fprintf(stream, "      \"risk_pair\": [%d, %d],\n", frame->risk_body_a_id, frame->risk_body_b_id);
        fprintf(stream, "      \"risk_score\": %.6f,\n", frame->risk_score);
        fprintf(stream, "      \"current_overlap_m\": %.6f,\n", frame->current_overlap_m);
        fprintf(stream, "      \"projected_overlap_m\": %.6f,\n", frame->projected_overlap_m);
        fprintf(stream, "      \"frame_bmp\": \"frames/frame_%+03d.bmp\",\n", frame->relative_index);
        fprintf(stream, "      \"contacts\": [\n");
        for (int contact_index = 0; contact_index < frame->contact_debug.contact_count; ++contact_index) {
            const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[contact_index];
            fprintf(stream, "        {\n");
            fprintf(stream, "          \"source_kind\": \"%s\",\n", contact->source_kind ? contact->source_kind : "");
            fprintf(stream, "          \"source_detail\": \"%s\",\n", contact->source_detail ? contact->source_detail : "");
            fprintf(stream, "          \"body_a\": %d,\n", contact->body_a_id);
            fprintf(stream, "          \"body_b\": %d,\n", contact->body_b_id);
            fprintf(stream, "          \"normal\": [%.6f, %.6f],\n", contact->normal_from_a_to_b.x, contact->normal_from_a_to_b.y);
            fprintf(stream, "          \"depth_m\": %.6f,\n", contact->penetration_depth_m);
            fprintf(stream, "          \"points\": [");
            for (int point = 0; point < contact->contact_point_count; ++point) {
                fprintf(
                    stream,
                    "%s[%.6f, %.6f]",
                    point > 0 ? ", " : "",
                    contact->contact_points_m[point].x,
                    contact->contact_points_m[point].y);
            }
            fprintf(stream, "]\n");
            fprintf(stream, "        }%s\n", (contact_index + 1) < frame->contact_debug.contact_count ? "," : "");
        }
        fprintf(stream, "      ]\n");
        fprintf(stream, "    }%s\n", (i + 1) < audit->frame_count ? "," : "");
    }
    fprintf(stream, "  ]\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static double contact_normal_length(const BallRigidContactWorldDebugContact2D* contact) {
    if (contact == NULL) {
        return 0.0;
    }
    return sqrt(
        contact->normal_from_a_to_b.x * contact->normal_from_a_to_b.x +
        contact->normal_from_a_to_b.y * contact->normal_from_a_to_b.y);
}

static int frame_has_expected_source(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->expected_source_bucket == NULL || frame->expected_source_bucket[0] == '\0') {
        return 1;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const char* detail = frame->contact_debug.contacts[i].source_detail;
        if (detail != NULL && strcmp(detail, frame->expected_source_bucket) == 0) {
            return 1;
        }
    }
    return 0;
}

static double frame_max_contact_depth(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_depth = 0.0;
    if (frame == NULL) {
        return max_depth;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const double depth = frame->contact_debug.contacts[i].penetration_depth_m;
        if (depth > max_depth) {
            max_depth = depth;
        }
    }
    return max_depth;
}

static double frame_runtime_stack_correction_residue_depth_m(
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL) {
        return 0.0;
    }
    if (frame->solver_tuned_position_slop_m > 0.0) {
        return frame->solver_tuned_max_depth_after_m;
    }
    return frame->max_overlap_m;
}

static int frame_depth_within_limit(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->expected_max_depth_m <= 0.0) {
        return 1;
    }
    return frame_max_contact_depth(frame) <= frame->expected_max_depth_m ? 1 : 0;
}

static int frame_primary_contact_point_count(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->contact_debug.contact_count <= 0) {
        return 0;
    }
    return frame->contact_debug.contacts[0].contact_point_count;
}

static int frame_total_contact_point_count(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    int point_count = 0;
    if (frame == NULL) {
        return point_count;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        point_count += frame->contact_debug.contacts[i].contact_point_count;
    }
    return point_count;
}

static int frame_contact_point_count_within_expected(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->expected_min_contact_points <= 0 || frame->expected_max_contact_points <= 0) {
        return 1;
    }
    const int point_count = frame_primary_contact_point_count(frame);
    return point_count >= frame->expected_min_contact_points &&
        point_count <= frame->expected_max_contact_points;
}

static int frame_expects_two_point_manifold(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame != NULL && frame->expected_min_contact_points >= 2;
}

static double frame_best_expected_normal_dot(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double best_dot = -2.0;
    if (frame == NULL || frame->expected_min_normal_dot <= 0.0) {
        return 1.0;
    }
    const double expected_length = sqrt(
        frame->expected_normal_from_a_to_b.x * frame->expected_normal_from_a_to_b.x +
        frame->expected_normal_from_a_to_b.y * frame->expected_normal_from_a_to_b.y);
    if (expected_length <= 0.0) {
        return 1.0;
    }
    const BallCollisionVec2 expected = {
        frame->expected_normal_from_a_to_b.x / expected_length,
        frame->expected_normal_from_a_to_b.y / expected_length,
    };
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        const double dot =
            contact->normal_from_a_to_b.x * expected.x +
            contact->normal_from_a_to_b.y * expected.y;
        if (dot > best_dot) {
            best_dot = dot;
        }
    }
    return best_dot;
}

static int frame_expected_normal_matches(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->expected_min_normal_dot <= 0.0) {
        return 1;
    }
    return frame_best_expected_normal_dot(frame) >= frame->expected_min_normal_dot ? 1 : 0;
}

static const BallRigidBody2D* frame_find_body(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    int body_id) {
    if (audit == NULL || frame == NULL) {
        return NULL;
    }
    for (int i = 0; i < audit->body_count && i < BALL_RIGID_RANDOM_SCENE_MAX_BODIES; ++i) {
        if (frame->bodies[i].id == body_id) {
            return &frame->bodies[i];
        }
    }
    return NULL;
}

static int frame_name_contains(const BallRigidRandomSceneContactAuditFrame2D* frame, const char* needle) {
    return frame != NULL &&
        frame->fixture_name != NULL &&
        needle != NULL &&
        strstr(frame->fixture_name, needle) != NULL;
}

static int frame_is_angular_fidelity_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->contact_debug.contact_count <= 0) {
        return 0;
    }
    return frame_name_contains(frame, "glancing") ||
        frame_name_contains(frame, "rotated") ||
        frame_name_contains(frame, "corner") ||
        frame_name_contains(frame, "side_swipe") ||
        frame_name_contains(frame, "compound");
}

static int frame_is_contact_persistence_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_name_contains(frame, "resting") ||
        frame_name_contains(frame, "support") ||
        frame_name_contains(frame, "sliding");
}

static int frame_is_resting_support_persistence_track(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_name_contains(frame, "resting_support_exact_polygon_v1");
}

static int frame_is_stack_resting_quality_track(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_name_contains(frame, "stack_resting_pair_exact_polygon_v1");
}

static int frame_is_dynamic_stack_quality_track(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_name_contains(frame, "dynamic_stack_three_body_exact_polygon_v1");
}

static double frame_dynamic_stack_max_downward_speed_after_mps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_downward_speed_mps = 0.0;
    if (audit == NULL || frame == NULL) {
        return max_downward_speed_mps;
    }
    for (int i = 0; i < audit->body_count && i < BALL_RIGID_RANDOM_SCENE_MAX_BODIES; ++i) {
        const BallRigidBody2D* body = &frame->bodies[i];
        if (body->id <= 0 || body->is_static || body->velocity_mps.y >= 0.0) {
            continue;
        }
        const double downward_speed_mps = -body->velocity_mps.y;
        if (downward_speed_mps > max_downward_speed_mps) {
            max_downward_speed_mps = downward_speed_mps;
        }
    }
    return max_downward_speed_mps;
}

static double frame_dynamic_stack_lateral_drift_m(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL) {
        return 0.0;
    }
    const BallRigidBody2D* base = NULL;
    const BallRigidBody2D* middle = NULL;
    const BallRigidBody2D* top = NULL;
    for (int i = 0; i < BALL_RIGID_RANDOM_SCENE_MAX_BODIES; ++i) {
        if (frame->bodies[i].id == 8301) {
            base = &frame->bodies[i];
        } else if (frame->bodies[i].id == 8302) {
            middle = &frame->bodies[i];
        } else if (frame->bodies[i].id == 8303) {
            top = &frame->bodies[i];
        }
    }
    if (base == NULL || middle == NULL || top == NULL) {
        return 0.0;
    }
    const double middle_drift_m = fabs(middle->position_m.x - base->position_m.x);
    const double top_drift_m = fabs(top->position_m.x - base->position_m.x);
    return middle_drift_m > top_drift_m ? middle_drift_m : top_drift_m;
}

static int contact_is_runtime_stack_support(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallRigidContactWorldDebugContact2D* contact) {
    if (audit == NULL ||
        frame == NULL ||
        contact == NULL ||
        frame->fixture_name != NULL ||
        contact->source_kind == NULL ||
        strcmp(contact->source_kind, "body") != 0 ||
        fabs(contact->normal_from_a_to_b.y) < 0.900 ||
        fabs(contact->normal_from_a_to_b.x) > 0.350) {
        return 0;
    }
    const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
    const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
    return body_a != NULL && body_b != NULL && !body_a->is_static && !body_b->is_static;
}

static int frame_runtime_stack_support_contact_count(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    int support_contacts = 0;
    if (audit == NULL || frame == NULL) {
        return 0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        if (contact_is_runtime_stack_support(audit, frame, &frame->contact_debug.contacts[i])) {
            ++support_contacts;
        }
    }
    return support_contacts;
}

static int frame_runtime_stack_support_point_count(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    int support_points = 0;
    if (audit == NULL || frame == NULL) {
        return 0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (contact_is_runtime_stack_support(audit, frame, contact)) {
            support_points += contact->contact_point_count;
        }
    }
    return support_points;
}

static double frame_runtime_stack_max_downward_speed_after_mps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_downward_speed_mps = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const int upper_body_id = contact->normal_from_a_to_b.y >= 0.0
            ? contact->body_b_id
            : contact->body_a_id;
        const BallRigidBody2D* upper_body = frame_find_body(audit, frame, upper_body_id);
        if (upper_body != NULL && upper_body->velocity_mps.y < 0.0) {
            const double downward_speed_mps = -upper_body->velocity_mps.y;
            if (downward_speed_mps > max_downward_speed_mps) {
                max_downward_speed_mps = downward_speed_mps;
            }
        }
    }
    return max_downward_speed_mps;
}

static double frame_runtime_stack_max_abs_angular_velocity_after_radps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_abs_angular_velocity_radps = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a != NULL) {
            const double abs_angular = fabs(body_a->angular_velocity_radps);
            if (abs_angular > max_abs_angular_velocity_radps) {
                max_abs_angular_velocity_radps = abs_angular;
            }
        }
        if (body_b != NULL) {
            const double abs_angular = fabs(body_b->angular_velocity_radps);
            if (abs_angular > max_abs_angular_velocity_radps) {
                max_abs_angular_velocity_radps = abs_angular;
            }
        }
    }
    return max_abs_angular_velocity_radps;
}

static const BallRigidContactWorldDebugContact2D* frame_first_runtime_stack_support_contact(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (audit == NULL || frame == NULL) {
        return NULL;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (contact_is_runtime_stack_support(audit, frame, contact)) {
            return contact;
        }
    }
    return NULL;
}

static double frame_runtime_stack_max_lateral_drift_m(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_lateral_drift_m = 0.0;
    if (audit == NULL || frame == NULL) {
        return max_lateral_drift_m;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a == NULL || body_b == NULL) {
            continue;
        }
        const double lateral_drift_m = fabs(body_a->position_m.x - body_b->position_m.x);
        if (lateral_drift_m > max_lateral_drift_m) {
            max_lateral_drift_m = lateral_drift_m;
        }
    }
    return max_lateral_drift_m;
}

static double body_local_half_width_m(const BallRigidBody2D* body) {
    double half_width_m = 0.0;
    if (body == NULL) {
        return 0.0;
    }
    if (body->shape.kind == BALL_COLLISION_SHAPE_BOX) {
        return fabs(body->shape.offset_m.x) + body->shape.data.box.half_width_m;
    }
    if (body->shape.kind == BALL_COLLISION_SHAPE_CIRCLE) {
        return fabs(body->shape.offset_m.x) + body->shape.data.circle.radius_m;
    }
    if (body->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        for (int i = 0; i < body->shape.data.polygon.vertex_count; ++i) {
            const double x_m = fabs(body->shape.offset_m.x + body->shape.data.polygon.vertices[i].x);
            if (x_m > half_width_m) {
                half_width_m = x_m;
            }
        }
    }
    return half_width_m;
}

static double frame_runtime_stack_min_support_margin_m(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    int found = 0;
    double min_support_margin_m = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a == NULL || body_b == NULL) {
            continue;
        }
        const BallRigidBody2D* support_body =
            body_a->position_m.y <= body_b->position_m.y ? body_a : body_b;
        const BallRigidBody2D* load_body = support_body == body_a ? body_b : body_a;
        const double support_margin_m =
            body_local_half_width_m(support_body) -
            fabs(load_body->position_m.x - support_body->position_m.x);
        if (!found || support_margin_m < min_support_margin_m) {
            min_support_margin_m = support_margin_m;
            found = 1;
        }
    }
    return found ? min_support_margin_m : 0.0;
}

static double frame_runtime_stack_max_abs_tilt_angle_rad(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_abs_tilt_angle_rad = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a != NULL && fabs(body_a->angle_rad) > max_abs_tilt_angle_rad) {
            max_abs_tilt_angle_rad = fabs(body_a->angle_rad);
        }
        if (body_b != NULL && fabs(body_b->angle_rad) > max_abs_tilt_angle_rad) {
            max_abs_tilt_angle_rad = fabs(body_b->angle_rad);
        }
    }
    return max_abs_tilt_angle_rad;
}

static double frame_runtime_stack_max_abs_relative_tilt_rad(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_abs_relative_tilt_rad = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a == NULL || body_b == NULL) {
            continue;
        }
        const double relative_tilt_rad = fabs(body_a->angle_rad - body_b->angle_rad);
        if (relative_tilt_rad > max_abs_relative_tilt_rad) {
            max_abs_relative_tilt_rad = relative_tilt_rad;
        }
    }
    return max_abs_relative_tilt_rad;
}

static double frame_runtime_stack_min_support_separation_velocity_after_mps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    int found = 0;
    double min_separation_mps = 0.0;
    if (audit == NULL || frame == NULL) {
        return 0.0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (!contact_is_runtime_stack_support(audit, frame, contact)) {
            continue;
        }
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a == NULL || body_b == NULL) {
            continue;
        }
        if (contact->contact_point_count <= 0) {
            const double relative_x = body_b->velocity_mps.x - body_a->velocity_mps.x;
            const double relative_y = body_b->velocity_mps.y - body_a->velocity_mps.y;
            const double separation_mps =
                relative_x * contact->normal_from_a_to_b.x +
                relative_y * contact->normal_from_a_to_b.y;
            if (!found || separation_mps < min_separation_mps) {
                min_separation_mps = separation_mps;
                found = 1;
            }
            continue;
        }
        for (int point_index = 0; point_index < contact->contact_point_count; ++point_index) {
            const BallCollisionVec2 point = contact->contact_points_m[point_index];
            const BallCollisionVec2 velocity_a = frame_body_velocity_at_point(body_a, point);
            const BallCollisionVec2 velocity_b = frame_body_velocity_at_point(body_b, point);
            const double separation_mps =
                (velocity_b.x - velocity_a.x) * contact->normal_from_a_to_b.x +
                (velocity_b.y - velocity_a.y) * contact->normal_from_a_to_b.y;
            if (!found || separation_mps < min_separation_mps) {
                min_separation_mps = separation_mps;
                found = 1;
            }
        }
    }
    return found ? min_separation_mps : 0.0;
}

static double frame_contact_max_lever_arm_m(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double max_lever_arm = 0.0;
    if (audit == NULL || frame == NULL) {
        return max_lever_arm;
    }
    for (int contact_index = 0; contact_index < frame->contact_debug.contact_count; ++contact_index) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[contact_index];
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        for (int point_index = 0; point_index < contact->contact_point_count; ++point_index) {
            const BallCollisionVec2 point = contact->contact_points_m[point_index];
            if (body_a != NULL) {
                const double dx = point.x - body_a->position_m.x;
                const double dy = point.y - body_a->position_m.y;
                const double lever = sqrt(dx * dx + dy * dy);
                if (lever > max_lever_arm) {
                    max_lever_arm = lever;
                }
            }
            if (body_b != NULL) {
                const double dx = point.x - body_b->position_m.x;
                const double dy = point.y - body_b->position_m.y;
                const double lever = sqrt(dx * dx + dy * dy);
                if (lever > max_lever_arm) {
                    max_lever_arm = lever;
                }
            }
        }
    }
    return max_lever_arm;
}

static double frame_contact_angular_response_abs_radps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    double response = 0.0;
    if (audit == NULL || frame == NULL) {
        return response;
    }
    for (int contact_index = 0; contact_index < frame->contact_debug.contact_count; ++contact_index) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[contact_index];
        const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
        const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
        if (body_a != NULL) {
            response += fabs(body_a->angular_velocity_radps);
        }
        if (body_b != NULL) {
            response += fabs(body_b->angular_velocity_radps);
        }
    }
    return response;
}

static BallCollisionVec2 frame_body_velocity_at_point(
    const BallRigidBody2D* body,
    BallCollisionVec2 point_m) {
    const double r_x = point_m.x - body->position_m.x;
    const double r_y = point_m.y - body->position_m.y;
    return ball_collision_vec2(
        body->velocity_mps.x - body->angular_velocity_radps * r_y,
        body->velocity_mps.y + body->angular_velocity_radps * r_x);
}

static double frame_contact_separation_velocity_mps(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (audit == NULL || frame == NULL || frame->contact_debug.contact_count <= 0) {
        return 0.0;
    }
    const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[0];
    const BallRigidBody2D* body_a = frame_find_body(audit, frame, contact->body_a_id);
    const BallRigidBody2D* body_b = frame_find_body(audit, frame, contact->body_b_id);
    if (body_a == NULL || body_b == NULL) {
        return 0.0;
    }
    if (contact->contact_point_count <= 0) {
        const double relative_x = body_b->velocity_mps.x - body_a->velocity_mps.x;
        const double relative_y = body_b->velocity_mps.y - body_a->velocity_mps.y;
        return relative_x * contact->normal_from_a_to_b.x + relative_y * contact->normal_from_a_to_b.y;
    }

    double min_separation_mps = 0.0;
    for (int point_index = 0; point_index < contact->contact_point_count; ++point_index) {
        const BallCollisionVec2 point = contact->contact_points_m[point_index];
        const BallCollisionVec2 velocity_a = frame_body_velocity_at_point(body_a, point);
        const BallCollisionVec2 velocity_b = frame_body_velocity_at_point(body_b, point);
        const double separation_mps =
            (velocity_b.x - velocity_a.x) * contact->normal_from_a_to_b.x +
            (velocity_b.y - velocity_a.y) * contact->normal_from_a_to_b.y;
        if (point_index == 0 || separation_mps < min_separation_mps) {
            min_separation_mps = separation_mps;
        }
    }
    return min_separation_mps;
}

static int frame_has_proxy_degradation_risk(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->contact_debug.proxy_aabb_contact_count <= 0) {
        return 0;
    }
    if (frame_name_contains(frame, "proxy_aabb") ||
        (frame->expected_source_bucket != NULL && strcmp(frame->expected_source_bucket, "proxy_aabb") == 0)) {
        return 0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (contact->source_detail != NULL &&
            strcmp(contact->source_detail, "proxy_aabb") == 0 &&
            contact->source_kind != NULL &&
            strcmp(contact->source_kind, "body") == 0) {
            return 1;
        }
    }
    return 0;
}

static int frame_has_proxy_control_contact(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame != NULL &&
        frame->contact_debug.proxy_aabb_contact_count > 0 &&
        (frame_name_contains(frame, "proxy_aabb") ||
            (frame->expected_source_bucket != NULL && strcmp(frame->expected_source_bucket, "proxy_aabb") == 0));
}

static int frame_has_proxy_wall_boundary_contact(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame == NULL || frame->contact_debug.proxy_aabb_contact_count <= 0) {
        return 0;
    }
    for (int i = 0; i < frame->contact_debug.contact_count; ++i) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[i];
        if (contact->source_detail != NULL &&
            strcmp(contact->source_detail, "proxy_aabb") == 0 &&
            contact->source_kind != NULL &&
            strcmp(contact->source_kind, "wall") == 0) {
            return 1;
        }
    }
    return 0;
}

static double contact_normal_dot(
    const BallRigidContactWorldDebugContact2D* lhs,
    const BallRigidContactWorldDebugContact2D* rhs) {
    if (lhs == NULL || rhs == NULL) {
        return 0.0;
    }
    return lhs->normal_from_a_to_b.x * rhs->normal_from_a_to_b.x +
        lhs->normal_from_a_to_b.y * rhs->normal_from_a_to_b.y;
}

static int frame_contact_pair_matches(
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    const BallRigidContactWorldDebugContact2D* reference) {
    if (frame == NULL || reference == NULL || frame->contact_debug.contact_count <= 0) {
        return 0;
    }
    const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[0];
    return contact->body_a_id == reference->body_a_id &&
        contact->body_b_id == reference->body_b_id &&
        contact->source_detail != NULL &&
        reference->source_detail != NULL &&
        strcmp(contact->source_detail, reference->source_detail) == 0 &&
        contact->contact_point_count == reference->contact_point_count;
}

static int contact_pair_matches_contact(
    const BallRigidContactWorldDebugContact2D* contact,
    const BallRigidContactWorldDebugContact2D* reference) {
    return contact != NULL &&
        reference != NULL &&
        contact->body_a_id == reference->body_a_id &&
        contact->body_b_id == reference->body_b_id &&
        contact->source_detail != NULL &&
        reference->source_detail != NULL &&
        strcmp(contact->source_detail, reference->source_detail) == 0 &&
        contact->contact_point_count == reference->contact_point_count;
}

static int frame_angular_response_missing(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_is_angular_fidelity_candidate(frame) &&
        frame->temporal_response_applied &&
        frame_contact_angular_response_abs_radps(audit, frame) <= 0.000001;
}

static int frame_has_post_solve_closing_velocity(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_is_angular_fidelity_candidate(frame) &&
        frame->temporal_response_applied &&
        frame_contact_angular_response_abs_radps(audit, frame) > 0.000001 &&
        frame_contact_separation_velocity_mps(audit, frame) < 0.0;
}

static int frame_solver_consumption_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame != NULL && frame->solver_velocity_solve_applied;
}

static int frame_solver_consumed_all_contact_points(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (!frame_solver_consumption_candidate(frame)) {
        return 1;
    }
    return frame->solver_velocity_point_count == frame_total_contact_point_count(frame) &&
        frame->solver_velocity_prepared_constraints == frame->solver_velocity_point_count;
}

static int frame_solver_has_normal_impulse_for_closing_contact(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (!frame_solver_consumption_candidate(frame)) {
        return 1;
    }
    return frame->solver_velocity_normal_impulse_points > 0 &&
        frame->total_normal_impulse_kg_mps > 0.0;
}

static int frame_solver_has_nonclosing_output(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (!frame_solver_consumption_candidate(frame)) {
        return 1;
    }
    return frame->solver_velocity_worst_normal_speed_after_mps >= -0.000001;
}

static int frame_friction_sliding_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_solver_consumption_candidate(frame) &&
        frame->solver_velocity_max_abs_tangent_speed_before_mps > 0.010;
}

static double frame_friction_tangent_speed_reduction_mps(
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (!frame_friction_sliding_candidate(frame)) {
        return 0.0;
    }
    return frame->solver_velocity_max_abs_tangent_speed_without_friction_mps -
        frame->solver_velocity_max_abs_tangent_speed_after_mps;
}

static int frame_friction_reduces_slip(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return !frame_friction_sliding_candidate(frame) ||
        frame_friction_tangent_speed_reduction_mps(frame) > 0.000001;
}

static int frame_friction_residual_slip_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_friction_sliding_candidate(frame) &&
        frame->solver_velocity_friction_clamp_count > 0 &&
        frame->solver_velocity_max_abs_tangent_speed_after_mps > 0.050 &&
        !frame_friction_reduces_slip(frame);
}

static int frame_friction_sticky_clamp_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_friction_sliding_candidate(frame) &&
        frame->solver_velocity_friction_clamp_count > 0 &&
        frame->solver_velocity_max_abs_tangent_speed_before_mps > 0.050 &&
        frame->solver_velocity_max_abs_tangent_speed_after_mps < 0.005 &&
        frame->solver_velocity_friction_capacity_utilization >= 0.950;
}

static int frame_friction_static_hold_candidate(const BallRigidRandomSceneContactAuditFrame2D* frame) {
    return frame_friction_sliding_candidate(frame) &&
        frame->solver_velocity_friction_clamp_count > 0 &&
        frame->solver_velocity_max_abs_tangent_speed_before_mps > 0.050 &&
        frame->solver_velocity_max_abs_tangent_speed_after_mps < 0.005 &&
        frame->solver_velocity_friction_capacity_utilization < 0.950;
}

static const char* frame_contact_fidelity_quality_flags(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame) {
    if (frame_angular_response_missing(audit, frame)) {
        return "angular_response_missing";
    }
    if (frame_has_post_solve_closing_velocity(audit, frame)) {
        return "post_solve_closing_velocity";
    }
    if (frame_has_proxy_degradation_risk(frame)) {
        return "proxy_contact_degradation";
    }
    if (frame_has_proxy_control_contact(frame)) {
        return "proxy_contact_control";
    }
    if (frame_has_proxy_wall_boundary_contact(frame)) {
        return "proxy_wall_boundary";
    }
    if (!frame_solver_consumed_all_contact_points(frame)) {
        return "solver_point_consumption_mismatch";
    }
    if (!frame_solver_has_normal_impulse_for_closing_contact(frame)) {
        return "solver_normal_impulse_missing";
    }
    if (frame_is_dynamic_stack_quality_track(frame)) {
        if (frame->contact_debug.contact_count != 2) {
            return "dynamic_stack_support_contact_mismatch";
        }
        if (frame->solver_velocity_normal_impulse_points < frame_total_contact_point_count(frame)) {
            return "dynamic_stack_normal_impulse_missing";
        }
        if (!frame_solver_has_nonclosing_output(frame)) {
            return "dynamic_stack_post_solve_closing";
        }
        return "dynamic_stack_candidate";
    }
    if (frame_runtime_stack_support_contact_count(audit, frame) > 0) {
        if (!frame_solver_consumed_all_contact_points(frame)) {
            return "runtime_stack_solver_point_consumption_mismatch";
        }
        if (!frame_solver_has_normal_impulse_for_closing_contact(frame)) {
            return "runtime_stack_normal_impulse_missing";
        }
        if (!frame_solver_has_nonclosing_output(frame)) {
            return "runtime_stack_post_solve_closing";
        }
        if (!frame->temporal_same_frame_response) {
            return "runtime_stack_same_frame_response_missing";
        }
        if (frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame) > 0.750) {
            return "runtime_stack_jitter";
        }
        if (audit_is_runtime_stack_drift_stress(audit) &&
            frame_runtime_stack_max_lateral_drift_m(audit, frame) > 0.050 &&
            frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame) <= 0.050) {
            return "runtime_stack_drift_low_response";
        }
        if (audit_is_runtime_stack_tilt_breakaway(audit) &&
            frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0 &&
            frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame) <= 0.050) {
            return "runtime_stack_tilt_breakaway_low_response";
        }
        if (audit_is_runtime_stack_tilt_breakaway(audit) &&
            frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.050) {
            return "runtime_stack_tilt_breakaway_candidate";
        }
        if (audit_is_runtime_stack_topple_followthrough(audit) &&
            frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0 &&
            frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame) <= 0.050) {
            return "runtime_stack_topple_false_hover";
        }
        if (audit_is_runtime_stack_topple_followthrough(audit) &&
            frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0) {
            return "runtime_stack_topple_followthrough_candidate";
        }
        return "runtime_stack_candidate";
    }
    if (!frame_solver_has_nonclosing_output(frame)) {
        return "solver_post_solve_closing";
    }
    if (frame_friction_residual_slip_candidate(frame)) {
        return "friction_residual_slip";
    }
    if (frame_friction_sticky_clamp_candidate(frame)) {
        return "friction_sticky_clamp_candidate";
    }
    if (frame_friction_static_hold_candidate(frame)) {
        return "friction_static_hold";
    }
    if (frame_is_contact_persistence_candidate(frame)) {
        return "persistence_candidate";
    }
    return "none";
}

static int write_contact_analysis_json(
    const BallRigidRandomSceneContactAudit2D* audit,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    int frames_with_contacts = 0;
    int frames_with_points = 0;
    int frames_with_normals = 0;
    int source_mismatches = 0;
    int depth_violations = 0;
    int normal_mismatches = 0;
    int point_count_mismatches = 0;
    int marker_missing = 0;
    int proxy_frames = 0;
    int exact_polygon_frames = 0;
    int exact_compound_frames = 0;
    int compound_pending_frames = 0;
    int solver_improved_frames = 0;
    int temporal_contact_generated_frames = 0;
    int temporal_response_applied_frames = 0;
    int temporal_same_frame_response_frames = 0;
    int temporal_late_response_candidates = 0;
    int temporal_response_without_contact_candidates = 0;
    int fidelity_angular_candidate_frames = 0;
    int fidelity_angular_response_missing_frames = 0;
    int fidelity_post_solve_closing_velocity_frames = 0;
    int fidelity_proxy_degradation_frames = 0;
    int fidelity_proxy_control_frames = 0;
    int fidelity_proxy_wall_boundary_frames = 0;
    int fidelity_contact_persistence_candidate_frames = 0;
    int fidelity_manifold_quality_frames = 0;
    int fidelity_manifold_expected_two_point_frames = 0;
    int fidelity_manifold_observed_two_point_frames = 0;
    int fidelity_manifold_point_count_mismatch_frames = 0;
    int fidelity_manifold_one_point_feature_frames = 0;
    int fidelity_manifold_max_point_count = 0;
    int fidelity_solver_consumption_candidate_frames = 0;
    int fidelity_solver_consumption_one_point_frames = 0;
    int fidelity_solver_consumption_two_point_frames = 0;
    int fidelity_solver_consumption_point_coverage_mismatch_frames = 0;
    int fidelity_solver_consumption_normal_impulse_missing_frames = 0;
    int fidelity_solver_consumption_post_solve_closing_frames = 0;
    int fidelity_solver_consumption_angular_changed_frames = 0;
    int fidelity_solver_consumption_tangent_impulse_frames = 0;
    int fidelity_solver_consumption_friction_clamp_frames = 0;
    double fidelity_solver_consumption_total_normal_impulse_kg_mps = 0.0;
    double fidelity_solver_consumption_total_abs_tangent_impulse_kg_mps = 0.0;
    double fidelity_solver_consumption_worst_normal_speed_after_mps = 0.0;
    double fidelity_solver_consumption_max_abs_tangent_speed_after_mps = 0.0;
    int fidelity_friction_sliding_candidate_frames = 0;
    int fidelity_friction_slip_reduced_frames = 0;
    int fidelity_friction_residual_slip_frames = 0;
    int fidelity_friction_sticky_clamp_candidate_frames = 0;
    int fidelity_friction_static_hold_frames = 0;
    int fidelity_friction_unclamped_reduction_frames = 0;
    int fidelity_friction_clamped_reduction_frames = 0;
    double fidelity_friction_max_tangent_speed_before_mps = 0.0;
    double fidelity_friction_max_tangent_speed_without_friction_mps = 0.0;
    double fidelity_friction_max_tangent_speed_after_mps = 0.0;
    double fidelity_friction_max_capacity_utilization = 0.0;
    double fidelity_friction_total_tangent_speed_reduction_mps = 0.0;
    int fidelity_persistence_track_frames = 0;
    int fidelity_persistence_longest_streak_frames = 0;
    int fidelity_persistence_flicker_frames = 0;
    int fidelity_persistence_source_switches = 0;
    int fidelity_persistence_point_count_switches = 0;
    double fidelity_persistence_min_normal_dot = 1.0;
    double fidelity_persistence_max_depth_drift_m = 0.0;
    int fidelity_stack_resting_track_frames = 0;
    int fidelity_stack_resting_longest_streak_frames = 0;
    int fidelity_stack_resting_flicker_frames = 0;
    int fidelity_stack_resting_source_switches = 0;
    int fidelity_stack_resting_point_count_switches = 0;
    int fidelity_stack_resting_correction_residue_frames = 0;
    double fidelity_stack_resting_min_normal_dot = 1.0;
    double fidelity_stack_resting_max_depth_drift_m = 0.0;
    double fidelity_stack_resting_max_overlap_m = 0.0;
    double fidelity_stack_resting_max_tuned_depth_after_m = 0.0;
    int fidelity_dynamic_stack_track_frames = 0;
    int fidelity_dynamic_stack_expected_support_contacts = 0;
    int fidelity_dynamic_stack_observed_support_contacts = 0;
    int fidelity_dynamic_stack_support_contact_mismatch_frames = 0;
    int fidelity_dynamic_stack_solver_point_coverage_mismatch_frames = 0;
    int fidelity_dynamic_stack_normal_impulse_missing_frames = 0;
    int fidelity_dynamic_stack_post_solve_closing_frames = 0;
    int fidelity_dynamic_stack_correction_residue_frames = 0;
    int fidelity_dynamic_stack_jitter_frames = 0;
    double fidelity_dynamic_stack_max_overlap_m = 0.0;
    double fidelity_dynamic_stack_max_tuned_depth_after_m = 0.0;
    double fidelity_dynamic_stack_max_abs_angular_velocity_after_radps = 0.0;
    double fidelity_dynamic_stack_max_downward_speed_after_mps = 0.0;
    double fidelity_dynamic_stack_max_lateral_drift_m = 0.0;
    int fidelity_runtime_stack_candidate_frames = 0;
    int fidelity_runtime_stack_support_contacts = 0;
    int fidelity_runtime_stack_support_points = 0;
    int fidelity_runtime_stack_solver_point_coverage_mismatch_frames = 0;
    int fidelity_runtime_stack_normal_impulse_missing_frames = 0;
    int fidelity_runtime_stack_post_solve_closing_frames = 0;
    int fidelity_runtime_stack_same_frame_response_missing_frames = 0;
    int fidelity_runtime_stack_correction_residue_frames = 0;
    int fidelity_runtime_stack_jitter_frames = 0;
    double fidelity_runtime_stack_max_overlap_m = 0.0;
    double fidelity_runtime_stack_max_downward_speed_after_mps = 0.0;
    double fidelity_runtime_stack_max_abs_angular_velocity_after_radps = 0.0;
    int fidelity_runtime_stack_persistence_track_frames = 0;
    int fidelity_runtime_stack_persistence_longest_streak_frames = 0;
    int fidelity_runtime_stack_persistence_current_streak_frames = 0;
    int fidelity_runtime_stack_persistence_flicker_frames = 0;
    int fidelity_runtime_stack_persistence_source_switches = 0;
    int fidelity_runtime_stack_persistence_point_count_switches = 0;
    double fidelity_runtime_stack_persistence_min_normal_dot = 1.0;
    double fidelity_runtime_stack_persistence_max_depth_drift_m = 0.0;
    double fidelity_runtime_stack_persistence_max_lateral_drift_m = 0.0;
    int fidelity_runtime_stack_drift_stress_candidate_frames = 0;
    int fidelity_runtime_stack_drift_stress_high_lateral_drift_frames = 0;
    int fidelity_runtime_stack_drift_stress_low_angular_response_frames = 0;
    int fidelity_runtime_stack_drift_stress_post_solve_closing_frames = 0;
    int fidelity_runtime_stack_drift_stress_correction_residue_frames = 0;
    double fidelity_runtime_stack_drift_stress_max_lateral_drift_m = 0.0;
    double fidelity_runtime_stack_drift_stress_max_abs_angular_velocity_after_radps = 0.0;
    double fidelity_runtime_stack_drift_stress_max_downward_speed_after_mps = 0.0;
    int fidelity_runtime_stack_tilt_breakaway_candidate_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_near_edge_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_breakaway_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_one_point_support_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_low_angular_response_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_post_solve_closing_frames = 0;
    int fidelity_runtime_stack_tilt_breakaway_correction_residue_frames = 0;
    double fidelity_runtime_stack_tilt_breakaway_max_lateral_drift_m = 0.0;
    double fidelity_runtime_stack_tilt_breakaway_min_support_margin_m = 0.0;
    int fidelity_runtime_stack_tilt_breakaway_has_support_margin = 0;
    double fidelity_runtime_stack_tilt_breakaway_max_abs_tilt_angle_rad = 0.0;
    double fidelity_runtime_stack_tilt_breakaway_max_abs_relative_tilt_rad = 0.0;
    double fidelity_runtime_stack_tilt_breakaway_max_abs_angular_velocity_after_radps = 0.0;
    double fidelity_runtime_stack_tilt_breakaway_max_downward_speed_after_mps = 0.0;
    int fidelity_runtime_stack_topple_followthrough_candidate_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_breakaway_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_persistent_support_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_one_point_support_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_rotation_progress_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_stalled_rotation_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_false_hover_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_post_solve_closing_frames = 0;
    int fidelity_runtime_stack_topple_followthrough_correction_residue_frames = 0;
    double fidelity_runtime_stack_topple_followthrough_max_lateral_drift_m = 0.0;
    double fidelity_runtime_stack_topple_followthrough_min_support_margin_m = 0.0;
    int fidelity_runtime_stack_topple_followthrough_has_support_margin = 0;
    double fidelity_runtime_stack_topple_followthrough_initial_relative_tilt_rad = 0.0;
    double fidelity_runtime_stack_topple_followthrough_final_relative_tilt_rad = 0.0;
    double fidelity_runtime_stack_topple_followthrough_max_relative_tilt_delta_rad = 0.0;
    double fidelity_runtime_stack_topple_followthrough_max_abs_relative_tilt_rad = 0.0;
    double fidelity_runtime_stack_topple_followthrough_max_abs_angular_velocity_after_radps = 0.0;
    double fidelity_runtime_stack_topple_followthrough_min_support_separation_velocity_after_mps = 0.0;
    int fidelity_runtime_stack_topple_followthrough_has_support_separation = 0;
    const BallRigidContactWorldDebugContact2D* runtime_stack_reference_contact = NULL;
    const BallRigidContactWorldDebugContact2D* runtime_stack_previous_contact = NULL;
    double runtime_stack_reference_depth_m = 0.0;
    double solver_total_depth_improvement_m = 0.0;
    double solver_max_tuned_depth_after_m = 0.0;
    const BallRigidContactWorldDebugContact2D* persistence_reference_contact = NULL;
    double persistence_reference_depth_m = 0.0;
    int persistence_current_streak_frames = 0;
    const BallRigidContactWorldDebugContact2D* stack_reference_contact = NULL;
    double stack_reference_depth_m = 0.0;
    int stack_current_streak_frames = 0;
    const int runtime_stack_drift_stress_profile = audit_is_runtime_stack_drift_stress(audit);
    const int runtime_stack_tilt_breakaway_profile = audit_is_runtime_stack_tilt_breakaway(audit);
    const int runtime_stack_topple_followthrough_profile =
        audit_is_runtime_stack_topple_followthrough(audit);
    int runtime_stack_topple_has_previous_breakaway_tilt = 0;
    double runtime_stack_topple_previous_breakaway_tilt_rad = 0.0;

    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        int has_points = 0;
        int has_normal = 0;
        if (frame->contact_debug.contact_count > 0) {
            ++frames_with_contacts;
        }
        for (int c = 0; c < frame->contact_debug.contact_count; ++c) {
            const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[c];
            if (contact->contact_point_count > 0) {
                has_points = 1;
            }
            if (contact_normal_length(contact) > 0.5) {
                has_normal = 1;
            }
        }
        if (has_points) {
            ++frames_with_points;
        }
        if (has_normal) {
            ++frames_with_normals;
        }
        if (frame->contact_debug.contact_count <= 0 || !has_points || !has_normal) {
            ++marker_missing;
        }
        if (!frame_has_expected_source(frame)) {
            ++source_mismatches;
        }
        if (!frame_depth_within_limit(frame)) {
            ++depth_violations;
        }
        if (!frame_expected_normal_matches(frame)) {
            ++normal_mismatches;
        }
        if (!frame_contact_point_count_within_expected(frame)) {
            ++point_count_mismatches;
        }
        if (frame->expected_min_contact_points > 0 && frame->expected_max_contact_points > 0) {
            const int point_count = frame_primary_contact_point_count(frame);
            ++fidelity_manifold_quality_frames;
            if (frame_expects_two_point_manifold(frame)) {
                ++fidelity_manifold_expected_two_point_frames;
            }
            if (point_count >= 2) {
                ++fidelity_manifold_observed_two_point_frames;
            }
            if (!frame_contact_point_count_within_expected(frame)) {
                ++fidelity_manifold_point_count_mismatch_frames;
            }
            if (point_count == 1 && frame->expected_max_contact_points == 1) {
                ++fidelity_manifold_one_point_feature_frames;
            }
            if (point_count > fidelity_manifold_max_point_count) {
                fidelity_manifold_max_point_count = point_count;
            }
        }
        if (frame->contact_debug.proxy_aabb_contact_count > 0) {
            ++proxy_frames;
        }
        if (frame->contact_debug.exact_polygon_contact_count > 0) {
            ++exact_polygon_frames;
        }
        if (frame->contact_debug.exact_compound_contact_count > 0) {
            ++exact_compound_frames;
        }
        if (frame->contact_debug.compound_pending_contact_count > 0) {
            ++compound_pending_frames;
        }
        if (frame->solver_depth_improvement_m > 0.0) {
            ++solver_improved_frames;
            solver_total_depth_improvement_m += frame->solver_depth_improvement_m;
        }
        if (frame->solver_tuned_max_depth_after_m > solver_max_tuned_depth_after_m) {
            solver_max_tuned_depth_after_m = frame->solver_tuned_max_depth_after_m;
        }
        if (frame_solver_consumption_candidate(frame)) {
            ++fidelity_solver_consumption_candidate_frames;
            if (frame->solver_velocity_point_count == 1) {
                ++fidelity_solver_consumption_one_point_frames;
            }
            if (frame->solver_velocity_point_count >= 2) {
                ++fidelity_solver_consumption_two_point_frames;
            }
            if (!frame_solver_consumed_all_contact_points(frame)) {
                ++fidelity_solver_consumption_point_coverage_mismatch_frames;
            }
            if (!frame_solver_has_normal_impulse_for_closing_contact(frame)) {
                ++fidelity_solver_consumption_normal_impulse_missing_frames;
            }
            if (!frame_solver_has_nonclosing_output(frame)) {
                ++fidelity_solver_consumption_post_solve_closing_frames;
            }
            if (frame->solver_velocity_angular_changed_bodies > 0) {
                ++fidelity_solver_consumption_angular_changed_frames;
            }
            if (frame->solver_velocity_tangent_impulse_points > 0) {
                ++fidelity_solver_consumption_tangent_impulse_frames;
            }
            if (frame->solver_velocity_friction_clamp_count > 0) {
                ++fidelity_solver_consumption_friction_clamp_frames;
            }
            fidelity_solver_consumption_total_normal_impulse_kg_mps += frame->total_normal_impulse_kg_mps;
            fidelity_solver_consumption_total_abs_tangent_impulse_kg_mps +=
                frame->solver_velocity_total_abs_tangent_impulse_kg_mps;
            if (frame->solver_velocity_worst_normal_speed_after_mps <
                fidelity_solver_consumption_worst_normal_speed_after_mps) {
                fidelity_solver_consumption_worst_normal_speed_after_mps =
                    frame->solver_velocity_worst_normal_speed_after_mps;
            }
            if (frame->solver_velocity_max_abs_tangent_speed_after_mps >
                fidelity_solver_consumption_max_abs_tangent_speed_after_mps) {
                fidelity_solver_consumption_max_abs_tangent_speed_after_mps =
                    frame->solver_velocity_max_abs_tangent_speed_after_mps;
            }
        }
        if (frame_friction_sliding_candidate(frame)) {
            ++fidelity_friction_sliding_candidate_frames;
            if (frame_friction_reduces_slip(frame)) {
                ++fidelity_friction_slip_reduced_frames;
                if (frame->solver_velocity_friction_clamp_count > 0) {
                    ++fidelity_friction_clamped_reduction_frames;
                } else {
                    ++fidelity_friction_unclamped_reduction_frames;
                }
            }
            if (frame_friction_residual_slip_candidate(frame)) {
                ++fidelity_friction_residual_slip_frames;
            }
            if (frame_friction_sticky_clamp_candidate(frame)) {
                ++fidelity_friction_sticky_clamp_candidate_frames;
            }
            if (frame_friction_static_hold_candidate(frame)) {
                ++fidelity_friction_static_hold_frames;
            }
            if (frame->solver_velocity_max_abs_tangent_speed_before_mps >
                fidelity_friction_max_tangent_speed_before_mps) {
                fidelity_friction_max_tangent_speed_before_mps =
                    frame->solver_velocity_max_abs_tangent_speed_before_mps;
            }
            if (frame->solver_velocity_max_abs_tangent_speed_without_friction_mps >
                fidelity_friction_max_tangent_speed_without_friction_mps) {
                fidelity_friction_max_tangent_speed_without_friction_mps =
                    frame->solver_velocity_max_abs_tangent_speed_without_friction_mps;
            }
            if (frame->solver_velocity_max_abs_tangent_speed_after_mps >
                fidelity_friction_max_tangent_speed_after_mps) {
                fidelity_friction_max_tangent_speed_after_mps =
                    frame->solver_velocity_max_abs_tangent_speed_after_mps;
            }
            if (frame->solver_velocity_friction_capacity_utilization >
                fidelity_friction_max_capacity_utilization) {
                fidelity_friction_max_capacity_utilization =
                    frame->solver_velocity_friction_capacity_utilization;
            }
            fidelity_friction_total_tangent_speed_reduction_mps +=
                frame_friction_tangent_speed_reduction_mps(frame);
        }
        if (frame->temporal_contact_generated) {
            ++temporal_contact_generated_frames;
        }
        if (frame->temporal_response_applied) {
            ++temporal_response_applied_frames;
        }
        if (frame->temporal_same_frame_response) {
            ++temporal_same_frame_response_frames;
        }
        if (frame->temporal_late_response_candidate) {
            ++temporal_late_response_candidates;
        }
        if (frame->temporal_response_without_contact_candidate) {
            ++temporal_response_without_contact_candidates;
        }
        if (frame_is_angular_fidelity_candidate(frame)) {
            ++fidelity_angular_candidate_frames;
        }
        if (frame_angular_response_missing(audit, frame)) {
            ++fidelity_angular_response_missing_frames;
        }
        if (frame_has_post_solve_closing_velocity(audit, frame)) {
            ++fidelity_post_solve_closing_velocity_frames;
        }
        if (frame_has_proxy_degradation_risk(frame)) {
            ++fidelity_proxy_degradation_frames;
        }
        if (frame_has_proxy_control_contact(frame)) {
            ++fidelity_proxy_control_frames;
        }
        if (frame_has_proxy_wall_boundary_contact(frame)) {
            ++fidelity_proxy_wall_boundary_frames;
        }
        if (frame_is_contact_persistence_candidate(frame)) {
            ++fidelity_contact_persistence_candidate_frames;
        }
        if (frame_is_resting_support_persistence_track(frame)) {
            ++fidelity_persistence_track_frames;
            if (frame->contact_debug.contact_count <= 0) {
                persistence_current_streak_frames = 0;
                ++fidelity_persistence_flicker_frames;
            } else {
                const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[0];
                if (persistence_reference_contact == NULL) {
                    persistence_reference_contact = contact;
                    persistence_reference_depth_m = contact->penetration_depth_m;
                    persistence_current_streak_frames = 1;
                } else if (frame_contact_pair_matches(frame, persistence_reference_contact)) {
                    ++persistence_current_streak_frames;
                    const double normal_dot = contact_normal_dot(contact, persistence_reference_contact);
                    if (normal_dot < fidelity_persistence_min_normal_dot) {
                        fidelity_persistence_min_normal_dot = normal_dot;
                    }
                    const double depth_drift_m = fabs(contact->penetration_depth_m - persistence_reference_depth_m);
                    if (depth_drift_m > fidelity_persistence_max_depth_drift_m) {
                        fidelity_persistence_max_depth_drift_m = depth_drift_m;
                    }
                } else {
                    persistence_current_streak_frames = 1;
                    ++fidelity_persistence_flicker_frames;
                    if (contact->source_detail == NULL ||
                        persistence_reference_contact->source_detail == NULL ||
                        strcmp(contact->source_detail, persistence_reference_contact->source_detail) != 0) {
                        ++fidelity_persistence_source_switches;
                    }
                    if (contact->contact_point_count != persistence_reference_contact->contact_point_count) {
                        ++fidelity_persistence_point_count_switches;
                    }
                }
                if (persistence_current_streak_frames > fidelity_persistence_longest_streak_frames) {
                    fidelity_persistence_longest_streak_frames = persistence_current_streak_frames;
                }
            }
        }
        if (frame_is_stack_resting_quality_track(frame)) {
            ++fidelity_stack_resting_track_frames;
            if (frame->max_overlap_m > fidelity_stack_resting_max_overlap_m) {
                fidelity_stack_resting_max_overlap_m = frame->max_overlap_m;
            }
            if (frame->solver_tuned_max_depth_after_m > fidelity_stack_resting_max_tuned_depth_after_m) {
                fidelity_stack_resting_max_tuned_depth_after_m = frame->solver_tuned_max_depth_after_m;
            }
            if (frame->solver_tuned_max_depth_after_m > 0.000501) {
                ++fidelity_stack_resting_correction_residue_frames;
            }
            if (frame->contact_debug.contact_count <= 0) {
                stack_current_streak_frames = 0;
                ++fidelity_stack_resting_flicker_frames;
            } else {
                const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[0];
                if (stack_reference_contact == NULL) {
                    stack_reference_contact = contact;
                    stack_reference_depth_m = contact->penetration_depth_m;
                    stack_current_streak_frames = 1;
                } else if (frame_contact_pair_matches(frame, stack_reference_contact)) {
                    ++stack_current_streak_frames;
                    const double normal_dot = contact_normal_dot(contact, stack_reference_contact);
                    if (normal_dot < fidelity_stack_resting_min_normal_dot) {
                        fidelity_stack_resting_min_normal_dot = normal_dot;
                    }
                    const double depth_drift_m = fabs(contact->penetration_depth_m - stack_reference_depth_m);
                    if (depth_drift_m > fidelity_stack_resting_max_depth_drift_m) {
                        fidelity_stack_resting_max_depth_drift_m = depth_drift_m;
                    }
                } else {
                    stack_current_streak_frames = 1;
                    ++fidelity_stack_resting_flicker_frames;
                    if (contact->source_detail == NULL ||
                        stack_reference_contact->source_detail == NULL ||
                        strcmp(contact->source_detail, stack_reference_contact->source_detail) != 0) {
                        ++fidelity_stack_resting_source_switches;
                    }
                    if (contact->contact_point_count != stack_reference_contact->contact_point_count) {
                        ++fidelity_stack_resting_point_count_switches;
                    }
                }
                if (stack_current_streak_frames > fidelity_stack_resting_longest_streak_frames) {
                    fidelity_stack_resting_longest_streak_frames = stack_current_streak_frames;
                }
            }
        }
        if (frame_is_dynamic_stack_quality_track(frame)) {
            ++fidelity_dynamic_stack_track_frames;
            fidelity_dynamic_stack_expected_support_contacts += 2;
            fidelity_dynamic_stack_observed_support_contacts += frame->contact_debug.contact_count;
            if (frame->contact_debug.contact_count != 2) {
                ++fidelity_dynamic_stack_support_contact_mismatch_frames;
            }
            if (!frame_solver_consumed_all_contact_points(frame)) {
                ++fidelity_dynamic_stack_solver_point_coverage_mismatch_frames;
            }
            if (frame->solver_velocity_normal_impulse_points < frame_total_contact_point_count(frame)) {
                ++fidelity_dynamic_stack_normal_impulse_missing_frames;
            }
            if (!frame_solver_has_nonclosing_output(frame)) {
                ++fidelity_dynamic_stack_post_solve_closing_frames;
            }
            if (frame->solver_tuned_max_depth_after_m > 0.000501) {
                ++fidelity_dynamic_stack_correction_residue_frames;
            }
            if (frame->max_overlap_m > fidelity_dynamic_stack_max_overlap_m) {
                fidelity_dynamic_stack_max_overlap_m = frame->max_overlap_m;
            }
            if (frame->solver_tuned_max_depth_after_m > fidelity_dynamic_stack_max_tuned_depth_after_m) {
                fidelity_dynamic_stack_max_tuned_depth_after_m = frame->solver_tuned_max_depth_after_m;
            }
            const double dynamic_stack_angular_after_radps =
                frame_contact_angular_response_abs_radps(audit, frame);
            if (dynamic_stack_angular_after_radps >
                fidelity_dynamic_stack_max_abs_angular_velocity_after_radps) {
                fidelity_dynamic_stack_max_abs_angular_velocity_after_radps =
                    dynamic_stack_angular_after_radps;
            }
            if (dynamic_stack_angular_after_radps > 0.050) {
                ++fidelity_dynamic_stack_jitter_frames;
            }
            const double downward_speed_after_mps =
                frame_dynamic_stack_max_downward_speed_after_mps(audit, frame);
            if (downward_speed_after_mps > fidelity_dynamic_stack_max_downward_speed_after_mps) {
                fidelity_dynamic_stack_max_downward_speed_after_mps = downward_speed_after_mps;
            }
            const double lateral_drift_m = frame_dynamic_stack_lateral_drift_m(frame);
            if (lateral_drift_m > fidelity_dynamic_stack_max_lateral_drift_m) {
                fidelity_dynamic_stack_max_lateral_drift_m = lateral_drift_m;
            }
        }
        const int runtime_stack_support_contacts =
            frame_runtime_stack_support_contact_count(audit, frame);
        if (runtime_stack_support_contacts > 0) {
            ++fidelity_runtime_stack_candidate_frames;
            fidelity_runtime_stack_support_contacts += runtime_stack_support_contacts;
            fidelity_runtime_stack_support_points += frame_runtime_stack_support_point_count(audit, frame);
            ++fidelity_runtime_stack_persistence_track_frames;
            const BallRigidContactWorldDebugContact2D* runtime_stack_contact =
                frame_first_runtime_stack_support_contact(audit, frame);
            if (runtime_stack_contact == NULL) {
                fidelity_runtime_stack_persistence_current_streak_frames = 0;
                ++fidelity_runtime_stack_persistence_flicker_frames;
            } else {
                if (runtime_stack_reference_contact == NULL) {
                    runtime_stack_reference_contact = runtime_stack_contact;
                    runtime_stack_reference_depth_m = runtime_stack_contact->penetration_depth_m;
                    fidelity_runtime_stack_persistence_current_streak_frames = 1;
                } else if (contact_pair_matches_contact(runtime_stack_contact, runtime_stack_reference_contact)) {
                    ++fidelity_runtime_stack_persistence_current_streak_frames;
                    const double normal_dot = contact_normal_dot(
                        runtime_stack_contact,
                        runtime_stack_reference_contact);
                    if (normal_dot < fidelity_runtime_stack_persistence_min_normal_dot) {
                        fidelity_runtime_stack_persistence_min_normal_dot = normal_dot;
                    }
                    const double depth_drift_m =
                        fabs(runtime_stack_contact->penetration_depth_m - runtime_stack_reference_depth_m);
                    if (depth_drift_m > fidelity_runtime_stack_persistence_max_depth_drift_m) {
                        fidelity_runtime_stack_persistence_max_depth_drift_m = depth_drift_m;
                    }
                } else {
                    fidelity_runtime_stack_persistence_current_streak_frames = 1;
                    ++fidelity_runtime_stack_persistence_flicker_frames;
                }
                if (runtime_stack_previous_contact != NULL) {
                    if (runtime_stack_contact->source_detail == NULL ||
                        runtime_stack_previous_contact->source_detail == NULL ||
                        strcmp(runtime_stack_contact->source_detail, runtime_stack_previous_contact->source_detail) != 0) {
                        ++fidelity_runtime_stack_persistence_source_switches;
                    }
                    if (runtime_stack_contact->contact_point_count !=
                        runtime_stack_previous_contact->contact_point_count) {
                        ++fidelity_runtime_stack_persistence_point_count_switches;
                    }
                }
                runtime_stack_previous_contact = runtime_stack_contact;
                if (fidelity_runtime_stack_persistence_current_streak_frames >
                    fidelity_runtime_stack_persistence_longest_streak_frames) {
                    fidelity_runtime_stack_persistence_longest_streak_frames =
                        fidelity_runtime_stack_persistence_current_streak_frames;
                }
            }
            const double runtime_stack_lateral_drift_m =
                frame_runtime_stack_max_lateral_drift_m(audit, frame);
            if (runtime_stack_lateral_drift_m > fidelity_runtime_stack_persistence_max_lateral_drift_m) {
                fidelity_runtime_stack_persistence_max_lateral_drift_m = runtime_stack_lateral_drift_m;
            }
            if (!frame_solver_consumed_all_contact_points(frame)) {
                ++fidelity_runtime_stack_solver_point_coverage_mismatch_frames;
            }
            if (!frame_solver_has_normal_impulse_for_closing_contact(frame)) {
                ++fidelity_runtime_stack_normal_impulse_missing_frames;
            }
            if (!frame_solver_has_nonclosing_output(frame)) {
                ++fidelity_runtime_stack_post_solve_closing_frames;
            }
            if (!frame->temporal_same_frame_response) {
                ++fidelity_runtime_stack_same_frame_response_missing_frames;
            }
            if (frame_runtime_stack_correction_residue_depth_m(frame) > 0.050) {
                ++fidelity_runtime_stack_correction_residue_frames;
            }
            const double runtime_stack_angular_after_radps =
                frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame);
            if (runtime_stack_angular_after_radps >
                fidelity_runtime_stack_max_abs_angular_velocity_after_radps) {
                fidelity_runtime_stack_max_abs_angular_velocity_after_radps =
                    runtime_stack_angular_after_radps;
            }
            if (runtime_stack_angular_after_radps > 0.750) {
                ++fidelity_runtime_stack_jitter_frames;
            }
            const double runtime_stack_downward_speed_mps =
                frame_runtime_stack_max_downward_speed_after_mps(audit, frame);
            if (runtime_stack_downward_speed_mps > fidelity_runtime_stack_max_downward_speed_after_mps) {
                fidelity_runtime_stack_max_downward_speed_after_mps = runtime_stack_downward_speed_mps;
            }
            if (runtime_stack_drift_stress_profile) {
                ++fidelity_runtime_stack_drift_stress_candidate_frames;
                if (runtime_stack_lateral_drift_m >
                    fidelity_runtime_stack_drift_stress_max_lateral_drift_m) {
                    fidelity_runtime_stack_drift_stress_max_lateral_drift_m =
                        runtime_stack_lateral_drift_m;
                }
                if (runtime_stack_angular_after_radps >
                    fidelity_runtime_stack_drift_stress_max_abs_angular_velocity_after_radps) {
                    fidelity_runtime_stack_drift_stress_max_abs_angular_velocity_after_radps =
                        runtime_stack_angular_after_radps;
                }
                if (runtime_stack_downward_speed_mps >
                    fidelity_runtime_stack_drift_stress_max_downward_speed_after_mps) {
                    fidelity_runtime_stack_drift_stress_max_downward_speed_after_mps =
                        runtime_stack_downward_speed_mps;
                }
                if (runtime_stack_lateral_drift_m > 0.050) {
                    ++fidelity_runtime_stack_drift_stress_high_lateral_drift_frames;
                    if (runtime_stack_angular_after_radps <= 0.050) {
                        ++fidelity_runtime_stack_drift_stress_low_angular_response_frames;
                    }
                }
                if (!frame_solver_has_nonclosing_output(frame)) {
                    ++fidelity_runtime_stack_drift_stress_post_solve_closing_frames;
                }
                if (frame_runtime_stack_correction_residue_depth_m(frame) > 0.050) {
                    ++fidelity_runtime_stack_drift_stress_correction_residue_frames;
                }
            }
            if (runtime_stack_tilt_breakaway_profile) {
                const double runtime_stack_support_margin_m =
                    frame_runtime_stack_min_support_margin_m(audit, frame);
                const double runtime_stack_abs_tilt_angle_rad =
                    frame_runtime_stack_max_abs_tilt_angle_rad(audit, frame);
                const double runtime_stack_abs_relative_tilt_rad =
                    frame_runtime_stack_max_abs_relative_tilt_rad(audit, frame);
                ++fidelity_runtime_stack_tilt_breakaway_candidate_frames;
                if (runtime_stack_lateral_drift_m >
                    fidelity_runtime_stack_tilt_breakaway_max_lateral_drift_m) {
                    fidelity_runtime_stack_tilt_breakaway_max_lateral_drift_m =
                        runtime_stack_lateral_drift_m;
                }
                if (!fidelity_runtime_stack_tilt_breakaway_has_support_margin ||
                    runtime_stack_support_margin_m <
                        fidelity_runtime_stack_tilt_breakaway_min_support_margin_m) {
                    fidelity_runtime_stack_tilt_breakaway_min_support_margin_m =
                        runtime_stack_support_margin_m;
                    fidelity_runtime_stack_tilt_breakaway_has_support_margin = 1;
                }
                if (runtime_stack_abs_tilt_angle_rad >
                    fidelity_runtime_stack_tilt_breakaway_max_abs_tilt_angle_rad) {
                    fidelity_runtime_stack_tilt_breakaway_max_abs_tilt_angle_rad =
                        runtime_stack_abs_tilt_angle_rad;
                }
                if (runtime_stack_abs_relative_tilt_rad >
                    fidelity_runtime_stack_tilt_breakaway_max_abs_relative_tilt_rad) {
                    fidelity_runtime_stack_tilt_breakaway_max_abs_relative_tilt_rad =
                        runtime_stack_abs_relative_tilt_rad;
                }
                if (runtime_stack_angular_after_radps >
                    fidelity_runtime_stack_tilt_breakaway_max_abs_angular_velocity_after_radps) {
                    fidelity_runtime_stack_tilt_breakaway_max_abs_angular_velocity_after_radps =
                        runtime_stack_angular_after_radps;
                }
                if (runtime_stack_downward_speed_mps >
                    fidelity_runtime_stack_tilt_breakaway_max_downward_speed_after_mps) {
                    fidelity_runtime_stack_tilt_breakaway_max_downward_speed_after_mps =
                        runtime_stack_downward_speed_mps;
                }
                if (runtime_stack_support_margin_m <= 0.050) {
                    ++fidelity_runtime_stack_tilt_breakaway_near_edge_frames;
                }
                if (runtime_stack_support_margin_m <= 0.0) {
                    ++fidelity_runtime_stack_tilt_breakaway_breakaway_frames;
                    if (runtime_stack_angular_after_radps <= 0.050) {
                        ++fidelity_runtime_stack_tilt_breakaway_low_angular_response_frames;
                    }
                }
                if (frame_runtime_stack_support_point_count(audit, frame) == 1) {
                    ++fidelity_runtime_stack_tilt_breakaway_one_point_support_frames;
                }
                if (!frame_solver_has_nonclosing_output(frame)) {
                    ++fidelity_runtime_stack_tilt_breakaway_post_solve_closing_frames;
                }
                if (frame_runtime_stack_correction_residue_depth_m(frame) > 0.050) {
                    ++fidelity_runtime_stack_tilt_breakaway_correction_residue_frames;
                }
            }
            if (runtime_stack_topple_followthrough_profile) {
                const double runtime_stack_support_margin_m =
                    frame_runtime_stack_min_support_margin_m(audit, frame);
                const double runtime_stack_abs_relative_tilt_rad =
                    frame_runtime_stack_max_abs_relative_tilt_rad(audit, frame);
                const double runtime_stack_support_separation_mps =
                    frame_runtime_stack_min_support_separation_velocity_after_mps(audit, frame);
                const int support_point_count = frame_runtime_stack_support_point_count(audit, frame);
                const int breakaway_frame = runtime_stack_support_margin_m <= 0.0;
                ++fidelity_runtime_stack_topple_followthrough_candidate_frames;
                if (runtime_stack_lateral_drift_m >
                    fidelity_runtime_stack_topple_followthrough_max_lateral_drift_m) {
                    fidelity_runtime_stack_topple_followthrough_max_lateral_drift_m =
                        runtime_stack_lateral_drift_m;
                }
                if (!fidelity_runtime_stack_topple_followthrough_has_support_margin ||
                    runtime_stack_support_margin_m <
                        fidelity_runtime_stack_topple_followthrough_min_support_margin_m) {
                    fidelity_runtime_stack_topple_followthrough_min_support_margin_m =
                        runtime_stack_support_margin_m;
                    fidelity_runtime_stack_topple_followthrough_has_support_margin = 1;
                }
                if (!fidelity_runtime_stack_topple_followthrough_has_support_separation ||
                    runtime_stack_support_separation_mps <
                        fidelity_runtime_stack_topple_followthrough_min_support_separation_velocity_after_mps) {
                    fidelity_runtime_stack_topple_followthrough_min_support_separation_velocity_after_mps =
                        runtime_stack_support_separation_mps;
                    fidelity_runtime_stack_topple_followthrough_has_support_separation = 1;
                }
                if (runtime_stack_abs_relative_tilt_rad >
                    fidelity_runtime_stack_topple_followthrough_max_abs_relative_tilt_rad) {
                    fidelity_runtime_stack_topple_followthrough_max_abs_relative_tilt_rad =
                        runtime_stack_abs_relative_tilt_rad;
                }
                if (runtime_stack_angular_after_radps >
                    fidelity_runtime_stack_topple_followthrough_max_abs_angular_velocity_after_radps) {
                    fidelity_runtime_stack_topple_followthrough_max_abs_angular_velocity_after_radps =
                        runtime_stack_angular_after_radps;
                }
                if (breakaway_frame) {
                    ++fidelity_runtime_stack_topple_followthrough_breakaway_frames;
                    ++fidelity_runtime_stack_topple_followthrough_persistent_support_frames;
                    if (support_point_count == 1) {
                        ++fidelity_runtime_stack_topple_followthrough_one_point_support_frames;
                    }
                    if (!runtime_stack_topple_has_previous_breakaway_tilt) {
                        fidelity_runtime_stack_topple_followthrough_initial_relative_tilt_rad =
                            runtime_stack_abs_relative_tilt_rad;
                        ++fidelity_runtime_stack_topple_followthrough_rotation_progress_frames;
                    } else {
                        const double relative_tilt_delta_rad =
                            runtime_stack_abs_relative_tilt_rad -
                            runtime_stack_topple_previous_breakaway_tilt_rad;
                        if (relative_tilt_delta_rad >
                            fidelity_runtime_stack_topple_followthrough_max_relative_tilt_delta_rad) {
                            fidelity_runtime_stack_topple_followthrough_max_relative_tilt_delta_rad =
                                relative_tilt_delta_rad;
                        }
                        if (relative_tilt_delta_rad >= 0.005 &&
                            runtime_stack_angular_after_radps > 0.050) {
                            ++fidelity_runtime_stack_topple_followthrough_rotation_progress_frames;
                        } else {
                            ++fidelity_runtime_stack_topple_followthrough_stalled_rotation_frames;
                        }
                    }
                    if (runtime_stack_angular_after_radps <= 0.050) {
                        ++fidelity_runtime_stack_topple_followthrough_false_hover_frames;
                    }
                    runtime_stack_topple_previous_breakaway_tilt_rad =
                        runtime_stack_abs_relative_tilt_rad;
                    runtime_stack_topple_has_previous_breakaway_tilt = 1;
                    fidelity_runtime_stack_topple_followthrough_final_relative_tilt_rad =
                        runtime_stack_abs_relative_tilt_rad;
                }
                if (!frame_solver_has_nonclosing_output(frame)) {
                    ++fidelity_runtime_stack_topple_followthrough_post_solve_closing_frames;
                }
                if (frame_runtime_stack_correction_residue_depth_m(frame) > 0.050) {
                    ++fidelity_runtime_stack_topple_followthrough_correction_residue_frames;
                }
            }
            if (frame->max_overlap_m > fidelity_runtime_stack_max_overlap_m) {
                fidelity_runtime_stack_max_overlap_m = frame->max_overlap_m;
            }
        } else if (runtime_stack_reference_contact != NULL) {
            fidelity_runtime_stack_persistence_current_streak_frames = 0;
            ++fidelity_runtime_stack_persistence_flicker_frames;
        }
    }

    const int fidelity_stack_resting_quality_issue_frames =
        fidelity_stack_resting_flicker_frames +
        fidelity_stack_resting_source_switches +
        fidelity_stack_resting_point_count_switches +
        fidelity_stack_resting_correction_residue_frames;
    const int fidelity_dynamic_stack_quality_issue_frames =
        fidelity_dynamic_stack_support_contact_mismatch_frames +
        fidelity_dynamic_stack_solver_point_coverage_mismatch_frames +
        fidelity_dynamic_stack_normal_impulse_missing_frames +
        fidelity_dynamic_stack_post_solve_closing_frames +
        fidelity_dynamic_stack_correction_residue_frames +
        fidelity_dynamic_stack_jitter_frames;
    const int fidelity_runtime_stack_quality_issue_frames =
        fidelity_runtime_stack_solver_point_coverage_mismatch_frames +
        fidelity_runtime_stack_normal_impulse_missing_frames +
        fidelity_runtime_stack_post_solve_closing_frames +
        fidelity_runtime_stack_same_frame_response_missing_frames +
        fidelity_runtime_stack_correction_residue_frames +
        fidelity_runtime_stack_jitter_frames;
    const int fidelity_runtime_stack_persistence_quality_issue_frames =
        fidelity_runtime_stack_persistence_flicker_frames +
        fidelity_runtime_stack_persistence_source_switches +
        fidelity_runtime_stack_persistence_point_count_switches;
    const int fidelity_runtime_stack_drift_stress_quality_issue_frames =
        fidelity_runtime_stack_drift_stress_low_angular_response_frames +
        fidelity_runtime_stack_drift_stress_post_solve_closing_frames +
        fidelity_runtime_stack_drift_stress_correction_residue_frames;
    const int fidelity_runtime_stack_tilt_breakaway_quality_issue_frames =
        fidelity_runtime_stack_tilt_breakaway_low_angular_response_frames +
        fidelity_runtime_stack_tilt_breakaway_post_solve_closing_frames +
        fidelity_runtime_stack_tilt_breakaway_correction_residue_frames;
    const int fidelity_runtime_stack_topple_followthrough_quality_issue_frames =
        fidelity_runtime_stack_topple_followthrough_stalled_rotation_frames +
        fidelity_runtime_stack_topple_followthrough_false_hover_frames +
        fidelity_runtime_stack_topple_followthrough_post_solve_closing_frames +
        fidelity_runtime_stack_topple_followthrough_correction_residue_frames;
    const int fidelity_runtime_stack_evidence_missing =
        fidelity_runtime_stack_candidate_frames == 0 ? 1 : 0;
    const char* first_repair_target = "measure_runtime_stack_drift_stress";
    const char* next_boundary = "P27-S55 measure_runtime_stack_drift_stress";
    if (fidelity_angular_response_missing_frames > 0) {
        first_repair_target = "measure_and_repair_angular_response";
    } else if (fidelity_post_solve_closing_velocity_frames > 0) {
        first_repair_target = "repair_separation_followthrough";
    } else if (fidelity_proxy_degradation_frames > 0) {
        first_repair_target = "inspect_proxy_vs_exact_degradation";
    } else if (fidelity_persistence_flicker_frames > 0) {
        first_repair_target = "measure_contact_persistence";
        next_boundary = "P27-S43 repair_contact_persistence";
    } else if (fidelity_manifold_point_count_mismatch_frames > 0) {
        first_repair_target = "repair_manifold_point_generation";
        next_boundary = "P27-S44 repair_manifold_point_generation";
    } else if (fidelity_solver_consumption_point_coverage_mismatch_frames > 0 ||
        fidelity_solver_consumption_normal_impulse_missing_frames > 0) {
        first_repair_target =
            fidelity_solver_consumption_point_coverage_mismatch_frames > 0
                ? "repair_solver_point_consumption"
                : "repair_solver_normal_impulse";
        next_boundary = "P27-S45 repair_solver_consumption_quality";
    } else if (fidelity_dynamic_stack_quality_issue_frames > 0) {
        first_repair_target = "repair_dynamic_stack_quality";
        next_boundary = "P27-S50 repair_dynamic_stack_quality";
    } else if (fidelity_runtime_stack_evidence_missing) {
        first_repair_target = "add_runtime_stack_scene_fixture";
        next_boundary = "P27-S53 add_runtime_stack_scene_fixture";
    } else if (fidelity_runtime_stack_persistence_quality_issue_frames > 0) {
        first_repair_target = "repair_runtime_stack_persistence";
        next_boundary = "P27-S55 repair_runtime_stack_persistence";
    } else if (fidelity_runtime_stack_drift_stress_quality_issue_frames > 0) {
        first_repair_target = "repair_runtime_stack_drift_stress_response";
        next_boundary = "P27-S56 repair_runtime_stack_drift_stress_response";
    } else if (fidelity_runtime_stack_tilt_breakaway_quality_issue_frames > 0) {
        first_repair_target = "repair_runtime_stack_tilt_breakaway_response";
        next_boundary = "P27-S58 repair_runtime_stack_tilt_breakaway_response";
    } else if (fidelity_runtime_stack_topple_followthrough_quality_issue_frames > 0) {
        first_repair_target = "repair_runtime_stack_topple_followthrough";
        next_boundary = "P27-S59 repair_runtime_stack_topple_followthrough";
    } else if (fidelity_runtime_stack_topple_followthrough_candidate_frames > 0) {
        first_repair_target = "assess_2d_collision_engine_state";
        next_boundary = "P27 closeout/readiness_audit";
    } else if (fidelity_runtime_stack_tilt_breakaway_breakaway_frames > 0) {
        first_repair_target = "measure_runtime_stack_topple_followthrough";
        next_boundary = "P27-S58 measure_runtime_stack_topple_followthrough";
    } else if (fidelity_runtime_stack_drift_stress_candidate_frames > 0) {
        first_repair_target = "measure_runtime_stack_tilt_breakaway";
        next_boundary = "P27-S57 measure_runtime_stack_tilt_breakaway";
    } else if (fidelity_runtime_stack_quality_issue_frames > 0) {
        first_repair_target = "repair_runtime_stack_scene_quality";
        next_boundary = "P27-S53 repair_runtime_stack_scene_quality";
    } else if (fidelity_solver_consumption_post_solve_closing_frames > 0) {
        first_repair_target = "repair_solver_separation_output";
        next_boundary = "P27-S51 repair_solver_separation_output";
    } else if (fidelity_friction_residual_slip_frames > 0) {
        first_repair_target = "inspect_friction_residual_slip";
        next_boundary = "P27-S46 repair_friction_sliding_quality";
    } else if (fidelity_friction_sticky_clamp_candidate_frames > 0) {
        first_repair_target = "inspect_friction_stickiness";
        next_boundary = "P27-S47 inspect_friction_stickiness";
    } else if (fidelity_stack_resting_quality_issue_frames > 0) {
        first_repair_target = "repair_stack_resting_quality";
        next_boundary = "P27-S49 repair_stack_resting_quality";
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.contact_audit_analysis.v1\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", audit->profile_name ? audit->profile_name : "");
    fprintf(stream, "  \"frame_count\": %d,\n", audit->frame_count);
    fprintf(stream, "  \"frames_with_contacts\": %d,\n", frames_with_contacts);
    fprintf(stream, "  \"frames_with_points\": %d,\n", frames_with_points);
    fprintf(stream, "  \"frames_with_normals\": %d,\n", frames_with_normals);
    fprintf(stream, "  \"marker_missing\": %d,\n", marker_missing);
    fprintf(stream, "  \"source_mismatches\": %d,\n", source_mismatches);
    fprintf(stream, "  \"depth_violations\": %d,\n", depth_violations);
    fprintf(stream, "  \"normal_mismatches\": %d,\n", normal_mismatches);
    fprintf(stream, "  \"point_count_mismatches\": %d,\n", point_count_mismatches);
    fprintf(stream, "  \"proxy_aabb_frames\": %d,\n", proxy_frames);
    fprintf(stream, "  \"exact_polygon_frames\": %d,\n", exact_polygon_frames);
    fprintf(stream, "  \"exact_compound_frames\": %d,\n", exact_compound_frames);
    fprintf(stream, "  \"compound_pending_frames\": %d,\n", compound_pending_frames);
    fprintf(stream, "  \"solver_improved_frames\": %d,\n", solver_improved_frames);
    fprintf(stream, "  \"solver_total_depth_improvement_m\": %.6f,\n", solver_total_depth_improvement_m);
    fprintf(stream, "  \"solver_max_tuned_depth_after_m\": %.6f,\n", solver_max_tuned_depth_after_m);
    fprintf(stream, "  \"temporal_contact_generated_frames\": %d,\n", temporal_contact_generated_frames);
    fprintf(stream, "  \"temporal_response_applied_frames\": %d,\n", temporal_response_applied_frames);
    fprintf(stream, "  \"temporal_same_frame_response_frames\": %d,\n", temporal_same_frame_response_frames);
    fprintf(stream, "  \"temporal_late_response_candidates\": %d,\n", temporal_late_response_candidates);
    fprintf(
        stream,
        "  \"temporal_response_without_contact_candidates\": %d,\n",
        temporal_response_without_contact_candidates);
    fprintf(stream, "  \"contact_fidelity_target\": \"runtime_stack_scene_quality\",\n");
    fprintf(stream, "  \"contact_fidelity_classifier\": \"runtime_stack_scene_quality_v2\",\n");
    fprintf(stream, "  \"contact_fidelity_candidate_frames\": %d,\n", fidelity_angular_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_angular_response_missing_frames\": %d,\n",
        fidelity_angular_response_missing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_post_solve_closing_velocity_frames\": %d,\n",
        fidelity_post_solve_closing_velocity_frames);
    fprintf(stream, "  \"contact_fidelity_proxy_degradation_frames\": %d,\n", fidelity_proxy_degradation_frames);
    fprintf(stream, "  \"contact_fidelity_proxy_control_frames\": %d,\n", fidelity_proxy_control_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_proxy_wall_boundary_frames\": %d,\n",
        fidelity_proxy_wall_boundary_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_candidate_frames\": %d,\n",
        fidelity_contact_persistence_candidate_frames);
    fprintf(stream, "  \"contact_fidelity_manifold_quality_frames\": %d,\n", fidelity_manifold_quality_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_manifold_expected_two_point_frames\": %d,\n",
        fidelity_manifold_expected_two_point_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_manifold_observed_two_point_frames\": %d,\n",
        fidelity_manifold_observed_two_point_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_manifold_point_count_mismatch_frames\": %d,\n",
        fidelity_manifold_point_count_mismatch_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_manifold_one_point_feature_frames\": %d,\n",
        fidelity_manifold_one_point_feature_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_manifold_max_point_count\": %d,\n",
        fidelity_manifold_max_point_count);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_candidate_frames\": %d,\n",
        fidelity_solver_consumption_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_one_point_frames\": %d,\n",
        fidelity_solver_consumption_one_point_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_two_point_frames\": %d,\n",
        fidelity_solver_consumption_two_point_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_point_coverage_mismatch_frames\": %d,\n",
        fidelity_solver_consumption_point_coverage_mismatch_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_normal_impulse_missing_frames\": %d,\n",
        fidelity_solver_consumption_normal_impulse_missing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_post_solve_closing_frames\": %d,\n",
        fidelity_solver_consumption_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_angular_changed_frames\": %d,\n",
        fidelity_solver_consumption_angular_changed_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_tangent_impulse_frames\": %d,\n",
        fidelity_solver_consumption_tangent_impulse_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_friction_clamp_frames\": %d,\n",
        fidelity_solver_consumption_friction_clamp_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_total_normal_impulse_kg_mps\": %.6f,\n",
        fidelity_solver_consumption_total_normal_impulse_kg_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_total_abs_tangent_impulse_kg_mps\": %.6f,\n",
        fidelity_solver_consumption_total_abs_tangent_impulse_kg_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_worst_normal_speed_after_mps\": %.6f,\n",
        fidelity_solver_consumption_worst_normal_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_solver_consumption_max_abs_tangent_speed_after_mps\": %.6f,\n",
        fidelity_solver_consumption_max_abs_tangent_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_sliding_candidate_frames\": %d,\n",
        fidelity_friction_sliding_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_slip_reduced_frames\": %d,\n",
        fidelity_friction_slip_reduced_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_residual_slip_frames\": %d,\n",
        fidelity_friction_residual_slip_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_sticky_clamp_candidate_frames\": %d,\n",
        fidelity_friction_sticky_clamp_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_static_hold_frames\": %d,\n",
        fidelity_friction_static_hold_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_unclamped_reduction_frames\": %d,\n",
        fidelity_friction_unclamped_reduction_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_clamped_reduction_frames\": %d,\n",
        fidelity_friction_clamped_reduction_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_max_tangent_speed_before_mps\": %.6f,\n",
        fidelity_friction_max_tangent_speed_before_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_max_tangent_speed_without_friction_mps\": %.6f,\n",
        fidelity_friction_max_tangent_speed_without_friction_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_max_tangent_speed_after_mps\": %.6f,\n",
        fidelity_friction_max_tangent_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_max_capacity_utilization\": %.6f,\n",
        fidelity_friction_max_capacity_utilization);
    fprintf(
        stream,
        "  \"contact_fidelity_friction_total_tangent_speed_reduction_mps\": %.6f,\n",
        fidelity_friction_total_tangent_speed_reduction_mps);
    fprintf(stream, "  \"contact_fidelity_persistence_track_frames\": %d,\n", fidelity_persistence_track_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_longest_streak_frames\": %d,\n",
        fidelity_persistence_longest_streak_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_flicker_frames\": %d,\n",
        fidelity_persistence_flicker_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_source_switches\": %d,\n",
        fidelity_persistence_source_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_point_count_switches\": %d,\n",
        fidelity_persistence_point_count_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_min_normal_dot\": %.6f,\n",
        fidelity_persistence_min_normal_dot);
    fprintf(
        stream,
        "  \"contact_fidelity_persistence_max_depth_drift_m\": %.6f,\n",
        fidelity_persistence_max_depth_drift_m);
    fprintf(stream, "  \"contact_fidelity_stack_resting_track_frames\": %d,\n", fidelity_stack_resting_track_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_longest_streak_frames\": %d,\n",
        fidelity_stack_resting_longest_streak_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_flicker_frames\": %d,\n",
        fidelity_stack_resting_flicker_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_source_switches\": %d,\n",
        fidelity_stack_resting_source_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_point_count_switches\": %d,\n",
        fidelity_stack_resting_point_count_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_correction_residue_frames\": %d,\n",
        fidelity_stack_resting_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_min_normal_dot\": %.6f,\n",
        fidelity_stack_resting_min_normal_dot);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_max_depth_drift_m\": %.6f,\n",
        fidelity_stack_resting_max_depth_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_max_overlap_m\": %.6f,\n",
        fidelity_stack_resting_max_overlap_m);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_max_tuned_depth_after_m\": %.6f,\n",
        fidelity_stack_resting_max_tuned_depth_after_m);
    fprintf(
        stream,
        "  \"contact_fidelity_stack_resting_quality_issue_frames\": %d,\n",
        fidelity_stack_resting_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_track_frames\": %d,\n",
        fidelity_dynamic_stack_track_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_expected_support_contacts\": %d,\n",
        fidelity_dynamic_stack_expected_support_contacts);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_observed_support_contacts\": %d,\n",
        fidelity_dynamic_stack_observed_support_contacts);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_support_contact_mismatch_frames\": %d,\n",
        fidelity_dynamic_stack_support_contact_mismatch_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_solver_point_coverage_mismatch_frames\": %d,\n",
        fidelity_dynamic_stack_solver_point_coverage_mismatch_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_normal_impulse_missing_frames\": %d,\n",
        fidelity_dynamic_stack_normal_impulse_missing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_post_solve_closing_frames\": %d,\n",
        fidelity_dynamic_stack_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_correction_residue_frames\": %d,\n",
        fidelity_dynamic_stack_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_jitter_frames\": %d,\n",
        fidelity_dynamic_stack_jitter_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_max_overlap_m\": %.6f,\n",
        fidelity_dynamic_stack_max_overlap_m);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_max_tuned_depth_after_m\": %.6f,\n",
        fidelity_dynamic_stack_max_tuned_depth_after_m);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_max_abs_angular_velocity_after_radps\": %.6f,\n",
        fidelity_dynamic_stack_max_abs_angular_velocity_after_radps);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_max_downward_speed_after_mps\": %.6f,\n",
        fidelity_dynamic_stack_max_downward_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_max_lateral_drift_m\": %.6f,\n",
        fidelity_dynamic_stack_max_lateral_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_dynamic_stack_quality_issue_frames\": %d,\n",
        fidelity_dynamic_stack_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_candidate_frames\": %d,\n",
        fidelity_runtime_stack_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_support_contacts\": %d,\n",
        fidelity_runtime_stack_support_contacts);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_support_points\": %d,\n",
        fidelity_runtime_stack_support_points);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_solver_point_coverage_mismatch_frames\": %d,\n",
        fidelity_runtime_stack_solver_point_coverage_mismatch_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_normal_impulse_missing_frames\": %d,\n",
        fidelity_runtime_stack_normal_impulse_missing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_post_solve_closing_frames\": %d,\n",
        fidelity_runtime_stack_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_same_frame_response_missing_frames\": %d,\n",
        fidelity_runtime_stack_same_frame_response_missing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_correction_residue_frames\": %d,\n",
        fidelity_runtime_stack_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_jitter_frames\": %d,\n",
        fidelity_runtime_stack_jitter_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_max_overlap_m\": %.6f,\n",
        fidelity_runtime_stack_max_overlap_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_max_downward_speed_after_mps\": %.6f,\n",
        fidelity_runtime_stack_max_downward_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_max_abs_angular_velocity_after_radps\": %.6f,\n",
        fidelity_runtime_stack_max_abs_angular_velocity_after_radps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_track_frames\": %d,\n",
        fidelity_runtime_stack_persistence_track_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_longest_streak_frames\": %d,\n",
        fidelity_runtime_stack_persistence_longest_streak_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_flicker_frames\": %d,\n",
        fidelity_runtime_stack_persistence_flicker_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_source_switches\": %d,\n",
        fidelity_runtime_stack_persistence_source_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_point_count_switches\": %d,\n",
        fidelity_runtime_stack_persistence_point_count_switches);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_min_normal_dot\": %.6f,\n",
        fidelity_runtime_stack_persistence_min_normal_dot);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_max_depth_drift_m\": %.6f,\n",
        fidelity_runtime_stack_persistence_max_depth_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_max_lateral_drift_m\": %.6f,\n",
        fidelity_runtime_stack_persistence_max_lateral_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_persistence_quality_issue_frames\": %d,\n",
        fidelity_runtime_stack_persistence_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_candidate_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_high_lateral_drift_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_high_lateral_drift_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_low_angular_response_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_low_angular_response_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_post_solve_closing_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_correction_residue_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_max_lateral_drift_m\": %.6f,\n",
        fidelity_runtime_stack_drift_stress_max_lateral_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_max_abs_angular_velocity_after_radps\": %.6f,\n",
        fidelity_runtime_stack_drift_stress_max_abs_angular_velocity_after_radps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_max_downward_speed_after_mps\": %.6f,\n",
        fidelity_runtime_stack_drift_stress_max_downward_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_drift_stress_quality_issue_frames\": %d,\n",
        fidelity_runtime_stack_drift_stress_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_candidate_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_near_edge_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_near_edge_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_breakaway_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_breakaway_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_one_point_support_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_one_point_support_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_low_angular_response_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_low_angular_response_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_post_solve_closing_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_correction_residue_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_max_lateral_drift_m\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_max_lateral_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_min_support_margin_m\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_has_support_margin
            ? fidelity_runtime_stack_tilt_breakaway_min_support_margin_m
            : 0.0);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_max_abs_tilt_angle_rad\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_max_abs_tilt_angle_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_max_abs_relative_tilt_rad\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_max_abs_relative_tilt_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_max_abs_angular_velocity_after_radps\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_max_abs_angular_velocity_after_radps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_max_downward_speed_after_mps\": %.6f,\n",
        fidelity_runtime_stack_tilt_breakaway_max_downward_speed_after_mps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_tilt_breakaway_quality_issue_frames\": %d,\n",
        fidelity_runtime_stack_tilt_breakaway_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_candidate_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_candidate_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_breakaway_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_breakaway_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_persistent_support_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_persistent_support_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_one_point_support_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_one_point_support_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_rotation_progress_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_rotation_progress_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_stalled_rotation_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_stalled_rotation_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_false_hover_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_false_hover_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_post_solve_closing_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_post_solve_closing_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_correction_residue_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_correction_residue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_max_lateral_drift_m\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_max_lateral_drift_m);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_min_support_margin_m\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_has_support_margin
            ? fidelity_runtime_stack_topple_followthrough_min_support_margin_m
            : 0.0);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_initial_relative_tilt_rad\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_initial_relative_tilt_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_final_relative_tilt_rad\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_final_relative_tilt_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_max_relative_tilt_delta_rad\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_max_relative_tilt_delta_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_max_abs_relative_tilt_rad\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_max_abs_relative_tilt_rad);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_max_abs_angular_velocity_after_radps\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_max_abs_angular_velocity_after_radps);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_min_support_separation_velocity_after_mps\": %.6f,\n",
        fidelity_runtime_stack_topple_followthrough_has_support_separation
            ? fidelity_runtime_stack_topple_followthrough_min_support_separation_velocity_after_mps
            : 0.0);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_topple_followthrough_quality_issue_frames\": %d,\n",
        fidelity_runtime_stack_topple_followthrough_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_quality_issue_frames\": %d,\n",
        fidelity_runtime_stack_quality_issue_frames);
    fprintf(
        stream,
        "  \"contact_fidelity_runtime_stack_evidence_missing\": %d,\n",
        fidelity_runtime_stack_evidence_missing);
    fprintf(
        stream,
        "  \"contact_fidelity_first_repair_target\": \"%s\",\n",
        first_repair_target);
    fprintf(
        stream,
        "  \"contact_fidelity_next_boundary\": \"%s\",\n",
        next_boundary);
    fprintf(
        stream,
        "  \"analysis_passed\": %s,\n",
        marker_missing == 0 &&
                source_mismatches == 0 &&
                depth_violations == 0 &&
                normal_mismatches == 0 &&
                point_count_mismatches == 0
            ? "true"
            : "false");
    fprintf(stream, "  \"frames\": [\n");
    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        int has_points = 0;
        int has_normal = 0;
        for (int c = 0; c < frame->contact_debug.contact_count; ++c) {
            const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[c];
            if (contact->contact_point_count > 0) {
                has_points = 1;
            }
            if (contact_normal_length(contact) > 0.5) {
                has_normal = 1;
            }
        }
        fprintf(stream, "    {\n");
        fprintf(stream, "      \"fixture\": \"%s\",\n", frame->fixture_name ? frame->fixture_name : "");
        fprintf(
            stream,
            "      \"expected_source_bucket\": \"%s\",\n",
            frame->expected_source_bucket ? frame->expected_source_bucket : "");
        fprintf(stream, "      \"max_depth_m\": %.6f,\n", frame_max_contact_depth(frame));
        fprintf(stream, "      \"expected_max_depth_m\": %.6f,\n", frame->expected_max_depth_m);
        fprintf(stream, "      \"depth_within_limit\": %s,\n", frame_depth_within_limit(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"expected_normal\": [%.6f, %.6f],\n",
            frame->expected_normal_from_a_to_b.x,
            frame->expected_normal_from_a_to_b.y);
        fprintf(stream, "      \"normal_dot\": %.6f,\n", frame_best_expected_normal_dot(frame));
        fprintf(stream, "      \"expected_min_normal_dot\": %.6f,\n", frame->expected_min_normal_dot);
        fprintf(stream, "      \"solver_baseline_position_slop_m\": %.6f,\n", frame->solver_baseline_position_slop_m);
        fprintf(stream, "      \"solver_tuned_position_slop_m\": %.6f,\n", frame->solver_tuned_position_slop_m);
        fprintf(
            stream,
            "      \"solver_baseline_max_depth_after_m\": %.6f,\n",
            frame->solver_baseline_max_depth_after_m);
        fprintf(
            stream,
            "      \"solver_tuned_max_depth_after_m\": %.6f,\n",
            frame->solver_tuned_max_depth_after_m);
        fprintf(stream, "      \"solver_depth_improvement_m\": %.6f,\n", frame->solver_depth_improvement_m);
        fprintf(
            stream,
            "      \"temporal_response_normal_impulse_delta_kg_mps\": %.6f,\n",
            frame->temporal_response_normal_impulse_delta_kg_mps);
        fprintf(
            stream,
            "      \"temporal_response_correction_depth_delta_m\": %.6f,\n",
            frame->temporal_response_correction_depth_delta_m);
        fprintf(stream, "      \"temporal_contact_generated\": %s,\n", frame->temporal_contact_generated ? "true" : "false");
        fprintf(stream, "      \"temporal_response_applied\": %s,\n", frame->temporal_response_applied ? "true" : "false");
        fprintf(stream, "      \"temporal_same_frame_response\": %s,\n", frame->temporal_same_frame_response ? "true" : "false");
        fprintf(
            stream,
            "      \"temporal_late_response_candidate\": %s,\n",
            frame->temporal_late_response_candidate ? "true" : "false");
        fprintf(
            stream,
            "      \"temporal_response_without_contact_candidate\": %s,\n",
            frame->temporal_response_without_contact_candidate ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_case\": \"%s\",\n",
            frame_is_angular_fidelity_candidate(frame)
                ? "angular_response_quality"
                : frame_runtime_stack_support_contact_count(audit, frame) > 0
                    ? "runtime_stack_scene_quality"
                : frame_is_dynamic_stack_quality_track(frame)
                    ? "dynamic_stack_quality"
                    : frame_is_contact_persistence_candidate(frame)
                        ? "contact_persistence"
                        : frame_has_proxy_degradation_risk(frame) ? "proxy_vs_exact_degradation" : "structural_contact");
        fprintf(
            stream,
            "      \"contact_fidelity_source\": \"%s\",\n",
            frame->contact_debug.contact_count > 0 && frame->contact_debug.contacts[0].source_detail != NULL
                ? frame->contact_debug.contacts[0].source_detail
                : "");
        fprintf(
            stream,
            "      \"contact_fidelity_angular_candidate\": %s,\n",
            frame_is_angular_fidelity_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_angular_response_abs_radps\": %.6f,\n",
            frame_contact_angular_response_abs_radps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_separation_velocity_after_mps\": %.6f,\n",
            frame_contact_separation_velocity_mps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_max_lever_arm_m\": %.6f,\n",
            frame_contact_max_lever_arm_m(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_solver_consumption_candidate\": %s,\n",
            frame_solver_consumption_candidate(frame) ? "true" : "false");
        fprintf(stream, "      \"solver_velocity_solve_applied\": %s,\n", frame->solver_velocity_solve_applied ? "true" : "false");
        fprintf(stream, "      \"solver_velocity_point_count\": %d,\n", frame->solver_velocity_point_count);
        fprintf(
            stream,
            "      \"solver_velocity_prepared_constraints\": %d,\n",
            frame->solver_velocity_prepared_constraints);
        fprintf(
            stream,
            "      \"solver_velocity_normal_impulse_points\": %d,\n",
            frame->solver_velocity_normal_impulse_points);
        fprintf(
            stream,
            "      \"solver_velocity_tangent_impulse_points\": %d,\n",
            frame->solver_velocity_tangent_impulse_points);
        fprintf(
            stream,
            "      \"solver_velocity_friction_clamp_count\": %d,\n",
            frame->solver_velocity_friction_clamp_count);
        fprintf(
            stream,
            "      \"solver_velocity_restitution_bias_points\": %d,\n",
            frame->solver_velocity_restitution_bias_points);
        fprintf(
            stream,
            "      \"solver_velocity_restitution_suppressed_points\": %d,\n",
            frame->solver_velocity_restitution_suppressed_points);
        fprintf(
            stream,
            "      \"solver_velocity_angular_changed_bodies\": %d,\n",
            frame->solver_velocity_angular_changed_bodies);
        fprintf(
            stream,
            "      \"solver_velocity_total_abs_tangent_impulse_kg_mps\": %.6f,\n",
            frame->solver_velocity_total_abs_tangent_impulse_kg_mps);
        fprintf(
            stream,
            "      \"solver_velocity_total_friction_capacity_kg_mps\": %.6f,\n",
            frame->solver_velocity_total_friction_capacity_kg_mps);
        fprintf(
            stream,
            "      \"solver_velocity_friction_capacity_utilization\": %.6f,\n",
            frame->solver_velocity_friction_capacity_utilization);
        fprintf(
            stream,
            "      \"solver_velocity_worst_normal_speed_after_mps\": %.6f,\n",
            frame->solver_velocity_worst_normal_speed_after_mps);
        fprintf(
            stream,
        "      \"solver_velocity_max_abs_tangent_speed_before_mps\": %.6f,\n",
        frame->solver_velocity_max_abs_tangent_speed_before_mps);
    fprintf(
        stream,
        "      \"solver_velocity_max_abs_tangent_speed_without_friction_mps\": %.6f,\n",
        frame->solver_velocity_max_abs_tangent_speed_without_friction_mps);
    fprintf(
        stream,
        "      \"solver_velocity_max_abs_tangent_speed_after_mps\": %.6f,\n",
            frame->solver_velocity_max_abs_tangent_speed_after_mps);
        fprintf(
            stream,
            "      \"solver_velocity_point_coverage_match\": %s,\n",
            frame_solver_consumed_all_contact_points(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_friction_sliding_candidate\": %s,\n",
            frame_friction_sliding_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_friction_tangent_speed_reduction_mps\": %.6f,\n",
            frame_friction_tangent_speed_reduction_mps(frame));
        fprintf(
            stream,
            "      \"contact_fidelity_friction_slip_reduced\": %s,\n",
            frame_friction_reduces_slip(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_friction_residual_slip_candidate\": %s,\n",
            frame_friction_residual_slip_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_friction_sticky_clamp_candidate\": %s,\n",
            frame_friction_sticky_clamp_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_friction_static_hold_candidate\": %s,\n",
            frame_friction_static_hold_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_contact_persistence_candidate\": %s,\n",
            frame_is_contact_persistence_candidate(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_stack_resting_candidate\": %s,\n",
            frame_is_stack_resting_quality_track(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_dynamic_stack_candidate\": %s,\n",
            frame_is_dynamic_stack_quality_track(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_dynamic_stack_total_contact_points\": %d,\n",
            frame_total_contact_point_count(frame));
        fprintf(
            stream,
            "      \"contact_fidelity_dynamic_stack_downward_speed_after_mps\": %.6f,\n",
            frame_dynamic_stack_max_downward_speed_after_mps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_dynamic_stack_lateral_drift_m\": %.6f,\n",
            frame_dynamic_stack_lateral_drift_m(frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_candidate\": %s,\n",
            frame_runtime_stack_support_contact_count(audit, frame) > 0 ? "true" : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_support_contacts\": %d,\n",
            frame_runtime_stack_support_contact_count(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_support_points\": %d,\n",
            frame_runtime_stack_support_point_count(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_downward_speed_after_mps\": %.6f,\n",
            frame_runtime_stack_max_downward_speed_after_mps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_abs_angular_velocity_after_radps\": %.6f,\n",
            frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_lateral_drift_m\": %.6f,\n",
            frame_runtime_stack_max_lateral_drift_m(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_drift_stress_candidate\": %s,\n",
            runtime_stack_drift_stress_profile &&
                    frame_runtime_stack_support_contact_count(audit, frame) > 0
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_drift_stress_high_lateral_drift\": %s,\n",
            runtime_stack_drift_stress_profile &&
                    frame_runtime_stack_max_lateral_drift_m(audit, frame) > 0.050
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_support_margin_m\": %.6f,\n",
            frame_runtime_stack_min_support_margin_m(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_abs_tilt_angle_rad\": %.6f,\n",
            frame_runtime_stack_max_abs_tilt_angle_rad(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_abs_relative_tilt_rad\": %.6f,\n",
            frame_runtime_stack_max_abs_relative_tilt_rad(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_tilt_breakaway_candidate\": %s,\n",
            runtime_stack_tilt_breakaway_profile &&
                    frame_runtime_stack_support_contact_count(audit, frame) > 0
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_tilt_breakaway_near_edge\": %s,\n",
            runtime_stack_tilt_breakaway_profile &&
                    frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.050
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_tilt_breakaway_breakaway\": %s,\n",
            runtime_stack_tilt_breakaway_profile &&
                    frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_support_separation_velocity_after_mps\": %.6f,\n",
            frame_runtime_stack_min_support_separation_velocity_after_mps(audit, frame));
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_topple_followthrough_candidate\": %s,\n",
            runtime_stack_topple_followthrough_profile &&
                    frame_runtime_stack_support_contact_count(audit, frame) > 0
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_topple_followthrough_breakaway\": %s,\n",
            runtime_stack_topple_followthrough_profile &&
                    frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_runtime_stack_topple_followthrough_false_hover\": %s,\n",
            runtime_stack_topple_followthrough_profile &&
                    frame_runtime_stack_min_support_margin_m(audit, frame) <= 0.0 &&
                    frame_runtime_stack_max_abs_angular_velocity_after_radps(audit, frame) <= 0.050
                ? "true"
                : "false");
        fprintf(
            stream,
            "      \"contact_fidelity_quality_flags\": \"%s\",\n",
            frame_contact_fidelity_quality_flags(audit, frame));
        fprintf(stream, "      \"contact_count\": %d,\n", frame->contact_debug.contact_count);
        fprintf(stream, "      \"has_points\": %s,\n", has_points ? "true" : "false");
        fprintf(stream, "      \"has_normal\": %s,\n", has_normal ? "true" : "false");
        fprintf(stream, "      \"normal_match\": %s,\n", frame_expected_normal_matches(frame) ? "true" : "false");
        fprintf(
            stream,
            "      \"expected_contact_points\": [%d, %d],\n",
            frame->expected_min_contact_points,
            frame->expected_max_contact_points);
        fprintf(stream, "      \"point_count_match\": %s,\n", frame_contact_point_count_within_expected(frame) ? "true" : "false");
        fprintf(stream, "      \"source_match\": %s\n", frame_has_expected_source(frame) ? "true" : "false");
        fprintf(stream, "    }%s\n", (i + 1) < audit->frame_count ? "," : "");
    }
    fprintf(stream, "  ]\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_manifest(
    const BallRigidRandomSceneContactAudit2D* audit,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }
    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.random_scene_contact_audit_artifacts.v1\",\n");
    fprintf(stream, "  \"audit_summary_json\": \"audit_summary.json\",\n");
    fprintf(stream, "  \"contact_analysis_json\": \"contact_analysis.json\",\n");
    fprintf(stream, "  \"frames_dir\": \"frames\",\n");
    fprintf(stream, "  \"frame_pattern\": \"frames/frame_%%+03d.bmp\",\n");
    fprintf(stream, "  \"event_frame\": %d,\n", audit->event_frame_index);
    fprintf(stream, "  \"event_frame_bmp\": \"frames/frame_%+03d.bmp\",\n", 0);
    fprintf(stream, "  \"frame_count\": %d\n", audit->frame_count);
    fprintf(stream, "}\n");
    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

int write_rigid_random_scene_contact_audit_artifacts(
    const BallRigidRandomSceneContactAudit2D* audit,
    const char* output_dir) {
    if (audit == NULL || output_dir == NULL || output_dir[0] == '\0') {
        errno = EINVAL;
        print_artifact_errno_failure("arguments", output_dir);
        return 1;
    }

    char frames_dir[PATH_MAX];
    char summary_path[PATH_MAX];
    char analysis_path[PATH_MAX];
    char manifest_path[PATH_MAX];
    if (snprintf(frames_dir, sizeof(frames_dir), "%s/frames", output_dir) >= (int)sizeof(frames_dir) ||
        snprintf(summary_path, sizeof(summary_path), "%s/audit_summary.json", output_dir) >= (int)sizeof(summary_path) ||
        snprintf(analysis_path, sizeof(analysis_path), "%s/contact_analysis.json", output_dir) >= (int)sizeof(analysis_path) ||
        snprintf(manifest_path, sizeof(manifest_path), "%s/artifact_manifest.json", output_dir) >= (int)sizeof(manifest_path)) {
        errno = ENAMETOOLONG;
        print_artifact_errno_failure("path_build", output_dir);
        return 1;
    }

    if (ensure_directory_exists(frames_dir) != 0) {
        print_artifact_errno_failure("ensure_frames_dir", frames_dir);
        return 1;
    }
    if (write_audit_json(audit, summary_path) != 0) {
        print_artifact_errno_failure("write_audit_json", summary_path);
        return 1;
    }
    if (write_contact_analysis_json(audit, analysis_path) != 0) {
        print_artifact_errno_failure("write_contact_analysis_json", analysis_path);
        return 1;
    }
    if (write_manifest(audit, manifest_path) != 0) {
        print_artifact_errno_failure("write_manifest", manifest_path);
        return 1;
    }

    for (int i = 0; i < audit->frame_count; ++i) {
        char frame_path[PATH_MAX];
        if (snprintf(
                frame_path,
                sizeof(frame_path),
                "%s/frame_%+03d.bmp",
                frames_dir,
                audit->frames[i].relative_index) >= (int)sizeof(frame_path)) {
            errno = ENAMETOOLONG;
            print_artifact_errno_failure("frame_path", frames_dir);
            return 1;
        }
        if (write_rigid_random_scene_contact_audit_frame_bmp(
                audit, &audit->frames[i], frame_path) != 0) {
            return 1;
        }
    }

    return 0;
}
