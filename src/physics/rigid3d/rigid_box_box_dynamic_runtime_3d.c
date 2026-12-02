#include "physics/rigid3d/rigid_box_box_dynamic_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_obb_contacts_3d.h"
#include "physics/rigid3d/rigid_obb_pair_solver_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool box_box3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
    if (buffer == NULL || offset == NULL || line == NULL || *offset >= buffer_size) {
        return false;
    }
    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", line);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

static bool box_box3d_finite(double value) {
    return isfinite(value);
}

static double box_box3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double box_box3d_angular_speed(BallCollisionVec3 angular_velocity) {
    return ball_collision_geometry_vec3_length(angular_velocity);
}

static BallCollisionQuat3D box_box3d_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!box_box3d_finite(length) || length <= 0.0) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D box_box3d_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionQuat3D box_box3d_quat_conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 box_box3d_quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n = box_box3d_quat_normalize(q);
    const BallCollisionQuat3D vector_q = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D rotated =
        box_box3d_quat_mul(box_box3d_quat_mul(n, vector_q), box_box3d_quat_conjugate(n));
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static double box_box3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 box_box3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static void box_box3d_corners(const BallRigidBody3D* body, BallCollisionVec3 corners[8]) {
    const BallCollisionVec3 h = body->shape.data.box.half_extents_m;
    int index = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                const BallCollisionVec3 local = ball_collision_vec3(
                    (double)sx * h.x,
                    (double)sy * h.y,
                    (double)sz * h.z);
                corners[index++] = ball_collision_geometry_vec3_add(
                    body->position_m,
                    box_box3d_quat_rotate(body->orientation, local));
            }
        }
    }
}

static double box_box3d_min_corner_clearance(
    const BallRigidBody3D* body,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max) {
    BallCollisionVec3 corners[8];
    box_box3d_corners(body, corners);
    double min_clearance = corners[0].x - bounds_min.x;
    for (int i = 0; i < 8; ++i) {
        const double clearances[6] = {
            corners[i].x - bounds_min.x,
            bounds_max.x - corners[i].x,
            corners[i].y - bounds_min.y,
            bounds_max.y - corners[i].y,
            corners[i].z - bounds_min.z,
            bounds_max.z - corners[i].z,
        };
        for (int c = 0; c < 6; ++c) {
            if (clearances[c] < min_clearance) {
                min_clearance = clearances[c];
            }
        }
    }
    return min_clearance;
}

static bool box_box3d_inside_bounds(
    const BallRigidBody3D* body,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max) {
    return box_box3d_min_corner_clearance(body, bounds_min, bounds_max) >= -0.0000001;
}

static bool box_box3d_project_body_inside_bounds(
    BallRigidBody3D* body,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max) {
    BallCollisionVec3 corners[8];
    box_box3d_corners(body, corners);
    BallCollisionVec3 shift = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int axis = 0; axis < 3; ++axis) {
        double min_coordinate = box_box3d_component(corners[0], axis);
        double max_coordinate = min_coordinate;
        for (int i = 1; i < 8; ++i) {
            const double coordinate = box_box3d_component(corners[i], axis);
            if (coordinate < min_coordinate) {
                min_coordinate = coordinate;
            }
            if (coordinate > max_coordinate) {
                max_coordinate = coordinate;
            }
        }
        const double min_bound = box_box3d_component(bounds_min, axis);
        const double max_bound = box_box3d_component(bounds_max, axis);
        if (min_coordinate < min_bound) {
            shift = box_box3d_set_component(
                shift,
                axis,
                box_box3d_component(shift, axis) + (min_bound - min_coordinate));
        }
        if (max_coordinate > max_bound) {
            shift = box_box3d_set_component(
                shift,
                axis,
                box_box3d_component(shift, axis) - (max_coordinate - max_bound));
        }
    }
    body->position_m = ball_collision_geometry_vec3_add(body->position_m, shift);
    return ball_rigid_body_validate_3d(body);
}

static double box_box3d_center_distance(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(a->position_m, b->position_m));
}

static bool box_box3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "box_box_dynamic_bounded_v1") == 0 ||
        strcmp(profile_name, "box_box_dynamic_bounded_z_up_v2") == 0;
}

static bool box_box3d_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "box_box_dynamic_bounded_z_up_v2") == 0;
}

static BallCollisionVec3 box_box3d_y_up_to_z_up(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static void box_box3d_configure_box(
    BallRigid3DRotatingDynamicBoxRuntimeState* runtime,
    int id,
    BallCollisionVec3 position,
    BallCollisionVec3 velocity,
    BallCollisionVec3 angular_velocity,
    BallCollisionVec3 half_extents,
    double mass_kg,
    double restitution) {
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D shape = ball_collision_shape_3d_box(half_extents);
    (void)ball_rigid_body_init_dynamic_3d(&runtime->body, id, shape, position, velocity, mass_kg, material);
    runtime->body.angular_velocity_radps = angular_velocity;
    runtime->body_initial = runtime->body;
    runtime->half_extents_m = half_extents;
    runtime->restitution = restitution;
    runtime->max_angular_speed_radps = box_box3d_angular_speed(angular_velocity);
}

bool ball_rigid3d_box_box_dynamic_runtime_state_init(
    const char* profile_name,
    BallRigid3DBoxBoxDynamicRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }
    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "box_box_dynamic_bounded_z_up_v2";
    if (!box_box3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = box_box3d_profile_is_z_up(resolved_profile);

    BallRigid3DBoxBoxDynamicRuntimeState state = {
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .restitution = 0.780,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.5)
                            : ball_collision_vec3(0.0, -3.5, 0.0),
    };
    const char* box_profile = z_up
        ? "rotating_dynamic_box_bounded_z_up_v2"
        : "rotating_dynamic_box_bounded_v1";
    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_init(
            box_profile, &state.box_a_runtime) ||
        !ball_rigid3d_rotating_dynamic_box_runtime_state_init(
            box_profile, &state.box_b_runtime)) {
        return false;
    }
    state.dt_s = state.box_a_runtime.dt_s;
    state.room_size_m = state.box_a_runtime.room_size_m;
    state.bounds_min_m = state.box_a_runtime.bounds_min_m;
    state.bounds_max_m = state.box_a_runtime.bounds_max_m;
    state.half_extents_a_m = z_up
        ? ball_collision_vec3(0.500, 0.340, 0.260)
        : ball_collision_vec3(0.500, 0.260, 0.340);
    state.half_extents_b_m = ball_collision_vec3(0.420, 0.300, 0.300);

    box_box3d_configure_box(
        &state.box_a_runtime,
        9401,
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(-1.050, 1.200, -0.360))
             : ball_collision_vec3(-1.050, 1.200, -0.360),
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(1.020, -0.080, 0.300))
             : ball_collision_vec3(1.020, -0.080, 0.300),
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(0.920, 0.420, -0.680))
             : ball_collision_vec3(0.920, 0.420, -0.680),
        state.half_extents_a_m,
        2.4,
        state.restitution);
    box_box3d_configure_box(
        &state.box_b_runtime,
        9402,
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(0.950, 1.160, -0.120))
             : ball_collision_vec3(0.950, 1.160, -0.120),
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(-0.760, -0.060, -0.180))
             : ball_collision_vec3(-0.760, -0.060, -0.180),
        z_up ? box_box3d_y_up_to_z_up(
                   ball_collision_vec3(-0.380, 0.720, 0.460))
             : ball_collision_vec3(-0.380, 0.720, 0.460),
        state.half_extents_b_m,
        1.9,
        state.restitution);
    *out_state = state;
    return true;
}

static bool box_box3d_apply_contact(
    BallRigid3DBoxBoxDynamicRuntimeState* state,
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    BallCollisionVec3 contact_point,
    BallCollisionVec3 normal_from_b_to_a,
    double penetration,
    int manifold_point_count,
    const char* feature_kind) {
    {
    BallOrientedBoxContactFeature3D feature = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_A;
    if (feature_kind != NULL && strcmp(feature_kind, "face_b") == 0) {
        feature = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_B;
    } else if (feature_kind != NULL && strcmp(feature_kind, "edge_edge") == 0) {
        feature = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_EDGE_EDGE;
    }
    const BallCollisionVec3 normal_from_a_to_b =
        ball_collision_geometry_vec3_scale(normal_from_b_to_a, -1.0);
    BallOrientedBoxContactResult3D solver_contact = {0};
    if (!ball_contact_manifold_3d_init(
            &solver_contact.manifold,
            body_a->id,
            body_b->id,
            BALL_COLLISION_SHAPE_3D_BOX,
            BALL_COLLISION_SHAPE_3D_BOX,
            "sat_oriented_box_box",
            normal_from_a_to_b,
            penetration,
            &contact_point,
            manifold_point_count)) {
        return false;
    }
    solver_contact.feature = feature;
    const BallCollisionVec3 angular_before_a = body_a->angular_velocity_radps;
    const BallCollisionVec3 angular_before_b = body_b->angular_velocity_radps;
    BallRigid3DObbPairSolveResult solver_result;
    if (!ball_rigid3d_obb_pair_solve(
            body_a,
            body_b,
            &solver_contact,
            ball_rigid3d_obb_pair_solver_config(state->restitution),
            &solver_result)) {
        return false;
    }
    const BallRigid3DBoxBoxDynamicContactSummary solver_summary = {
        .frame = state->frame,
        .body_a_id = body_a->id,
        .body_b_id = body_b->id,
        .contact_point_m = solver_result.contact_point_m,
        .normal_from_b_to_a = solver_result.normal_from_b_to_a,
        .offset_a_m = solver_result.offset_a_m,
        .offset_b_m = solver_result.offset_b_m,
        .penetration_m = solver_result.penetration_m,
        .normal_speed_before_mps = solver_result.normal_speed_before_mps,
        .normal_speed_after_mps = solver_result.normal_speed_after_mps,
        .normal_impulse_kg_mps = solver_result.normal_impulse_kg_mps,
        .angular_before_a_radps = angular_before_a,
        .angular_before_b_radps = angular_before_b,
        .angular_after_a_radps = body_a->angular_velocity_radps,
        .angular_after_b_radps = body_b->angular_velocity_radps,
        .angular_delta_a_radps = solver_result.angular_delta_a_radps,
        .angular_delta_b_radps = solver_result.angular_delta_b_radps,
        .manifold_point_count = solver_result.manifold_point_count,
        .feature_kind = ball_oriented_box_contact_feature_3d_name(solver_result.feature),
    };
    state->box_box_contacts += 1;
    state->position_corrections += 1;
    state->box_box_response_events += solver_result.response_applied;
    state->angular_response_events += solver_result.angular_response_applied;
    state->total_box_box_normal_impulse_kg_mps += solver_result.normal_impulse_kg_mps;
    if (solver_result.penetration_m > state->max_box_box_penetration_m) {
        state->max_box_box_penetration_m = solver_result.penetration_m;
    }
    if (state->first_box_box_contact.frame == 0 && solver_result.normal_impulse_kg_mps > 0.0) {
        state->first_box_box_contact = solver_summary;
    }
    state->last_box_box_contact = solver_summary;
    state->latest_manifold_point_count = solver_result.manifold_point_count;
    state->latest_feature_kind = solver_summary.feature_kind;
    return true;
    }
}

static bool box_box3d_resolve_box_box(BallRigid3DBoxBoxDynamicRuntimeState* state) {
    BallRigidBody3D* a = &state->box_a_runtime.body;
    BallRigidBody3D* b = &state->box_b_runtime.body;
    BallOrientedBoxContactResult3D result = {0};
    const int contact_result = ball_contact_oriented_box_box_3d(
        a->id, &a->shape, a->position_m, a->orientation,
        b->id, &b->shape, b->position_m, b->orientation,
        &result);
    if (contact_result < 0) {
        return false;
    }
    if (contact_result == 0) {
        return true;
    }
    state->box_box_contact_frames += 1;
    return box_box3d_apply_contact(
        state,
        a,
        b,
        result.manifold.contact_points_m[0],
        ball_collision_geometry_vec3_scale(result.manifold.normal_from_a_to_b, -1.0),
        result.manifold.penetration_depth_m,
        result.manifold.contact_point_count,
        ball_oriented_box_contact_feature_3d_name(result.feature));
}

bool ball_rigid3d_box_box_dynamic_runtime_state_step(BallRigid3DBoxBoxDynamicRuntimeState* state) {
    if (state == NULL) {
        return false;
    }
    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_step(&state->box_a_runtime) ||
        !ball_rigid3d_rotating_dynamic_box_runtime_state_step(&state->box_b_runtime)) {
        return false;
    }
    state->frame = state->box_a_runtime.frame;
    if (!box_box3d_resolve_box_box(state)) {
        return false;
    }
    if (!box_box3d_project_body_inside_bounds(&state->box_a_runtime.body, state->bounds_min_m, state->bounds_max_m) ||
        !box_box3d_project_body_inside_bounds(&state->box_b_runtime.body, state->bounds_min_m, state->bounds_max_m)) {
        return false;
    }
    if (!box_box3d_inside_bounds(&state->box_a_runtime.body, state->bounds_min_m, state->bounds_max_m) ||
        !box_box3d_inside_bounds(&state->box_b_runtime.body, state->bounds_min_m, state->bounds_max_m)) {
        state->containment_violations += 1;
    }
    return true;
}

static double box_box3d_orientation_delta(const BallRigidBody3D* initial, const BallRigidBody3D* final) {
    const BallCollisionVec3 a = ball_collision_vec3(initial->orientation.x, initial->orientation.y, initial->orientation.z);
    const BallCollisionVec3 b = ball_collision_vec3(final->orientation.x, final->orientation.y, final->orientation.z);
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(b, a));
}

bool ball_rigid3d_box_box_dynamic_runtime_summary_init(
    const char* profile_name,
    BallRigid3DBoxBoxDynamicRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    BallRigid3DBoxBoxDynamicRuntimeState state;
    if (!ball_rigid3d_box_box_dynamic_runtime_state_init(profile_name, &state)) {
        return false;
    }

    BallRigid3DBoxBoxDynamicRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = box_box3d_profile_is_z_up(state.profile_name)
            ? "rigid3d_runtime_box_box_dynamic_bounded_z_up_v2"
            : "rigid3d_runtime_box_box_dynamic_bounded_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_box_orientation_integration = 1,
        .frames = 240,
        .dt_s = state.dt_s,
        .body_count = 8,
        .dynamic_bodies = 2,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .half_extents_a_m = state.half_extents_a_m,
        .half_extents_b_m = state.half_extents_b_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .oriented_box_manifold_ready = 1,
        .generalized_oriented_box_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .box_a_initial = state.box_a_runtime.body_initial,
        .box_b_initial = state.box_b_runtime.body_initial,
    };
    const int sample_frames[BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    int next_sample = 0;
    while (next_sample < BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT && sample_frames[next_sample] == 0) {
        summary.samples[next_sample++] = (BallRigid3DBoxBoxDynamicRuntimeSample){
            .frame = 0,
            .box_a_position_m = state.box_a_runtime.body.position_m,
            .box_b_position_m = state.box_b_runtime.body.position_m,
            .box_a_velocity_mps = state.box_a_runtime.body.velocity_mps,
            .box_b_velocity_mps = state.box_b_runtime.body.velocity_mps,
            .box_a_angular_velocity_radps = state.box_a_runtime.body.angular_velocity_radps,
            .box_b_angular_velocity_radps = state.box_b_runtime.body.angular_velocity_radps,
            .box_a_orientation = state.box_a_runtime.body.orientation,
            .box_b_orientation = state.box_b_runtime.body.orientation,
            .center_distance_m = box_box3d_center_distance(&state.box_a_runtime.body, &state.box_b_runtime.body),
            .max_speed_mps = fmax(box_box3d_speed(&state.box_a_runtime.body), box_box3d_speed(&state.box_b_runtime.body)),
        };
    }
    for (int frame = 0; frame < summary.frames; ++frame) {
        if (!ball_rigid3d_box_box_dynamic_runtime_state_step(&state)) {
            return false;
        }
        if (next_sample < BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT &&
            state.frame == sample_frames[next_sample]) {
            summary.samples[next_sample++] = (BallRigid3DBoxBoxDynamicRuntimeSample){
                .frame = state.frame,
                .box_a_position_m = state.box_a_runtime.body.position_m,
                .box_b_position_m = state.box_b_runtime.body.position_m,
                .box_a_velocity_mps = state.box_a_runtime.body.velocity_mps,
                .box_b_velocity_mps = state.box_b_runtime.body.velocity_mps,
                .box_a_angular_velocity_radps = state.box_a_runtime.body.angular_velocity_radps,
                .box_b_angular_velocity_radps = state.box_b_runtime.body.angular_velocity_radps,
                .box_a_orientation = state.box_a_runtime.body.orientation,
                .box_b_orientation = state.box_b_runtime.body.orientation,
                .center_distance_m = box_box3d_center_distance(&state.box_a_runtime.body, &state.box_b_runtime.body),
                .max_speed_mps = fmax(box_box3d_speed(&state.box_a_runtime.body), box_box3d_speed(&state.box_b_runtime.body)),
            };
        }
    }

    summary.phase_box_box_contacts = state.box_box_contacts > 0 ? 1 : 0;
    summary.phase_box_wall_contacts =
        state.box_a_runtime.wall_contacts + state.box_b_runtime.wall_contacts > 0 ? 1 : 0;
    summary.phase_bounds_readback = 1;
    summary.box_box_contacts = state.box_box_contacts;
    summary.box_box_contact_frames = state.box_box_contact_frames;
    summary.box_box_response_events = state.box_box_response_events;
    summary.angular_response_events = state.angular_response_events;
    summary.box_wall_contacts = state.box_a_runtime.wall_contacts + state.box_b_runtime.wall_contacts;
    summary.box_wall_response_events = state.box_a_runtime.wall_response_events + state.box_b_runtime.wall_response_events;
    summary.box_angular_wall_responses =
        state.box_a_runtime.angular_response_events + state.box_b_runtime.angular_response_events;
    summary.position_corrections =
        state.position_corrections + state.box_a_runtime.position_corrections + state.box_b_runtime.position_corrections;
    summary.containment_violations =
        state.containment_violations + state.box_a_runtime.containment_violations + state.box_b_runtime.containment_violations;
    summary.max_box_box_penetration_m = state.max_box_box_penetration_m;
    summary.total_box_box_normal_impulse_kg_mps = state.total_box_box_normal_impulse_kg_mps;
    summary.final_center_distance_m = box_box3d_center_distance(&state.box_a_runtime.body, &state.box_b_runtime.body);
    summary.final_max_speed_mps = fmax(box_box3d_speed(&state.box_a_runtime.body), box_box3d_speed(&state.box_b_runtime.body));
    summary.final_max_angular_speed_radps = fmax(
        box_box3d_angular_speed(state.box_a_runtime.body.angular_velocity_radps),
        box_box3d_angular_speed(state.box_b_runtime.body.angular_velocity_radps));
    summary.box_a_orientation_delta = box_box3d_orientation_delta(&state.box_a_runtime.body_initial, &state.box_a_runtime.body);
    summary.box_b_orientation_delta = box_box3d_orientation_delta(&state.box_b_runtime.body_initial, &state.box_b_runtime.body);
    summary.final_inside_bounds =
        summary.containment_violations == 0 &&
        box_box3d_inside_bounds(&state.box_a_runtime.body, state.bounds_min_m, state.bounds_max_m) &&
        box_box3d_inside_bounds(&state.box_b_runtime.body, state.bounds_min_m, state.bounds_max_m);
    summary.box_a_final = state.box_a_runtime.body;
    summary.box_b_final = state.box_b_runtime.body;
    summary.first_box_box_contact = state.first_box_box_contact;
    summary.last_box_box_contact = state.last_box_box_contact;

    if (next_sample != BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT ||
        summary.box_box_contacts <= 0 ||
        summary.box_box_response_events <= 0 ||
        summary.angular_response_events <= 0 ||
        summary.box_wall_contacts <= 0 ||
        summary.containment_violations != 0 ||
        !summary.final_inside_bounds) {
        return false;
    }
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_box_box_dynamic_runtime_summary_write(
    const BallRigid3DBoxBoxDynamicRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    size_t offset = 0;
    char line[2048];
    buffer[0] = '\0';
    int written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d half_a=(%.3f,%.3f,%.3f)m half_b=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name,
        summary->mode_name,
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_faces,
        summary->half_extents_a_m.x,
        summary->half_extents_a_m.y,
        summary->half_extents_a_m.z,
        summary->half_extents_b_m.x,
        summary->half_extents_b_m.y,
        summary->half_extents_b_m.z,
        summary->room_size_m.x,
        summary->room_size_m.y,
        summary->room_size_m.z,
        summary->restitution);
    if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(line, sizeof(line),
        "rigid3d_runtime_box_box_dynamic_coordinate_system=%s\n",
        summary->coordinate_system);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic_phases runtime_loop=%d box_box_contacts=%d box_orientation_integration=%d box_wall_contacts=%d bounds_readback=%d\n",
        summary->phase_runtime_loop,
        summary->phase_box_box_contacts,
        summary->phase_box_orientation_integration,
        summary->phase_box_wall_contacts,
        summary->phase_bounds_readback);
    if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic_contacts box_box_frames=%d box_box_contacts=%d box_box_responses=%d angular_responses=%d box_wall_contacts=%d box_wall_responses=%d box_angular_wall_responses=%d position_corrections=%d max_box_box_penetration=%.6fm total_box_box_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->box_box_contact_frames,
        summary->box_box_contacts,
        summary->box_box_response_events,
        summary->angular_response_events,
        summary->box_wall_contacts,
        summary->box_wall_response_events,
        summary->box_angular_wall_responses,
        summary->position_corrections,
        summary->max_box_box_penetration_m,
        summary->total_box_box_normal_impulse_kg_mps,
        summary->containment_violations);
    if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    const BallRigid3DBoxBoxDynamicContactSummary first = summary->first_box_box_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic_first_contact frame=%d bodies=%d/%d feature=%s points=%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) offset_a=(%.3f,%.3f,%.3f)m offset_b=(%.3f,%.3f,%.3f)m penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps angular_delta_a=(%.3f,%.3f,%.3f)radps angular_delta_b=(%.3f,%.3f,%.3f)radps\n",
        first.frame,
        first.body_a_id,
        first.body_b_id,
        first.feature_kind != NULL ? first.feature_kind : "none",
        first.manifold_point_count,
        first.contact_point_m.x,
        first.contact_point_m.y,
        first.contact_point_m.z,
        first.normal_from_b_to_a.x,
        first.normal_from_b_to_a.y,
        first.normal_from_b_to_a.z,
        first.offset_a_m.x,
        first.offset_a_m.y,
        first.offset_a_m.z,
        first.offset_b_m.x,
        first.offset_b_m.y,
        first.offset_b_m.z,
        first.penetration_m,
        first.normal_speed_before_mps,
        first.normal_speed_after_mps,
        first.normal_impulse_kg_mps,
        first.angular_delta_a_radps.x,
        first.angular_delta_a_radps.y,
        first.angular_delta_a_radps.z,
        first.angular_delta_b_radps.x,
        first.angular_delta_b_radps.y,
        first.angular_delta_b_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DBoxBoxDynamicRuntimeSample sample = summary->samples[i];
        written = snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_box_box_dynamic_sample[%d]=frame=%d center_distance=%.3fm max_speed=%.3fmps box_a=(%.3f,%.3f,%.3f)m av=(%.3f,%.3f,%.3f)mps aa=(%.3f,%.3f,%.3f)radps qa=(%.3f,%.3f,%.3f,%.3f) box_b=(%.3f,%.3f,%.3f)m bv=(%.3f,%.3f,%.3f)mps ba=(%.3f,%.3f,%.3f)radps qb=(%.3f,%.3f,%.3f,%.3f)\n",
            i,
            sample.frame,
            sample.center_distance_m,
            sample.max_speed_mps,
            sample.box_a_position_m.x,
            sample.box_a_position_m.y,
            sample.box_a_position_m.z,
            sample.box_a_velocity_mps.x,
            sample.box_a_velocity_mps.y,
            sample.box_a_velocity_mps.z,
            sample.box_a_angular_velocity_radps.x,
            sample.box_a_angular_velocity_radps.y,
            sample.box_a_angular_velocity_radps.z,
            sample.box_a_orientation.w,
            sample.box_a_orientation.x,
            sample.box_a_orientation.y,
            sample.box_a_orientation.z,
            sample.box_b_position_m.x,
            sample.box_b_position_m.y,
            sample.box_b_position_m.z,
            sample.box_b_velocity_mps.x,
            sample.box_b_velocity_mps.y,
            sample.box_b_velocity_mps.z,
            sample.box_b_angular_velocity_radps.x,
            sample.box_b_angular_velocity_radps.y,
            sample.box_b_angular_velocity_radps.z,
            sample.box_b_orientation.w,
            sample.box_b_orientation.x,
            sample.box_b_orientation.y,
            sample.box_b_orientation.z);
        if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic_final center_distance=%.3fm max_speed=%.3fmps max_angular_speed=%.3fradps box_a_orientation_delta=%.3f box_b_orientation_delta=%.3f inside=%d box_a=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps box_b=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps\n",
        summary->final_center_distance_m,
        summary->final_max_speed_mps,
        summary->final_max_angular_speed_radps,
        summary->box_a_orientation_delta,
        summary->box_b_orientation_delta,
        summary->final_inside_bounds,
        summary->box_a_final.id,
        summary->box_a_final.position_m.x,
        summary->box_a_final.position_m.y,
        summary->box_a_final.position_m.z,
        summary->box_a_final.velocity_mps.x,
        summary->box_a_final.velocity_mps.y,
        summary->box_a_final.velocity_mps.z,
        summary->box_a_final.angular_velocity_radps.x,
        summary->box_a_final.angular_velocity_radps.y,
        summary->box_a_final.angular_velocity_radps.z,
        summary->box_b_final.id,
        summary->box_b_final.position_m.x,
        summary->box_b_final.position_m.y,
        summary->box_b_final.position_m.z,
        summary->box_b_final.velocity_mps.x,
        summary->box_b_final.velocity_mps.y,
        summary->box_b_final.velocity_mps.z,
        summary->box_b_final.angular_velocity_radps.x,
        summary->box_b_final.angular_velocity_radps.y,
        summary->box_b_final.angular_velocity_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) || !box_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_box_dynamic_scope desktop_view=ready oriented_box_sat=ready clipped_face_manifolds=deferred generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->oriented_box_manifold_ready,
        summary->generalized_oriented_box_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return written >= 0 && (size_t)written < sizeof(line) &&
        box_box3d_append(buffer, buffer_size, &offset, line);
}
