#include "physics/rigid3d/rigid_sphere_rotating_box_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool sphere_rot_box3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool sphere_rot_box3d_finite(double value) {
    return isfinite(value);
}

static double sphere_rot_box3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 sphere_rot_box3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static double sphere_rot_box3d_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static BallCollisionVec3 sphere_rot_box3d_component_mul(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
}

static double sphere_rot_box3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double sphere_rot_box3d_angular_speed(BallCollisionVec3 angular_velocity) {
    return ball_collision_geometry_vec3_length(angular_velocity);
}

static BallCollisionQuat3D sphere_rot_box3d_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!sphere_rot_box3d_finite(length) || length <= 0.0) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D sphere_rot_box3d_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionQuat3D sphere_rot_box3d_quat_conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 sphere_rot_box3d_quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D normalized = sphere_rot_box3d_quat_normalize(q);
    const BallCollisionQuat3D vector_q = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D rotated =
        sphere_rot_box3d_quat_mul(sphere_rot_box3d_quat_mul(normalized, vector_q), sphere_rot_box3d_quat_conjugate(normalized));
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static BallCollisionVec3 sphere_rot_box3d_quat_inverse_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    return sphere_rot_box3d_quat_rotate(sphere_rot_box3d_quat_conjugate(q), v);
}

static bool sphere_rot_box3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "sphere_rotating_box_bounded_v1") == 0 ||
        strcmp(profile_name, "sphere_rotating_box_bounded_z_up_v2") == 0;
}

static bool sphere_rot_box3d_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "sphere_rotating_box_bounded_z_up_v2") == 0;
}

static BallCollisionVec3 sphere_rot_box3d_y_up_to_z_up(
    BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static double sphere_rot_box3d_clearance(const BallRigidBody3D* sphere, const BallRigidBody3D* box) {
    const BallCollisionVec3 local_center = sphere_rot_box3d_quat_inverse_rotate(
        box->orientation,
        ball_collision_geometry_vec3_sub(sphere->position_m, box->position_m));
    const BallCollisionVec3 h = box->shape.data.box.half_extents_m;
    const BallCollisionVec3 closest_local = ball_collision_vec3(
        sphere_rot_box3d_clamp(local_center.x, -h.x, h.x),
        sphere_rot_box3d_clamp(local_center.y, -h.y, h.y),
        sphere_rot_box3d_clamp(local_center.z, -h.z, h.z));
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(local_center, closest_local)) -
        sphere->shape.data.sphere.radius_m;
}

static bool sphere_rot_box3d_sphere_inside_bounds(const BallRigid3DSphereRotatingBoxRuntimeState* state) {
    const BallCollisionVec3 p = state->sphere.position_m;
    const double r = state->sphere_radius_m;
    return p.x >= state->bounds_min_m.x + r - 0.0000001 &&
        p.x <= state->bounds_max_m.x - r + 0.0000001 &&
        p.y >= state->bounds_min_m.y + r - 0.0000001 &&
        p.y <= state->bounds_max_m.y - r + 0.0000001 &&
        p.z >= state->bounds_min_m.z + r - 0.0000001 &&
        p.z <= state->bounds_max_m.z - r + 0.0000001;
}

static bool sphere_rot_box3d_all_inside_bounds(const BallRigid3DSphereRotatingBoxRuntimeState* state) {
    return sphere_rot_box3d_sphere_inside_bounds(state) &&
        state->box_runtime.containment_violations == 0;
}

static bool sphere_rot_box3d_resolve_sphere_wall_contacts(BallRigid3DSphereRotatingBoxRuntimeState* state) {
    int frame_had_contact = 0;
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = sphere_rot_box3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double limit = is_max_face ? bound - state->sphere_radius_m : bound + state->sphere_radius_m;
        const double position_component = sphere_rot_box3d_component(state->sphere.position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (!(penetration > 0.0)) {
            continue;
        }
        const double velocity_before = sphere_rot_box3d_component(state->sphere.velocity_mps, axis);
        const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
        double normal_impulse = 0.0;
        state->sphere.position_m = sphere_rot_box3d_set_component(state->sphere.position_m, axis, limit);
        if (normal_speed_before < 0.0) {
            const double velocity_after = -velocity_before * state->restitution;
            normal_impulse = -(1.0 + state->restitution) * normal_speed_before * state->sphere.mass_kg;
            state->sphere.velocity_mps = sphere_rot_box3d_set_component(state->sphere.velocity_mps, axis, velocity_after);
            state->sphere_wall_response_events += 1;
        }
        state->sphere_wall_contacts += 1;
        state->position_corrections += 1;
        state->total_sphere_wall_normal_impulse_kg_mps += normal_impulse;
        frame_had_contact = 1;
    }
    if (frame_had_contact) {
        state->sphere_wall_contact_frames += 1;
    }
    return ball_rigid_body_validate_3d(&state->sphere);
}

static bool sphere_rot_box3d_resolve_sphere_box(BallRigid3DSphereRotatingBoxRuntimeState* state) {
    BallRigidBody3D* sphere = &state->sphere;
    BallRigidBody3D* box = &state->box_runtime.body;
    const BallCollisionVec3 local_center = sphere_rot_box3d_quat_inverse_rotate(
        box->orientation,
        ball_collision_geometry_vec3_sub(sphere->position_m, box->position_m));
    const BallCollisionVec3 h = box->shape.data.box.half_extents_m;
    BallCollisionVec3 closest_local = ball_collision_vec3(
        sphere_rot_box3d_clamp(local_center.x, -h.x, h.x),
        sphere_rot_box3d_clamp(local_center.y, -h.y, h.y),
        sphere_rot_box3d_clamp(local_center.z, -h.z, h.z));
    BallCollisionVec3 local_delta = ball_collision_geometry_vec3_sub(local_center, closest_local);
    double local_distance = ball_collision_geometry_vec3_length(local_delta);

    if (local_distance <= 0.000001) {
        const double distances[3] = {h.x - fabs(local_center.x), h.y - fabs(local_center.y), h.z - fabs(local_center.z)};
        int axis = 0;
        if (distances[1] < distances[axis]) {
            axis = 1;
        }
        if (distances[2] < distances[axis]) {
            axis = 2;
        }
        const double sign = sphere_rot_box3d_component(local_center, axis) >= 0.0 ? 1.0 : -1.0;
        closest_local = sphere_rot_box3d_set_component(closest_local, axis, sphere_rot_box3d_component(h, axis) * sign);
        local_delta = ball_collision_vec3(0.0, 0.0, 0.0);
        local_delta = sphere_rot_box3d_set_component(local_delta, axis, sign);
        local_distance = 1.0;
    }

    const double penetration = sphere->shape.data.sphere.radius_m - local_distance;
    if (!(penetration > 0.0)) {
        return true;
    }

    const BallCollisionVec3 local_normal = ball_collision_geometry_vec3_scale(local_delta, 1.0 / local_distance);
    const BallCollisionVec3 normal = sphere_rot_box3d_quat_rotate(box->orientation, local_normal);
    const BallCollisionVec3 contact_point = ball_collision_geometry_vec3_add(
        box->position_m,
        sphere_rot_box3d_quat_rotate(box->orientation, closest_local));
    const BallCollisionVec3 r_box = ball_collision_geometry_vec3_sub(contact_point, box->position_m);
    const BallCollisionVec3 box_contact_velocity = ball_collision_geometry_vec3_add(
        box->velocity_mps,
        ball_collision_geometry_vec3_cross(box->angular_velocity_radps, r_box));
    const BallCollisionVec3 relative_velocity =
        ball_collision_geometry_vec3_sub(sphere->velocity_mps, box_contact_velocity);
    const double normal_speed_before = ball_collision_geometry_vec3_dot(relative_velocity, normal);
    const BallCollisionVec3 angular_before = box->angular_velocity_radps;
    double normal_impulse = 0.0;
    BallCollisionVec3 angular_delta = ball_collision_vec3(0.0, 0.0, 0.0);

    const BallCollisionVec3 r_cross_n = ball_collision_geometry_vec3_cross(r_box, normal);
    const BallCollisionVec3 angular_mass = sphere_rot_box3d_component_mul(box->inverse_inertia, r_cross_n);
    const double angular_term = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_cross(angular_mass, r_box),
        normal);
    const double inverse_mass_sum = sphere->inverse_mass + box->inverse_mass + angular_term;
    if (!(inverse_mass_sum > 0.0) || !sphere_rot_box3d_finite(inverse_mass_sum)) {
        return false;
    }

    if (normal_speed_before < 0.0) {
        normal_impulse = -(1.0 + state->restitution) * normal_speed_before / inverse_mass_sum;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
        sphere->velocity_mps = ball_collision_geometry_vec3_add(
            sphere->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, sphere->inverse_mass));
        box->velocity_mps = ball_collision_geometry_vec3_sub(
            box->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, box->inverse_mass));
        angular_delta = sphere_rot_box3d_component_mul(
            box->inverse_inertia,
            ball_collision_geometry_vec3_cross(r_box, ball_collision_geometry_vec3_scale(impulse, -1.0)));
        box->angular_velocity_radps = ball_collision_geometry_vec3_add(box->angular_velocity_radps, angular_delta);
        state->sphere_box_response_events += 1;
        if (sphere_rot_box3d_angular_speed(angular_delta) > 0.000001) {
            state->box_angular_response_events += 1;
        }
        state->total_sphere_box_normal_impulse_kg_mps += normal_impulse;
    }

    const double correction_sphere = penetration * sphere->inverse_mass / (sphere->inverse_mass + box->inverse_mass);
    const double correction_box = penetration * box->inverse_mass / (sphere->inverse_mass + box->inverse_mass);
    sphere->position_m = ball_collision_geometry_vec3_add(
        sphere->position_m,
        ball_collision_geometry_vec3_scale(normal, correction_sphere));
    box->position_m = ball_collision_geometry_vec3_sub(
        box->position_m,
        ball_collision_geometry_vec3_scale(normal, correction_box));

    const BallCollisionVec3 box_contact_velocity_after = ball_collision_geometry_vec3_add(
        box->velocity_mps,
        ball_collision_geometry_vec3_cross(box->angular_velocity_radps, r_box));
    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(sphere->velocity_mps, box_contact_velocity_after),
        normal);
    const BallRigid3DSphereRotatingBoxContactSummary contact = {
        .frame = state->frame,
        .sphere_body_id = sphere->id,
        .box_body_id = box->id,
        .contact_point_m = contact_point,
        .normal_from_box_to_sphere = normal,
        .box_contact_offset_m = r_box,
        .penetration_m = penetration,
        .normal_speed_before_mps = normal_speed_before,
        .normal_speed_after_mps = normal_speed_after,
        .normal_impulse_kg_mps = normal_impulse,
        .box_angular_before_radps = angular_before,
        .box_angular_after_radps = box->angular_velocity_radps,
        .box_angular_delta_radps = angular_delta,
    };

    state->sphere_box_contacts += 1;
    state->position_corrections += 1;
    if (penetration > state->max_sphere_box_penetration_m) {
        state->max_sphere_box_penetration_m = penetration;
    }
    if (state->sphere_box_contacts == 1) {
        state->first_sphere_box_contact = contact;
    }
    state->last_sphere_box_contact = contact;
    return ball_rigid_body_validate_3d(sphere) && ball_rigid_body_validate_3d(box);
}

bool ball_rigid3d_sphere_rotating_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DSphereRotatingBoxRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }
    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "sphere_rotating_box_bounded_z_up_v2";
    if (!sphere_rot_box3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = sphere_rot_box3d_profile_is_z_up(resolved_profile);

    BallRigid3DSphereRotatingBoxRuntimeState state = {
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .sphere_radius_m = 0.220,
        .restitution = 0.860,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.5)
                            : ball_collision_vec3(0.0, -3.5, 0.0),
    };
    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_init(
            z_up ? "rotating_dynamic_box_bounded_z_up_v2"
                 : "rotating_dynamic_box_bounded_v1",
            &state.box_runtime)) {
        return false;
    }
    state.dt_s = state.box_runtime.dt_s;
    state.room_size_m = state.box_runtime.room_size_m;
    state.bounds_min_m = state.box_runtime.bounds_min_m;
    state.bounds_max_m = state.box_runtime.bounds_max_m;

    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(state.restitution, 0.0);
    if (!ball_rigid_body_init_dynamic_3d(
            &state.sphere,
            9301,
            ball_collision_shape_3d_sphere(state.sphere_radius_m),
            z_up ? sphere_rot_box3d_y_up_to_z_up(
                       ball_collision_vec3(-1.860, 1.090, -0.900))
                 : ball_collision_vec3(-1.860, 1.090, -0.900),
            z_up ? sphere_rot_box3d_y_up_to_z_up(
                       ball_collision_vec3(2.450, 0.100, 0.680))
                 : ball_collision_vec3(2.450, 0.100, 0.680),
            0.850,
            material)) {
        return false;
    }
    state.sphere_initial = state.sphere;
    *out_state = state;
    return true;
}

bool ball_rigid3d_sphere_rotating_box_runtime_state_step(BallRigid3DSphereRotatingBoxRuntimeState* state) {
    if (state == NULL || !ball_rigid_body_validate_3d(&state->sphere)) {
        return false;
    }
    if (state->gravity_enabled) {
        state->sphere.velocity_mps = ball_collision_geometry_vec3_add(
            state->sphere.velocity_mps,
            ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s));
        state->gravity_integration_frames += 1;
    }
    state->sphere.position_m = ball_collision_geometry_vec3_add(
        state->sphere.position_m,
        ball_collision_geometry_vec3_scale(state->sphere.velocity_mps, state->dt_s));

    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_step(&state->box_runtime)) {
        return false;
    }
    state->frame = state->box_runtime.frame;

    const int contacts_before = state->sphere_box_contacts;
    if (!sphere_rot_box3d_resolve_sphere_box(state)) {
        return false;
    }
    if (state->sphere_box_contacts > contacts_before) {
        state->sphere_box_contact_frames += 1;
    }
    if (!sphere_rot_box3d_resolve_sphere_wall_contacts(state)) {
        return false;
    }
    if (!sphere_rot_box3d_all_inside_bounds(state)) {
        state->containment_violations += 1;
    }
    return true;
}

static double sphere_rot_box3d_max_speed(const BallRigid3DSphereRotatingBoxRuntimeState* state) {
    const double sphere_speed = sphere_rot_box3d_speed(&state->sphere);
    const double box_speed = sphere_rot_box3d_speed(&state->box_runtime.body);
    return sphere_speed > box_speed ? sphere_speed : box_speed;
}

static void sphere_rot_box3d_store_sample(
    const BallRigid3DSphereRotatingBoxRuntimeState* state,
    BallRigid3DSphereRotatingBoxRuntimeSample* sample) {
    sample->frame = state->frame;
    sample->sphere_position_m = state->sphere.position_m;
    sample->sphere_velocity_mps = state->sphere.velocity_mps;
    sample->box_position_m = state->box_runtime.body.position_m;
    sample->box_velocity_mps = state->box_runtime.body.velocity_mps;
    sample->box_angular_velocity_radps = state->box_runtime.body.angular_velocity_radps;
    sample->box_orientation = state->box_runtime.body.orientation;
    sample->sphere_box_clearance_m = sphere_rot_box3d_clearance(&state->sphere, &state->box_runtime.body);
    sample->max_speed_mps = sphere_rot_box3d_max_speed(state);
}

bool ball_rigid3d_sphere_rotating_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DSphereRotatingBoxRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    BallRigid3DSphereRotatingBoxRuntimeState state;
    if (!ball_rigid3d_sphere_rotating_box_runtime_state_init(profile_name, &state)) {
        return false;
    }

    BallRigid3DSphereRotatingBoxRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = sphere_rot_box3d_profile_is_z_up(state.profile_name)
            ? "rigid3d_runtime_sphere_rotating_box_bounded_z_up_v2"
            : "rigid3d_runtime_sphere_rotating_box_bounded_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_rotating_box_contacts = 1,
        .phase_box_orientation_integration = 1,
        .phase_box_wall_contacts = 1,
        .phase_sphere_wall_contacts = 1,
        .phase_bounds_readback = 1,
        .frames = 240,
        .dt_s = state.dt_s,
        .body_count = 8,
        .dynamic_bodies = 2,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .sphere_radius_m = state.sphere_radius_m,
        .box_half_extents_m = state.box_runtime.half_extents_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .dynamic_box_box_deferred = 1,
        .generalized_oriented_box_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .sphere_initial = state.sphere_initial,
        .box_initial = state.box_runtime.body_initial,
    };

    const int sample_frames[BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    int next_sample = 0;
    sphere_rot_box3d_store_sample(&state, &summary.samples[next_sample++]);
    for (int frame = 0; frame < summary.frames; ++frame) {
        if (!ball_rigid3d_sphere_rotating_box_runtime_state_step(&state) || state.frame > summary.frames) {
            return false;
        }
        if (next_sample < BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT &&
            state.frame == sample_frames[next_sample]) {
            sphere_rot_box3d_store_sample(&state, &summary.samples[next_sample++]);
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.sphere_box_contacts = state.sphere_box_contacts;
    summary.sphere_box_contact_frames = state.sphere_box_contact_frames;
    summary.sphere_box_response_events = state.sphere_box_response_events;
    summary.box_angular_response_events = state.box_angular_response_events;
    summary.sphere_wall_contacts = state.sphere_wall_contacts;
    summary.sphere_wall_response_events = state.sphere_wall_response_events;
    summary.sphere_wall_contact_frames = state.sphere_wall_contact_frames;
    summary.box_wall_contacts = state.box_runtime.wall_contacts;
    summary.box_wall_response_events = state.box_runtime.wall_response_events;
    summary.box_angular_wall_responses = state.box_runtime.angular_response_events;
    summary.position_corrections = state.position_corrections + state.box_runtime.position_corrections;
    summary.containment_violations = state.containment_violations;
    summary.max_sphere_box_penetration_m = state.max_sphere_box_penetration_m;
    summary.total_sphere_box_normal_impulse_kg_mps = state.total_sphere_box_normal_impulse_kg_mps;
    summary.total_sphere_wall_normal_impulse_kg_mps = state.total_sphere_wall_normal_impulse_kg_mps;
    summary.final_sphere_box_clearance_m = sphere_rot_box3d_clearance(&state.sphere, &state.box_runtime.body);
    summary.final_max_speed_mps = sphere_rot_box3d_max_speed(&state);
    summary.final_box_angular_speed_radps = sphere_rot_box3d_angular_speed(state.box_runtime.body.angular_velocity_radps);
    summary.box_orientation_delta = ball_collision_geometry_vec3_length(ball_collision_vec3(
        state.box_runtime.body.orientation.x - state.box_runtime.body_initial.orientation.x,
        state.box_runtime.body.orientation.y - state.box_runtime.body_initial.orientation.y,
        state.box_runtime.body.orientation.z - state.box_runtime.body_initial.orientation.z));
    summary.final_inside_bounds = sphere_rot_box3d_all_inside_bounds(&state) ? 1 : 0;
    summary.sphere_final = state.sphere;
    summary.box_final = state.box_runtime.body;
    summary.first_sphere_box_contact = state.first_sphere_box_contact;
    summary.last_sphere_box_contact = state.last_sphere_box_contact;

    if (next_sample != BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT ||
        summary.sphere_box_contacts < 1 ||
        summary.sphere_box_response_events < 1 ||
        summary.box_angular_response_events < 1 ||
        summary.box_wall_contacts < 1 ||
        summary.box_angular_wall_responses < 1 ||
        summary.containment_violations != 0 ||
        summary.final_inside_bounds != 1 ||
        summary.box_orientation_delta <= 0.050) {
        return false;
    }
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_sphere_rotating_box_runtime_summary_write(
    const BallRigid3DSphereRotatingBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    size_t offset = 0;
    char line[2048];
    int written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d sphere_radius=%.3fm box_half=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name,
        summary->mode_name,
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_faces,
        summary->sphere_radius_m,
        summary->box_half_extents_m.x,
        summary->box_half_extents_m.y,
        summary->box_half_extents_m.z,
        summary->room_size_m.x,
        summary->room_size_m.y,
        summary->room_size_m.z,
        summary->restitution);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(line, sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_coordinate_system=%s\n",
        summary->coordinate_system);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_phases runtime_loop=%d sphere_rotating_box_contacts=%d box_orientation_integration=%d box_wall_contacts=%d sphere_wall_contacts=%d bounds_readback=%d\n",
        summary->phase_runtime_loop,
        summary->phase_sphere_rotating_box_contacts,
        summary->phase_box_orientation_integration,
        summary->phase_box_wall_contacts,
        summary->phase_sphere_wall_contacts,
        summary->phase_bounds_readback);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_contacts sphere_box_frames=%d sphere_box_contacts=%d sphere_box_responses=%d box_angular_responses=%d sphere_wall_frames=%d sphere_wall_contacts=%d sphere_wall_responses=%d box_wall_contacts=%d box_wall_responses=%d box_angular_wall_responses=%d position_corrections=%d max_sphere_box_penetration=%.6fm total_sphere_box_impulse=%.3fkg_mps total_sphere_wall_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->sphere_box_contact_frames,
        summary->sphere_box_contacts,
        summary->sphere_box_response_events,
        summary->box_angular_response_events,
        summary->sphere_wall_contact_frames,
        summary->sphere_wall_contacts,
        summary->sphere_wall_response_events,
        summary->box_wall_contacts,
        summary->box_wall_response_events,
        summary->box_angular_wall_responses,
        summary->position_corrections,
        summary->max_sphere_box_penetration_m,
        summary->total_sphere_box_normal_impulse_kg_mps,
        summary->total_sphere_wall_normal_impulse_kg_mps,
        summary->containment_violations);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DSphereRotatingBoxContactSummary first = summary->first_sphere_box_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_first_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m offset=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps box_angular_before=(%.3f,%.3f,%.3f)radps box_angular_after=(%.3f,%.3f,%.3f)radps box_angular_delta=(%.3f,%.3f,%.3f)radps\n",
        first.frame,
        first.sphere_body_id,
        first.box_body_id,
        first.contact_point_m.x,
        first.contact_point_m.y,
        first.contact_point_m.z,
        first.box_contact_offset_m.x,
        first.box_contact_offset_m.y,
        first.box_contact_offset_m.z,
        first.normal_from_box_to_sphere.x,
        first.normal_from_box_to_sphere.y,
        first.normal_from_box_to_sphere.z,
        first.penetration_m,
        first.normal_speed_before_mps,
        first.normal_speed_after_mps,
        first.normal_impulse_kg_mps,
        first.box_angular_before_radps.x,
        first.box_angular_before_radps.y,
        first.box_angular_before_radps.z,
        first.box_angular_after_radps.x,
        first.box_angular_after_radps.y,
        first.box_angular_after_radps.z,
        first.box_angular_delta_radps.x,
        first.box_angular_delta_radps.y,
        first.box_angular_delta_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DSphereRotatingBoxContactSummary last = summary->last_sphere_box_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_last_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m offset=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps box_angular_before=(%.3f,%.3f,%.3f)radps box_angular_after=(%.3f,%.3f,%.3f)radps box_angular_delta=(%.3f,%.3f,%.3f)radps\n",
        last.frame,
        last.sphere_body_id,
        last.box_body_id,
        last.contact_point_m.x,
        last.contact_point_m.y,
        last.contact_point_m.z,
        last.box_contact_offset_m.x,
        last.box_contact_offset_m.y,
        last.box_contact_offset_m.z,
        last.normal_from_box_to_sphere.x,
        last.normal_from_box_to_sphere.y,
        last.normal_from_box_to_sphere.z,
        last.penetration_m,
        last.normal_speed_before_mps,
        last.normal_speed_after_mps,
        last.normal_impulse_kg_mps,
        last.box_angular_before_radps.x,
        last.box_angular_before_radps.y,
        last.box_angular_before_radps.z,
        last.box_angular_after_radps.x,
        last.box_angular_after_radps.y,
        last.box_angular_after_radps.z,
        last.box_angular_delta_radps.x,
        last.box_angular_delta_radps.y,
        last.box_angular_delta_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DSphereRotatingBoxRuntimeSample sample = summary->samples[i];
        written = snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_sphere_rotating_box_sample[%d]=frame=%d clearance=%.3fm max_speed=%.3fmps sphere=(%.3f,%.3f,%.3f)m sv=(%.3f,%.3f,%.3f)mps box=(%.3f,%.3f,%.3f)m bv=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps orient=(%.3f,%.3f,%.3f,%.3f)\n",
            i,
            sample.frame,
            sample.sphere_box_clearance_m,
            sample.max_speed_mps,
            sample.sphere_position_m.x,
            sample.sphere_position_m.y,
            sample.sphere_position_m.z,
            sample.sphere_velocity_mps.x,
            sample.sphere_velocity_mps.y,
            sample.sphere_velocity_mps.z,
            sample.box_position_m.x,
            sample.box_position_m.y,
            sample.box_position_m.z,
            sample.box_velocity_mps.x,
            sample.box_velocity_mps.y,
            sample.box_velocity_mps.z,
            sample.box_angular_velocity_radps.x,
            sample.box_angular_velocity_radps.y,
            sample.box_angular_velocity_radps.z,
            sample.box_orientation.w,
            sample.box_orientation.x,
            sample.box_orientation.y,
            sample.box_orientation.z);
        if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_final clearance=%.3fm max_speed=%.3fmps box_angular_speed=%.3fradps box_orientation_delta=%.3f inside=%d sphere_body=%d sphere_pos=(%.3f,%.3f,%.3f)m sphere_vel=(%.3f,%.3f,%.3f)mps box_body=%d box_pos=(%.3f,%.3f,%.3f)m box_vel=(%.3f,%.3f,%.3f)mps box_angular=(%.3f,%.3f,%.3f)radps box_orient=(%.3f,%.3f,%.3f,%.3f)\n",
        summary->final_sphere_box_clearance_m,
        summary->final_max_speed_mps,
        summary->final_box_angular_speed_radps,
        summary->box_orientation_delta,
        summary->final_inside_bounds,
        summary->sphere_final.id,
        summary->sphere_final.position_m.x,
        summary->sphere_final.position_m.y,
        summary->sphere_final.position_m.z,
        summary->sphere_final.velocity_mps.x,
        summary->sphere_final.velocity_mps.y,
        summary->sphere_final.velocity_mps.z,
        summary->box_final.id,
        summary->box_final.position_m.x,
        summary->box_final.position_m.y,
        summary->box_final.position_m.z,
        summary->box_final.velocity_mps.x,
        summary->box_final.velocity_mps.y,
        summary->box_final.velocity_mps.z,
        summary->box_final.angular_velocity_radps.x,
        summary->box_final.angular_velocity_radps.y,
        summary->box_final.angular_velocity_radps.z,
        summary->box_final.orientation.w,
        summary->box_final.orientation.x,
        summary->box_final.orientation.y,
        summary->box_final.orientation.z);
    if (written < 0 || (size_t)written >= sizeof(line) || !sphere_rot_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_rotating_box_scope desktop_view=ready dynamic_box_box=deferred generalized_oriented_box=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->dynamic_box_box_deferred,
        summary->generalized_oriented_box_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return written >= 0 && (size_t)written < sizeof(line) &&
        sphere_rot_box3d_append(buffer, buffer_size, &offset, line);
}
