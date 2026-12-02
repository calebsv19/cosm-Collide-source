#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool rotating_box3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool rotating_box3d_finite(double value) {
    return isfinite(value);
}

static double rotating_box3d_display_zero(double value) {
    return fabs(value) < 0.0000005 ? 0.0 : value;
}

static const char* rotating_box3d_face_name(int face_index) {
    static const char* names[6] = {"x_min", "x_max", "y_min", "y_max", "z_min", "z_max"};
    if (face_index < 0 || face_index >= 6) {
        return "invalid";
    }
    return names[face_index];
}

static double rotating_box3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 rotating_box3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static BallCollisionVec3 rotating_box3d_component_mul(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
}

static double rotating_box3d_min_double(double lhs, double rhs) {
    return lhs < rhs ? lhs : rhs;
}

static double rotating_box3d_effective_restitution(double configured_restitution, double normal_speed_before) {
    const double impact_speed = -normal_speed_before;
    if (!(impact_speed > 0.0)) {
        return 0.0;
    }
    if (impact_speed < 0.300) {
        return 0.0;
    }
    if (impact_speed < 0.900) {
        return configured_restitution * 0.350;
    }
    return configured_restitution;
}

static BallCollisionVec3 rotating_box3d_face_normal(int face_index) {
    switch (face_index) {
        case 0:
            return ball_collision_vec3(1.0, 0.0, 0.0);
        case 1:
            return ball_collision_vec3(-1.0, 0.0, 0.0);
        case 2:
            return ball_collision_vec3(0.0, 1.0, 0.0);
        case 3:
            return ball_collision_vec3(0.0, -1.0, 0.0);
        case 4:
            return ball_collision_vec3(0.0, 0.0, 1.0);
        case 5:
            return ball_collision_vec3(0.0, 0.0, -1.0);
        default:
            return ball_collision_vec3(0.0, 0.0, 0.0);
    }
}

static double rotating_box3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double rotating_box3d_angular_speed(BallCollisionVec3 angular_velocity) {
    return ball_collision_geometry_vec3_length(angular_velocity);
}

static BallCollisionQuat3D rotating_box3d_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!rotating_box3d_finite(length) || length <= 0.0) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D rotating_box3d_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionQuat3D rotating_box3d_quat_conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 rotating_box3d_quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D normalized = rotating_box3d_quat_normalize(q);
    const BallCollisionQuat3D vector_q = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D rotated =
        rotating_box3d_quat_mul(rotating_box3d_quat_mul(normalized, vector_q), rotating_box3d_quat_conjugate(normalized));
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static BallCollisionQuat3D rotating_box3d_integrate_orientation(
    BallCollisionQuat3D orientation,
    BallCollisionVec3 angular_velocity,
    double dt_s) {
    const double angular_speed = rotating_box3d_angular_speed(angular_velocity);
    if (!(angular_speed > 0.0) || !rotating_box3d_finite(angular_speed)) {
        return rotating_box3d_quat_normalize(orientation);
    }
    const double angle = angular_speed * dt_s;
    const double half_angle = angle * 0.5;
    const double s = sin(half_angle) / angular_speed;
    const BallCollisionQuat3D delta = {
        cos(half_angle),
        angular_velocity.x * s,
        angular_velocity.y * s,
        angular_velocity.z * s};
    return rotating_box3d_quat_normalize(rotating_box3d_quat_mul(delta, orientation));
}

static void rotating_box3d_corners(const BallRigidBody3D* body, BallCollisionVec3 corners[8]) {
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
                    rotating_box3d_quat_rotate(body->orientation, local));
            }
        }
    }
}

static double rotating_box3d_min_corner_clearance(
    const BallRigidBody3D* body,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max) {
    BallCollisionVec3 corners[8];
    rotating_box3d_corners(body, corners);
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

static bool rotating_box3d_inside_bounds(
    const BallRigidBody3D* body,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max) {
    return rotating_box3d_min_corner_clearance(body, bounds_min, bounds_max) >= -0.0000001;
}

static int rotating_box3d_distinct_face_count(const int face_contacts[6]) {
    int count = 0;
    for (int i = 0; i < 6; ++i) {
        if (face_contacts[i] > 0) {
            count += 1;
        }
    }
    return count;
}

static int rotating_box3d_axis_coverage(const int face_contacts[6]) {
    int count = 0;
    for (int axis = 0; axis < 3; ++axis) {
        if (face_contacts[axis * 2] > 0 || face_contacts[axis * 2 + 1] > 0) {
            count += 1;
        }
    }
    return count;
}

static bool rotating_box3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "rotating_dynamic_box_bounded_v1") == 0 ||
        strcmp(profile_name, "rotating_dynamic_box_bounded_z_up_v2") == 0;
}

static bool rotating_box3d_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "rotating_dynamic_box_bounded_z_up_v2") == 0;
}

static BallCollisionVec3 rotating_box3d_y_up_to_z_up(
    BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

bool ball_rigid3d_rotating_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DRotatingDynamicBoxRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "rotating_dynamic_box_bounded_z_up_v2";
    if (!rotating_box3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = rotating_box3d_profile_is_z_up(resolved_profile);

    const double dt_s = 1.0 / 60.0;
    const double restitution = 0.82;
    const double mass_kg = 2.4;
    const BallCollisionVec3 half_extents = z_up
        ? ball_collision_vec3(0.500, 0.340, 0.260)
        : ball_collision_vec3(0.500, 0.260, 0.340);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D shape = ball_collision_shape_3d_box(half_extents);

    BallRigid3DRotatingDynamicBoxRuntimeState state = {
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .dt_s = dt_s,
        .room_size_m = z_up ? ball_collision_vec3(4.0, 4.0, 3.0)
                            : ball_collision_vec3(4.0, 3.0, 4.0),
        .bounds_min_m = z_up ? ball_collision_vec3(-2.0, -2.0, 0.0)
                            : ball_collision_vec3(-2.0, 0.0, -2.0),
        .bounds_max_m = z_up ? ball_collision_vec3(2.0, 2.0, 3.0)
                            : ball_collision_vec3(2.0, 3.0, 2.0),
        .half_extents_m = half_extents,
        .restitution = restitution,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.500)
                            : ball_collision_vec3(0.0, -3.500, 0.0),
    };

    if (!ball_rigid_body_init_dynamic_3d(
            &state.body,
            9201,
            shape,
            z_up ? rotating_box3d_y_up_to_z_up(
                       ball_collision_vec3(-1.100, 1.050, -0.850))
                 : ball_collision_vec3(-1.100, 1.050, -0.850),
            z_up ? rotating_box3d_y_up_to_z_up(
                       ball_collision_vec3(1.000, -0.250, 0.820))
                 : ball_collision_vec3(1.000, -0.250, 0.820),
            mass_kg,
            material)) {
        return false;
    }
    state.body.angular_velocity_radps = z_up
        ? rotating_box3d_y_up_to_z_up(
              ball_collision_vec3(1.050, 0.550, -0.800))
        : ball_collision_vec3(1.050, 0.550, -0.800);
    state.body_initial = state.body;
    state.max_angular_speed_radps = rotating_box3d_angular_speed(state.body.angular_velocity_radps);
    state.max_orientation_vector_length = ball_collision_geometry_vec3_length(ball_collision_vec3(
        state.body.orientation.x,
        state.body.orientation.y,
        state.body.orientation.z));
    *out_state = state;
    return true;
}

static bool rotating_box3d_resolve_wall_contacts(BallRigid3DRotatingDynamicBoxRuntimeState* state) {
    int frame_had_wall_contact = 0;
    int contacts_this_frame = 0;
    double max_abs_normal_speed_this_frame = 0.0;
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = rotating_box3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        BallCollisionVec3 corners[8];
        rotating_box3d_corners(&state->body, corners);

        double worst_penetration = 0.0;
        BallCollisionVec3 contact_point = corners[0];
        for (int i = 0; i < 8; ++i) {
            const double coordinate = rotating_box3d_component(corners[i], axis);
            const double penetration = is_max_face ? coordinate - bound : bound - coordinate;
            if (penetration > worst_penetration) {
                worst_penetration = penetration;
                contact_point = corners[i];
            }
        }
        if (!(worst_penetration > 0.0)) {
            continue;
        }

        const BallCollisionVec3 normal = rotating_box3d_face_normal(face);
        const BallCollisionVec3 r = ball_collision_geometry_vec3_sub(contact_point, state->body.position_m);
        const BallCollisionVec3 contact_velocity = ball_collision_geometry_vec3_add(
            state->body.velocity_mps,
            ball_collision_geometry_vec3_cross(state->body.angular_velocity_radps, r));
        const double normal_speed_before = ball_collision_geometry_vec3_dot(contact_velocity, normal);
        const BallCollisionVec3 angular_before = state->body.angular_velocity_radps;
        double normal_impulse = 0.0;
        double tangential_damping_impulse = 0.0;
        double effective_mass = 0.0;
        double restitution_used = 0.0;
        BallCollisionVec3 angular_delta = ball_collision_vec3(0.0, 0.0, 0.0);

        if (normal_speed_before < 0.0) {
            const BallCollisionVec3 r_cross_n = ball_collision_geometry_vec3_cross(r, normal);
            const BallCollisionVec3 angular_mass = rotating_box3d_component_mul(state->body.inverse_inertia, r_cross_n);
            const double angular_term = ball_collision_geometry_vec3_dot(
                ball_collision_geometry_vec3_cross(angular_mass, r),
                normal);
            const double inverse_mass_sum = state->body.inverse_mass + angular_term;
            if (!(inverse_mass_sum > 0.0) || !rotating_box3d_finite(inverse_mass_sum)) {
                return false;
            }
            effective_mass = 1.0 / inverse_mass_sum;
            restitution_used = rotating_box3d_effective_restitution(state->restitution, normal_speed_before);
            normal_impulse = -(1.0 + restitution_used) * normal_speed_before * effective_mass;
            const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
            state->body.velocity_mps = ball_collision_geometry_vec3_add(
                state->body.velocity_mps,
                ball_collision_geometry_vec3_scale(impulse, state->body.inverse_mass));
            angular_delta = rotating_box3d_component_mul(
                state->body.inverse_inertia,
                ball_collision_geometry_vec3_cross(r, impulse));
            state->body.angular_velocity_radps =
                ball_collision_geometry_vec3_add(state->body.angular_velocity_radps, angular_delta);
            state->wall_response_events += 1;
            if (rotating_box3d_angular_speed(angular_delta) > 0.000001) {
                state->angular_response_events += 1;
            }

            const double impact_speed = -normal_speed_before;
            const BallCollisionVec3 contact_velocity_after_normal = ball_collision_geometry_vec3_add(
                state->body.velocity_mps,
                ball_collision_geometry_vec3_cross(state->body.angular_velocity_radps, r));
            const double normal_speed_after_normal =
                ball_collision_geometry_vec3_dot(contact_velocity_after_normal, normal);
            const BallCollisionVec3 tangential_velocity = ball_collision_geometry_vec3_sub(
                contact_velocity_after_normal,
                ball_collision_geometry_vec3_scale(normal, normal_speed_after_normal));
            const double tangent_speed = ball_collision_geometry_vec3_length(tangential_velocity);
            if (impact_speed < 0.900 && tangent_speed > 0.020 && normal_impulse > 0.0) {
                const double damping_scale = 0.180;
                const double friction_cap = normal_impulse * 0.320;
                const double requested_impulse = tangent_speed * effective_mass * damping_scale;
                const double tangent_impulse_magnitude = rotating_box3d_min_double(requested_impulse, friction_cap);
                if (tangent_impulse_magnitude > 0.000001) {
                    const BallCollisionVec3 tangent_dir =
                        ball_collision_geometry_vec3_scale(tangential_velocity, -1.0 / tangent_speed);
                    const BallCollisionVec3 tangent_impulse =
                        ball_collision_geometry_vec3_scale(tangent_dir, tangent_impulse_magnitude);
                    const BallCollisionVec3 tangent_angular_delta = rotating_box3d_component_mul(
                        state->body.inverse_inertia,
                        ball_collision_geometry_vec3_cross(r, tangent_impulse));
                    state->body.velocity_mps = ball_collision_geometry_vec3_add(
                        state->body.velocity_mps,
                        ball_collision_geometry_vec3_scale(tangent_impulse, state->body.inverse_mass));
                    state->body.angular_velocity_radps =
                        ball_collision_geometry_vec3_add(state->body.angular_velocity_radps, tangent_angular_delta);
                    angular_delta = ball_collision_geometry_vec3_add(angular_delta, tangent_angular_delta);
                    tangential_damping_impulse = tangent_impulse_magnitude;
                    state->tangent_damping_events += 1;
                    state->total_tangent_damping_impulse_kg_mps += tangent_impulse_magnitude;
                }
            }
        }

        state->body.position_m = rotating_box3d_set_component(
            state->body.position_m,
            axis,
            rotating_box3d_component(state->body.position_m, axis) +
                rotating_box3d_component(normal, axis) * worst_penetration);

        const BallCollisionVec3 contact_velocity_after = ball_collision_geometry_vec3_add(
            state->body.velocity_mps,
            ball_collision_geometry_vec3_cross(state->body.angular_velocity_radps, r));
        const double normal_speed_after = ball_collision_geometry_vec3_dot(contact_velocity_after, normal);
        const BallRigid3DRotatingDynamicBoxWallContactSummary contact = {
            .frame = state->frame,
            .body_id = state->body.id,
            .face_name = rotating_box3d_face_name(face),
            .normal = normal,
            .contact_point_m = contact_point,
            .contact_offset_m = r,
            .penetration_m = worst_penetration,
            .velocity_after_mps = state->body.velocity_mps,
            .angular_before_radps = angular_before,
            .angular_after_radps = state->body.angular_velocity_radps,
            .angular_delta_radps = angular_delta,
            .normal_speed_before_mps = normal_speed_before,
            .normal_speed_after_mps = normal_speed_after,
            .effective_mass_kg = effective_mass,
            .normal_impulse_kg_mps = normal_impulse,
            .tangential_damping_impulse_kg_mps = tangential_damping_impulse,
            .restitution_used = restitution_used,
        };

        state->wall_contacts += 1;
        contacts_this_frame += 1;
        state->position_corrections += 1;
        state->total_wall_normal_impulse_kg_mps += normal_impulse;
        state->face_contacts[face] += 1;
        if (fabs(normal_speed_before) > max_abs_normal_speed_this_frame) {
            max_abs_normal_speed_this_frame = fabs(normal_speed_before);
        }
        if (worst_penetration > state->max_wall_penetration_m) {
            state->max_wall_penetration_m = worst_penetration;
        }
        if (state->wall_contacts == 1) {
            state->first_wall_contact = contact;
        }
        state->last_wall_contact = contact;
        frame_had_wall_contact = 1;
    }

    if (frame_had_wall_contact) {
        state->wall_contact_frames += 1;
        if (contacts_this_frame > state->max_faces_per_contact_frame) {
            state->max_faces_per_contact_frame = contacts_this_frame;
        }
        if (contacts_this_frame >= 2) {
            state->multi_face_contact_frames += 1;
        }
        if (contacts_this_frame == 2) {
            state->edge_contact_frames += 1;
        } else if (contacts_this_frame >= 3) {
            state->corner_contact_frames += 1;
        }
        if ((contacts_this_frame >= 2 && max_abs_normal_speed_this_frame < 0.900) ||
            (contacts_this_frame == 1 && max_abs_normal_speed_this_frame < 0.300)) {
            state->jitter_candidate_frames += 1;
        }
        if (contacts_this_frame >= 2 || max_abs_normal_speed_this_frame < 0.900) {
            state->body.angular_velocity_radps =
                ball_collision_geometry_vec3_scale(state->body.angular_velocity_radps, 0.992);
            state->angular_damping_events += 1;
        }
    }
    return true;
}

bool ball_rigid3d_rotating_dynamic_box_runtime_state_step(BallRigid3DRotatingDynamicBoxRuntimeState* state) {
    if (state == NULL || !ball_rigid_body_validate_3d(&state->body)) {
        return false;
    }

    if (state->gravity_enabled) {
        const BallCollisionVec3 delta_v =
            ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s);
        state->body.velocity_mps = ball_collision_geometry_vec3_add(state->body.velocity_mps, delta_v);
        state->gravity_integration_frames += 1;
    }

    state->body.position_m = ball_collision_geometry_vec3_add(
        state->body.position_m,
        ball_collision_geometry_vec3_scale(state->body.velocity_mps, state->dt_s));
    state->body.orientation = rotating_box3d_integrate_orientation(
        state->body.orientation,
        state->body.angular_velocity_radps,
        state->dt_s);
    state->orientation_integration_frames += 1;
    state->frame += 1;

    if (!rotating_box3d_resolve_wall_contacts(state)) {
        return false;
    }

    const double angular_speed = rotating_box3d_angular_speed(state->body.angular_velocity_radps);
    if (angular_speed > state->max_angular_speed_radps) {
        state->max_angular_speed_radps = angular_speed;
    }
    const double orientation_vector_length = ball_collision_geometry_vec3_length(ball_collision_vec3(
        state->body.orientation.x,
        state->body.orientation.y,
        state->body.orientation.z));
    if (orientation_vector_length > state->max_orientation_vector_length) {
        state->max_orientation_vector_length = orientation_vector_length;
    }
    if (!rotating_box3d_inside_bounds(&state->body, state->bounds_min_m, state->bounds_max_m)) {
        state->containment_violations += 1;
    }
    return ball_rigid_body_validate_3d(&state->body);
}

static void rotating_box3d_store_sample(
    const BallRigid3DRotatingDynamicBoxRuntimeState* state,
    BallRigid3DRotatingDynamicBoxRuntimeSample* sample) {
    sample->frame = state->frame;
    sample->position_m = state->body.position_m;
    sample->velocity_mps = state->body.velocity_mps;
    sample->angular_velocity_radps = state->body.angular_velocity_radps;
    sample->orientation = state->body.orientation;
    sample->min_corner_clearance_m =
        rotating_box3d_min_corner_clearance(&state->body, state->bounds_min_m, state->bounds_max_m);
    sample->max_angular_speed_radps = state->max_angular_speed_radps;
}

bool ball_rigid3d_rotating_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DRotatingDynamicBoxRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DRotatingDynamicBoxRuntimeState state;
    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_init(profile_name, &state)) {
        return false;
    }

    BallRigid3DRotatingDynamicBoxRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = rotating_box3d_profile_is_z_up(state.profile_name)
            ? "rigid3d_runtime_rotating_dynamic_box_bounded_z_up_v2"
            : "rigid3d_runtime_rotating_dynamic_box_bounded_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_orientation_integration = 1,
        .phase_box_wall_contacts = 1,
        .phase_angular_impulse = 1,
        .phase_bounds_readback = 1,
        .frames = 240,
        .dt_s = state.dt_s,
        .body_count = 7,
        .dynamic_bodies = 1,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .bounds_min_m = state.bounds_min_m,
        .bounds_max_m = state.bounds_max_m,
        .half_extents_m = state.half_extents_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .sphere_contacts_deferred = 1,
        .box_box_deferred = 1,
        .oriented_box_collision_deferred = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .body_initial = state.body_initial,
    };
    const int sample_frames[BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    int next_sample = 0;
    rotating_box3d_store_sample(&state, &summary.samples[next_sample++]);
    for (int frame = 0; frame < summary.frames; ++frame) {
        if (!ball_rigid3d_rotating_dynamic_box_runtime_state_step(&state) || state.frame > summary.frames) {
            return false;
        }
        if (next_sample < BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT &&
            state.frame == sample_frames[next_sample]) {
            rotating_box3d_store_sample(&state, &summary.samples[next_sample++]);
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_events = state.wall_response_events;
    summary.position_corrections = state.position_corrections;
    summary.angular_response_events = state.angular_response_events;
    summary.orientation_integration_frames = state.orientation_integration_frames;
    summary.containment_violations = state.containment_violations;
    summary.multi_face_contact_frames = state.multi_face_contact_frames;
    summary.edge_contact_frames = state.edge_contact_frames;
    summary.corner_contact_frames = state.corner_contact_frames;
    summary.jitter_candidate_frames = state.jitter_candidate_frames;
    summary.tangent_damping_events = state.tangent_damping_events;
    summary.angular_damping_events = state.angular_damping_events;
    summary.max_faces_per_contact_frame = state.max_faces_per_contact_frame;
    memcpy(summary.face_contacts, state.face_contacts, sizeof(summary.face_contacts));
    summary.distinct_wall_faces = rotating_box3d_distinct_face_count(state.face_contacts);
    summary.axis_coverage = rotating_box3d_axis_coverage(state.face_contacts);
    summary.max_wall_penetration_m = state.max_wall_penetration_m;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.total_tangent_damping_impulse_kg_mps = state.total_tangent_damping_impulse_kg_mps;
    summary.final_min_corner_clearance_m =
        rotating_box3d_min_corner_clearance(&state.body, state.bounds_min_m, state.bounds_max_m);
    summary.final_speed_mps = rotating_box3d_speed(&state.body);
    summary.final_angular_speed_radps = rotating_box3d_angular_speed(state.body.angular_velocity_radps);
    summary.max_angular_speed_radps = state.max_angular_speed_radps;
    summary.orientation_vector_delta = ball_collision_geometry_vec3_length(ball_collision_vec3(
        state.body.orientation.x - state.body_initial.orientation.x,
        state.body.orientation.y - state.body_initial.orientation.y,
        state.body.orientation.z - state.body_initial.orientation.z));
    summary.final_inside_bounds =
        rotating_box3d_inside_bounds(&state.body, state.bounds_min_m, state.bounds_max_m) ? 1 : 0;
    summary.body_final = state.body;
    summary.first_wall_contact = state.first_wall_contact;
    summary.last_wall_contact = state.last_wall_contact;

    if (next_sample != BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT ||
        summary.wall_contacts < 2 ||
        summary.wall_response_events < 2 ||
        summary.angular_response_events < 1 ||
        summary.tangent_damping_events < 1 ||
        summary.angular_damping_events < 1 ||
        summary.max_faces_per_contact_frame < 1 ||
        summary.orientation_integration_frames != summary.frames ||
        summary.orientation_vector_delta <= 0.050 ||
        summary.max_angular_speed_radps <= 0.100 ||
        summary.containment_violations != 0 ||
        summary.final_inside_bounds != 1 ||
        !rotating_box3d_finite(summary.final_min_corner_clearance_m)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_rotating_dynamic_box_runtime_summary_write(
    const BallRigid3DRotatingDynamicBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    size_t offset = 0;
    char line[1024];

    int written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d half_extents=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name,
        summary->mode_name,
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_faces,
        summary->half_extents_m.x,
        summary->half_extents_m.y,
        summary->half_extents_m.z,
        summary->room_size_m.x,
        summary->room_size_m.y,
        summary->room_size_m.z,
        summary->restitution);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(line, sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_coordinate_system=%s\n",
        summary->coordinate_system);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_phases runtime_loop=%d orientation_integration=%d box_wall_contacts=%d angular_impulse=%d bounds_readback=%d\n",
        summary->phase_runtime_loop,
        summary->phase_orientation_integration,
        summary->phase_box_wall_contacts,
        summary->phase_angular_impulse,
        summary->phase_bounds_readback);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_contacts wall_contact_frames=%d wall_contacts=%d wall_responses=%d angular_responses=%d position_corrections=%d max_wall_penetration=%.6fm total_normal_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_events,
        summary->angular_response_events,
        summary->position_corrections,
        summary->max_wall_penetration_m,
        summary->total_wall_normal_impulse_kg_mps,
        summary->containment_violations);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_contact_quality multi_face_frames=%d edge_frames=%d corner_frames=%d jitter_candidate_frames=%d max_faces_per_frame=%d tangent_damping_events=%d angular_damping_events=%d tangent_damping_impulse=%.3fkg_mps\n",
        summary->multi_face_contact_frames,
        summary->edge_contact_frames,
        summary->corner_contact_frames,
        summary->jitter_candidate_frames,
        summary->max_faces_per_contact_frame,
        summary->tangent_damping_events,
        summary->angular_damping_events,
        summary->total_tangent_damping_impulse_kg_mps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_face_counts x_min=%d x_max=%d y_min=%d y_max=%d z_min=%d z_max=%d distinct_faces=%d axis_coverage=%d\n",
        summary->face_contacts[0],
        summary->face_contacts[1],
        summary->face_contacts[2],
        summary->face_contacts[3],
        summary->face_contacts[4],
        summary->face_contacts[5],
        summary->distinct_wall_faces,
        summary->axis_coverage);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_initial body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps orient=(%.3f,%.3f,%.3f,%.3f)\n",
        summary->body_initial.id,
        summary->body_initial.position_m.x,
        summary->body_initial.position_m.y,
        summary->body_initial.position_m.z,
        summary->body_initial.velocity_mps.x,
        summary->body_initial.velocity_mps.y,
        summary->body_initial.velocity_mps.z,
        summary->body_initial.angular_velocity_radps.x,
        summary->body_initial.angular_velocity_radps.y,
        summary->body_initial.angular_velocity_radps.z,
        summary->body_initial.orientation.w,
        summary->body_initial.orientation.x,
        summary->body_initial.orientation.y,
        summary->body_initial.orientation.z);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DRotatingDynamicBoxWallContactSummary first = summary->first_wall_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_first_contact frame=%d face=%s point=(%.3f,%.3f,%.3f)m offset=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps tangent_damping=%.3fkg_mps restitution_used=%.3f effective_mass=%.3fkg angular_before=(%.3f,%.3f,%.3f)radps angular_after=(%.3f,%.3f,%.3f)radps angular_delta=(%.3f,%.3f,%.3f)radps\n",
        first.frame,
        first.face_name,
        first.contact_point_m.x,
        first.contact_point_m.y,
        first.contact_point_m.z,
        first.contact_offset_m.x,
        first.contact_offset_m.y,
        first.contact_offset_m.z,
        first.normal.x,
        first.normal.y,
        first.normal.z,
        first.penetration_m,
        first.normal_speed_before_mps,
        first.normal_speed_after_mps,
        first.normal_impulse_kg_mps,
        first.tangential_damping_impulse_kg_mps,
        first.restitution_used,
        first.effective_mass_kg,
        first.angular_before_radps.x,
        first.angular_before_radps.y,
        first.angular_before_radps.z,
        first.angular_after_radps.x,
        first.angular_after_radps.y,
        first.angular_after_radps.z,
        first.angular_delta_radps.x,
        first.angular_delta_radps.y,
        first.angular_delta_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DRotatingDynamicBoxWallContactSummary last = summary->last_wall_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_last_contact frame=%d face=%s point=(%.3f,%.3f,%.3f)m offset=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps tangent_damping=%.3fkg_mps restitution_used=%.3f effective_mass=%.3fkg angular_before=(%.3f,%.3f,%.3f)radps angular_after=(%.3f,%.3f,%.3f)radps angular_delta=(%.3f,%.3f,%.3f)radps\n",
        last.frame,
        last.face_name,
        last.contact_point_m.x,
        last.contact_point_m.y,
        last.contact_point_m.z,
        last.contact_offset_m.x,
        last.contact_offset_m.y,
        last.contact_offset_m.z,
        last.normal.x,
        last.normal.y,
        last.normal.z,
        last.penetration_m,
        last.normal_speed_before_mps,
        last.normal_speed_after_mps,
        last.normal_impulse_kg_mps,
        last.tangential_damping_impulse_kg_mps,
        last.restitution_used,
        last.effective_mass_kg,
        last.angular_before_radps.x,
        last.angular_before_radps.y,
        last.angular_before_radps.z,
        last.angular_after_radps.x,
        last.angular_after_radps.y,
        last.angular_after_radps.z,
        last.angular_delta_radps.x,
        last.angular_delta_radps.y,
        last.angular_delta_radps.z);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DRotatingDynamicBoxRuntimeSample sample = summary->samples[i];
        written = snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_rotating_dynamic_box_sample[%d]=frame=%d min_corner_clearance=%.3fm max_angular_speed=%.3fradps pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps orient=(%.3f,%.3f,%.3f,%.3f)\n",
            i,
            sample.frame,
            sample.min_corner_clearance_m,
            sample.max_angular_speed_radps,
            sample.position_m.x,
            sample.position_m.y,
            sample.position_m.z,
            sample.velocity_mps.x,
            sample.velocity_mps.y,
            sample.velocity_mps.z,
            sample.angular_velocity_radps.x,
            sample.angular_velocity_radps.y,
            sample.angular_velocity_radps.z,
            sample.orientation.w,
            rotating_box3d_display_zero(sample.orientation.x),
            rotating_box3d_display_zero(sample.orientation.y),
            rotating_box3d_display_zero(sample.orientation.z));
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_final body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps orient=(%.3f,%.3f,%.3f,%.3f) inside=%d min_corner_clearance=%.6fm speed=%.3fmps angular_speed=%.3fradps orientation_delta=%.3f\n",
        summary->body_final.id,
        summary->body_final.position_m.x,
        summary->body_final.position_m.y,
        summary->body_final.position_m.z,
        summary->body_final.velocity_mps.x,
        summary->body_final.velocity_mps.y,
        summary->body_final.velocity_mps.z,
        summary->body_final.angular_velocity_radps.x,
        summary->body_final.angular_velocity_radps.y,
        summary->body_final.angular_velocity_radps.z,
        summary->body_final.orientation.w,
        summary->body_final.orientation.x,
        summary->body_final.orientation.y,
        summary->body_final.orientation.z,
        summary->final_inside_bounds,
        summary->final_min_corner_clearance_m,
        summary->final_speed_mps,
        summary->final_angular_speed_radps,
        summary->orientation_vector_delta);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !rotating_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_rotating_dynamic_box_scope desktop_view=ready sphere_contacts=deferred box_box=deferred oriented_box_collision=deferred generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->sphere_contacts_deferred,
        summary->box_box_deferred,
        summary->oriented_box_collision_deferred,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return written >= 0 && (size_t)written < sizeof(line) &&
        rotating_box3d_append(buffer, buffer_size, &offset, line);
}
