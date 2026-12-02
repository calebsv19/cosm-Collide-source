#include "physics/rigid3d/rigid_multi_sphere_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_contacts_3d.h"
#include "physics/rigid3d/rigid_gravity_frame_3d.h"

#include "core_collision3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool multi3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool multi3d_finite(double value) {
    return isfinite(value);
}

static double multi3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 multi3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static bool multi3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "multi_sphere_gravity_box_v1") == 0 ||
        strcmp(profile_name, "multi_sphere_gravity_box_z_up_v2") == 0;
}

static BallCollisionVec3 multi3d_y_up_to_z_up(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static double multi3d_center_distance(const BallRigidBody3D* body_a, const BallRigidBody3D* body_b) {
    return ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(body_a->position_m, body_b->position_m));
}

static double multi3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double multi3d_min_center_distance(const BallRigid3DMultiSphereRuntimeState* state) {
    double min_distance = 1000000.0;
    for (int i = 0; i < state->body_count; ++i) {
        for (int j = i + 1; j < state->body_count; ++j) {
            const double distance = multi3d_center_distance(&state->bodies[i], &state->bodies[j]);
            if (distance < min_distance) {
                min_distance = distance;
            }
        }
    }
    return min_distance;
}

static double multi3d_max_speed(const BallRigid3DMultiSphereRuntimeState* state) {
    double max_speed = 0.0;
    for (int i = 0; i < state->body_count; ++i) {
        const double speed = multi3d_speed(&state->bodies[i]);
        if (speed > max_speed) {
            max_speed = speed;
        }
    }
    return max_speed;
}

static bool multi3d_position_inside_bounds(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    double radius) {
    return position.x >= bounds_min.x + radius - 0.0000001 &&
        position.x <= bounds_max.x - radius + 0.0000001 &&
        position.y >= bounds_min.y + radius - 0.0000001 &&
        position.y <= bounds_max.y - radius + 0.0000001 &&
        position.z >= bounds_min.z + radius - 0.0000001 &&
        position.z <= bounds_max.z - radius + 0.0000001;
}

static int multi3d_pair_bit(int body_a_index, int body_b_index) {
    return 1 << (body_a_index * BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES + body_b_index);
}

static int multi3d_popcount(int value) {
    int count = 0;
    while (value != 0) {
        count += value & 1;
        value >>= 1;
    }
    return count;
}

static bool multi3d_resolve_sphere_pair(
    BallRigid3DMultiSphereRuntimeState* state,
    int body_a_index,
    int body_b_index,
    int* out_frame_had_contact,
    int* pair_contact_mask) {
    BallRigidBody3D* body_a = &state->bodies[body_a_index];
    BallRigidBody3D* body_b = &state->bodies[body_b_index];
    BallContactManifold3D manifold;
    if (!ball_contact_sphere_sphere_3d(
            body_a->id,
            &body_a->shape,
            body_a->position_m,
            body_b->id,
            &body_b->shape,
            body_b->position_m,
            &manifold)) {
        return true;
    }

    const BallCollisionVec3 normal = manifold.normal_from_a_to_b;
    const double normal_speed_before = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_a->velocity_mps, body_b->velocity_mps),
        normal);
    const double inverse_mass_sum = body_a->inverse_mass + body_b->inverse_mass;
    if (!(inverse_mass_sum > 0.0) || !multi3d_finite(inverse_mass_sum)) {
        return false;
    }

    double normal_impulse = 0.0;
    if (normal_speed_before < 0.0) {
        normal_impulse = -(1.0 + state->restitution) * normal_speed_before / inverse_mass_sum;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
        body_a->velocity_mps = ball_collision_geometry_vec3_add(
            body_a->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_a->inverse_mass));
        body_b->velocity_mps = ball_collision_geometry_vec3_sub(
            body_b->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_b->inverse_mass));
        state->sphere_response_events += 1;
        state->total_sphere_normal_impulse_kg_mps += normal_impulse;
    }

    const double correction = manifold.penetration_depth_m * 0.5;
    body_a->position_m = ball_collision_geometry_vec3_add(
        body_a->position_m,
        ball_collision_geometry_vec3_scale(normal, correction));
    body_b->position_m = ball_collision_geometry_vec3_sub(
        body_b->position_m,
        ball_collision_geometry_vec3_scale(normal, correction));

    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_a->velocity_mps, body_b->velocity_mps),
        normal);
    const BallRigid3DMultiSphereContactSummary contact = {
        .frame = state->frame,
        .body_a_id = body_a->id,
        .body_b_id = body_b->id,
        .contact_point_m = manifold.contact_points_m[0],
        .normal = normal,
        .penetration_m = manifold.penetration_depth_m,
        .normal_speed_before_mps = normal_speed_before,
        .normal_speed_after_mps = normal_speed_after,
        .normal_impulse_kg_mps = normal_impulse,
    };

    state->sphere_contacts += 1;
    state->position_corrections += 1;
    if (manifold.penetration_depth_m > state->max_sphere_penetration_m) {
        state->max_sphere_penetration_m = manifold.penetration_depth_m;
    }
    if (state->sphere_contacts == 1) {
        state->first_sphere_contact = contact;
    }
    state->last_sphere_contact = contact;
    *out_frame_had_contact = 1;
    *pair_contact_mask |= multi3d_pair_bit(body_a_index, body_b_index);
    return ball_rigid_body_validate_3d(body_a) && ball_rigid_body_validate_3d(body_b);
}

static bool multi3d_resolve_body_wall_contacts(
    BallRigid3DMultiSphereRuntimeState* state,
    BallRigidBody3D* body,
    int* out_frame_had_wall_contact) {
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = multi3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double limit = is_max_face ? bound - state->sphere_radius_m : bound + state->sphere_radius_m;
        /* Preserve the radius-shifted room limit and app-owned response order. */
        CoreCollision3DPlane plane = {{0.0, 0.0, 0.0}, is_max_face ? -limit : limit};
        const double normal = is_max_face ? -1.0 : 1.0;
        if (axis == 0) plane.normal.x = normal;
        else if (axis == 1) plane.normal.y = normal;
        else plane.normal.z = normal;
        const CoreCollision3DVec3 point = {
            body->position_m.x, body->position_m.y, body->position_m.z};
        CoreCollision3DPlaneGap gap;
        if (!core_collision3d_plane_gap(&point, &plane, 0.0, &gap)) return false;
        const double penetration = -gap.gap_m;
        if (penetration > 0.0) {
            const double velocity_before = multi3d_component(body->velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            double normal_impulse = 0.0;

            body->position_m = multi3d_set_component(body->position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * body->mass_kg;
                body->velocity_mps = multi3d_set_component(body->velocity_mps, axis, velocity_after);
                state->wall_response_events += 1;
            }
            state->wall_contacts += 1;
            state->position_corrections += 1;
            state->total_wall_normal_impulse_kg_mps += normal_impulse;
            *out_frame_had_wall_contact = 1;
        }
    }
    return ball_rigid_body_validate_3d(body);
}

static void multi3d_store_sample(
    const BallRigid3DMultiSphereRuntimeState* state,
    BallRigid3DMultiSphereRuntimeSample* sample) {
    sample->frame = state->frame;
    for (int i = 0; i < state->body_count; ++i) {
        sample->positions_m[i] = state->bodies[i].position_m;
        sample->velocities_mps[i] = state->bodies[i].velocity_mps;
    }
    sample->min_center_distance_m = multi3d_min_center_distance(state);
    sample->max_speed_mps = multi3d_max_speed(state);
}

bool ball_rigid3d_multi_sphere_runtime_state_init(
    const char* profile_name,
    BallRigid3DMultiSphereRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "multi_sphere_gravity_box_z_up_v2";
    if (!multi3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up =
        strcmp(resolved_profile, "multi_sphere_gravity_box_z_up_v2") == 0;

    const double dt_s = 1.0 / 60.0;
    const double radius_m = 0.280;
    const double restitution = 1.0;
    const double mass_kg = 1.0;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(radius_m);
    const int ids[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES] = {8801, 8802, 8803, 8804};
    const BallCollisionVec3 positions[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES] = {
        {-1.250, 1.300, -0.700},
        {1.100, 1.850, 0.550},
        {-0.200, 2.450, 0.850},
        {0.800, 1.100, -1.100},
    };
    const BallCollisionVec3 velocities[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES] = {
        {1.350, 0.550, 0.550},
        {-1.200, 0.050, -0.450},
        {0.550, -0.200, -0.800},
        {-0.650, 0.450, 0.850},
    };

    BallRigid3DMultiSphereRuntimeState state = {
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .dt_s = dt_s,
        .room_size_m = z_up
            ? ball_collision_vec3(4.0, 4.0, 3.0)
            : ball_collision_vec3(4.0, 3.0, 4.0),
        .bounds_min_m = z_up
            ? ball_collision_vec3(-2.0, -2.0, 0.0)
            : ball_collision_vec3(-2.0, 0.0, -2.0),
        .bounds_max_m = z_up
            ? ball_collision_vec3(2.0, 2.0, 3.0)
            : ball_collision_vec3(2.0, 3.0, 2.0),
        .sphere_radius_m = radius_m,
        .restitution = restitution,
        .body_count = BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up
            ? ball_rigid_gravity_z_up_3d(3.500)
            : ball_collision_vec3(0.0, -3.500, 0.0),
    };

    for (int i = 0; i < state.body_count; ++i) {
        if (!ball_rigid_body_init_dynamic_3d(
                &state.bodies[i],
                ids[i],
                sphere,
                z_up ? multi3d_y_up_to_z_up(positions[i]) : positions[i],
                z_up ? multi3d_y_up_to_z_up(velocities[i]) : velocities[i],
                mass_kg,
                material)) {
            return false;
        }
        state.bodies_initial[i] = state.bodies[i];
    }

    *out_state = state;
    return true;
}

bool ball_rigid3d_multi_sphere_runtime_state_step(BallRigid3DMultiSphereRuntimeState* state) {
    if (state == NULL) {
        return false;
    }
    for (int i = 0; i < state->body_count; ++i) {
        if (!ball_rigid_body_validate_3d(&state->bodies[i])) {
            return false;
        }
    }

    if (state->gravity_enabled) {
        for (int i = 0; i < state->body_count; ++i) {
            if (!ball_rigid_gravity_integrate_velocity_3d(
                    &state->bodies[i], state->gravity_mps2, state->dt_s))
                return false;
        }
        state->gravity_integration_frames += 1;
    }

    for (int i = 0; i < state->body_count; ++i) {
        state->bodies[i].position_m = ball_collision_geometry_vec3_add(
            state->bodies[i].position_m,
            ball_collision_geometry_vec3_scale(state->bodies[i].velocity_mps, state->dt_s));
    }
    state->frame += 1;

    int frame_had_sphere_contact = 0;
    int frame_had_wall_contact = 0;
    int pair_contact_mask = 0;
    for (int i = 0; i < state->body_count; ++i) {
        for (int j = i + 1; j < state->body_count; ++j) {
            if (!multi3d_resolve_sphere_pair(state, i, j, &frame_had_sphere_contact, &pair_contact_mask)) {
                return false;
            }
        }
    }
    for (int i = 0; i < state->body_count; ++i) {
        if (!multi3d_resolve_body_wall_contacts(state, &state->bodies[i], &frame_had_wall_contact)) {
            return false;
        }
    }

    if (frame_had_sphere_contact) {
        state->sphere_contact_frames += 1;
    }
    if (frame_had_wall_contact) {
        state->wall_contact_frames += 1;
    }
    state->sphere_contact_pair_mask |= pair_contact_mask;
    state->distinct_sphere_contact_pairs = multi3d_popcount(state->sphere_contact_pair_mask);

    for (int i = 0; i < state->body_count; ++i) {
        if (!multi3d_position_inside_bounds(
                state->bodies[i].position_m,
                state->bounds_min_m,
                state->bounds_max_m,
                state->sphere_radius_m)) {
            state->containment_violations += 1;
        }
    }
    return true;
}

bool ball_rigid3d_multi_sphere_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMultiSphereRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DMultiSphereRuntimeState state;
    if (!ball_rigid3d_multi_sphere_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 240;
    static const int sample_frames[BALL_RIGID3D_MULTI_SPHERE_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    BallRigid3DMultiSphereRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = strcmp(state.profile_name,
                "multi_sphere_gravity_box_z_up_v2") == 0
            ? "rigid3d_runtime_multi_sphere_gravity_box_z_up_v2"
            : "rigid3d_runtime_multi_sphere_gravity_box_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_sphere_contacts = 1,
        .phase_wall_contacts = 1,
        .phase_gravity_integration = 1,
        .phase_bounds_readback = 1,
        .frames = frames,
        .dt_s = state.dt_s,
        .body_count = state.body_count + 6,
        .dynamic_bodies = state.body_count,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .bounds_min_m = state.bounds_min_m,
        .bounds_max_m = state.bounds_max_m,
        .sphere_radius_m = state.sphere_radius_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_MULTI_SPHERE_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
    };
    for (int i = 0; i < state.body_count; ++i) {
        summary.bodies_initial[i] = state.bodies_initial[i];
    }

    int next_sample = 0;
    while (next_sample < BALL_RIGID3D_MULTI_SPHERE_SAMPLE_COUNT) {
        if (state.frame == sample_frames[next_sample]) {
            multi3d_store_sample(&state, &summary.samples[next_sample]);
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_multi_sphere_runtime_state_step(&state) || state.frame > frames) {
            return false;
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.sphere_contacts = state.sphere_contacts;
    summary.sphere_contact_frames = state.sphere_contact_frames;
    summary.sphere_response_events = state.sphere_response_events;
    summary.distinct_sphere_contact_pairs = state.distinct_sphere_contact_pairs;
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_events = state.wall_response_events;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    summary.max_sphere_penetration_m = state.max_sphere_penetration_m;
    summary.total_sphere_normal_impulse_kg_mps = state.total_sphere_normal_impulse_kg_mps;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.final_min_center_distance_m = multi3d_min_center_distance(&state);
    summary.final_max_speed_mps = multi3d_max_speed(&state);
    summary.final_inside_bounds = 1;
    for (int i = 0; i < state.body_count; ++i) {
        summary.bodies_final[i] = state.bodies[i];
        if (!multi3d_position_inside_bounds(
                state.bodies[i].position_m,
                state.bounds_min_m,
                state.bounds_max_m,
                state.sphere_radius_m)) {
            summary.final_inside_bounds = 0;
        }
    }
    summary.first_sphere_contact = state.first_sphere_contact;
    summary.last_sphere_contact = state.last_sphere_contact;

    if (summary.sphere_contacts < 2 ||
        summary.sphere_response_events < 2 ||
        summary.distinct_sphere_contact_pairs < 2 ||
        summary.wall_contacts <= 0 ||
        summary.containment_violations != 0 ||
        summary.final_inside_bounds != 1 ||
        !multi3d_finite(summary.final_min_center_distance_m) ||
        !multi3d_finite(summary.final_max_speed_mps)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_multi_sphere_runtime_summary_write(
    const BallRigid3DMultiSphereRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    char line[2048];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d sphere_radius=%.3fm room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name,
        summary->mode_name,
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_faces,
        summary->sphere_radius_m,
        summary->room_size_m.x,
        summary->room_size_m.y,
        summary->room_size_m.z,
        summary->restitution);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_coordinate_system=%s\n",
        summary->coordinate_system);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_gravity enabled=%d acceleration=(%.3f,%.3f,%.3f)mps2 integration_frames=%d\n",
        summary->gravity_enabled,
        summary->gravity_mps2.x,
        summary->gravity_mps2.y,
        summary->gravity_mps2.z,
        summary->gravity_integration_frames);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_contacts sphere_contact_frames=%d sphere_contacts=%d sphere_responses=%d distinct_pairs=%d wall_contact_frames=%d wall_contacts=%d wall_responses=%d position_corrections=%d max_sphere_penetration=%.6fm containment_violations=%d\n",
        summary->sphere_contact_frames,
        summary->sphere_contacts,
        summary->sphere_response_events,
        summary->distinct_sphere_contact_pairs,
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_events,
        summary->position_corrections,
        summary->max_sphere_penetration_m,
        summary->containment_violations);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DMultiSphereContactSummary first = summary->first_sphere_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_first_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        first.frame,
        first.body_a_id,
        first.body_b_id,
        first.contact_point_m.x,
        first.contact_point_m.y,
        first.contact_point_m.z,
        first.normal.x,
        first.normal.y,
        first.normal.z,
        first.penetration_m,
        first.normal_speed_before_mps,
        first.normal_speed_after_mps,
        first.normal_impulse_kg_mps);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DMultiSphereContactSummary last = summary->last_sphere_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_last_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        last.frame,
        last.body_a_id,
        last.body_b_id,
        last.contact_point_m.x,
        last.contact_point_m.y,
        last.contact_point_m.z,
        last.normal.x,
        last.normal.y,
        last.normal.z,
        last.penetration_m,
        last.normal_speed_before_mps,
        last.normal_speed_after_mps,
        last.normal_impulse_kg_mps);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DMultiSphereRuntimeSample sample = summary->samples[i];
        snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_multi_sphere_sample[%d]=frame=%d min_center_distance=%.3fm max_speed=%.3fmps b0=(%.3f,%.3f,%.3f)m b1=(%.3f,%.3f,%.3f)m b2=(%.3f,%.3f,%.3f)m b3=(%.3f,%.3f,%.3f)m\n",
            i,
            sample.frame,
            sample.min_center_distance_m,
            sample.max_speed_mps,
            sample.positions_m[0].x,
            sample.positions_m[0].y,
            sample.positions_m[0].z,
            sample.positions_m[1].x,
            sample.positions_m[1].y,
            sample.positions_m[1].z,
            sample.positions_m[2].x,
            sample.positions_m[2].y,
            sample.positions_m[2].z,
            sample.positions_m[3].x,
            sample.positions_m[3].y,
            sample.positions_m[3].z);
        if (!multi3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_final min_center_distance=%.3fm max_speed=%.3fmps inside=%d b0=(%.3f,%.3f,%.3f)m v0=(%.3f,%.3f,%.3f)mps b1=(%.3f,%.3f,%.3f)m v1=(%.3f,%.3f,%.3f)mps b2=(%.3f,%.3f,%.3f)m v2=(%.3f,%.3f,%.3f)mps b3=(%.3f,%.3f,%.3f)m v3=(%.3f,%.3f,%.3f)mps\n",
        summary->final_min_center_distance_m,
        summary->final_max_speed_mps,
        summary->final_inside_bounds,
        summary->bodies_final[0].position_m.x,
        summary->bodies_final[0].position_m.y,
        summary->bodies_final[0].position_m.z,
        summary->bodies_final[0].velocity_mps.x,
        summary->bodies_final[0].velocity_mps.y,
        summary->bodies_final[0].velocity_mps.z,
        summary->bodies_final[1].position_m.x,
        summary->bodies_final[1].position_m.y,
        summary->bodies_final[1].position_m.z,
        summary->bodies_final[1].velocity_mps.x,
        summary->bodies_final[1].velocity_mps.y,
        summary->bodies_final[1].velocity_mps.z,
        summary->bodies_final[2].position_m.x,
        summary->bodies_final[2].position_m.y,
        summary->bodies_final[2].position_m.z,
        summary->bodies_final[2].velocity_mps.x,
        summary->bodies_final[2].velocity_mps.y,
        summary->bodies_final[2].velocity_mps.z,
        summary->bodies_final[3].position_m.x,
        summary->bodies_final[3].position_m.y,
        summary->bodies_final[3].position_m.z,
        summary->bodies_final[3].velocity_mps.x,
        summary->bodies_final[3].velocity_mps.y,
        summary->bodies_final[3].velocity_mps.z);
    if (!multi3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_multi_sphere_scope desktop_view=ready generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return multi3d_append(buffer, buffer_size, &offset, line);
}
