#include "physics/rigid3d/rigid_sphere_dynamic_box_runtime_3d.h"

#include "physics/collision3d/collision_contacts_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool sphere_box_dyn3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool sphere_box_dyn3d_finite(double value) {
    return isfinite(value);
}

static double sphere_box_dyn3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 sphere_box_dyn3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static BallCollisionVec3 sphere_box_dyn3d_face_normal(int face_index) {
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

static double sphere_box_dyn3d_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static double sphere_box_dyn3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double sphere_box_dyn3d_max_speed(const BallRigid3DSphereDynamicBoxRuntimeState* state) {
    const double sphere_speed = sphere_box_dyn3d_speed(&state->sphere);
    const double box_speed = sphere_box_dyn3d_speed(&state->box);
    return sphere_speed > box_speed ? sphere_speed : box_speed;
}

static bool sphere_box_dyn3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "sphere_dynamic_box_bounded_v1") == 0 ||
        strcmp(profile_name, "sphere_dynamic_box_bounded_z_up_v2") == 0;
}

static bool sphere_box_dyn3d_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "sphere_dynamic_box_bounded_z_up_v2") == 0;
}

static BallCollisionVec3 sphere_box_dyn3d_y_up_to_z_up(
    BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static BallCollisionVec3 sphere_box_dyn3d_box_min(const BallRigidBody3D* box) {
    const BallCollisionVec3 half = box->shape.data.box.half_extents_m;
    return ball_collision_vec3(
        box->position_m.x - half.x,
        box->position_m.y - half.y,
        box->position_m.z - half.z);
}

static BallCollisionVec3 sphere_box_dyn3d_box_max(const BallRigidBody3D* box) {
    const BallCollisionVec3 half = box->shape.data.box.half_extents_m;
    return ball_collision_vec3(
        box->position_m.x + half.x,
        box->position_m.y + half.y,
        box->position_m.z + half.z);
}

static double sphere_box_dyn3d_clearance(const BallRigidBody3D* sphere, const BallRigidBody3D* box) {
    const BallCollisionVec3 min = sphere_box_dyn3d_box_min(box);
    const BallCollisionVec3 max = sphere_box_dyn3d_box_max(box);
    const BallCollisionVec3 closest = ball_collision_vec3(
        sphere_box_dyn3d_clamp(sphere->position_m.x, min.x, max.x),
        sphere_box_dyn3d_clamp(sphere->position_m.y, min.y, max.y),
        sphere_box_dyn3d_clamp(sphere->position_m.z, min.z, max.z));
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(sphere->position_m, closest)) -
        sphere->shape.data.sphere.radius_m;
}

static bool sphere_box_dyn3d_position_inside_bounds(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    BallCollisionVec3 extents) {
    return position.x >= bounds_min.x + extents.x - 0.0000001 &&
        position.x <= bounds_max.x - extents.x + 0.0000001 &&
        position.y >= bounds_min.y + extents.y - 0.0000001 &&
        position.y <= bounds_max.y - extents.y + 0.0000001 &&
        position.z >= bounds_min.z + extents.z - 0.0000001 &&
        position.z <= bounds_max.z - extents.z + 0.0000001;
}

static bool sphere_box_dyn3d_all_inside_bounds(const BallRigid3DSphereDynamicBoxRuntimeState* state) {
    const BallCollisionVec3 sphere_extents = ball_collision_vec3(
        state->sphere_radius_m,
        state->sphere_radius_m,
        state->sphere_radius_m);
    return sphere_box_dyn3d_position_inside_bounds(
            state->sphere.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            sphere_extents) &&
        sphere_box_dyn3d_position_inside_bounds(
            state->box.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            state->box_half_extents_m);
}

static bool sphere_box_dyn3d_resolve_sphere_box(BallRigid3DSphereDynamicBoxRuntimeState* state) {
    BallContactManifold3D manifold;
    if (!ball_contact_sphere_box_3d(
            state->sphere.id,
            &state->sphere.shape,
            state->sphere.position_m,
            state->box.id,
            &state->box.shape,
            state->box.position_m,
            &manifold)) {
        return true;
    }

    const BallCollisionVec3 normal = manifold.normal_from_a_to_b;
    const BallCollisionVec3 relative_velocity =
        ball_collision_geometry_vec3_sub(state->sphere.velocity_mps, state->box.velocity_mps);
    const double normal_speed_before = ball_collision_geometry_vec3_dot(relative_velocity, normal);
    const double inverse_mass_sum = state->sphere.inverse_mass + state->box.inverse_mass;
    if (!(inverse_mass_sum > 0.0) || !sphere_box_dyn3d_finite(inverse_mass_sum)) {
        return false;
    }

    double normal_impulse = 0.0;
    if (normal_speed_before < 0.0) {
        normal_impulse = -(1.0 + state->restitution) * normal_speed_before / inverse_mass_sum;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
        state->sphere.velocity_mps = ball_collision_geometry_vec3_add(
            state->sphere.velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, state->sphere.inverse_mass));
        state->box.velocity_mps = ball_collision_geometry_vec3_sub(
            state->box.velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, state->box.inverse_mass));
        state->sphere_box_response_events += 1;
        state->total_sphere_box_normal_impulse_kg_mps += normal_impulse;
    }

    state->sphere.position_m = ball_collision_geometry_vec3_add(
        state->sphere.position_m,
        ball_collision_geometry_vec3_scale(normal, manifold.penetration_depth_m * state->sphere.inverse_mass / inverse_mass_sum));
    state->box.position_m = ball_collision_geometry_vec3_sub(
        state->box.position_m,
        ball_collision_geometry_vec3_scale(normal, manifold.penetration_depth_m * state->box.inverse_mass / inverse_mass_sum));

    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(state->sphere.velocity_mps, state->box.velocity_mps),
        normal);
    const BallRigid3DSphereDynamicBoxContactSummary contact = {
        .frame = state->frame,
        .sphere_body_id = state->sphere.id,
        .box_body_id = state->box.id,
        .contact_point_m = manifold.contact_points_m[0],
        .normal = normal,
        .penetration_m = manifold.penetration_depth_m,
        .normal_speed_before_mps = normal_speed_before,
        .normal_speed_after_mps = normal_speed_after,
        .normal_impulse_kg_mps = normal_impulse,
    };

    state->sphere_box_contacts += 1;
    state->position_corrections += 1;
    if (manifold.penetration_depth_m > state->max_sphere_box_penetration_m) {
        state->max_sphere_box_penetration_m = manifold.penetration_depth_m;
    }
    if (state->sphere_box_contacts == 1) {
        state->first_sphere_box_contact = contact;
    }
    state->last_sphere_box_contact = contact;
    return ball_rigid_body_validate_3d(&state->sphere) && ball_rigid_body_validate_3d(&state->box);
}

static bool sphere_box_dyn3d_resolve_body_wall_contacts(
    BallRigid3DSphereDynamicBoxRuntimeState* state,
    BallRigidBody3D* body,
    BallCollisionVec3 extents,
    int* out_frame_had_wall_contact) {
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = sphere_box_dyn3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double extent = sphere_box_dyn3d_component(extents, axis);
        const double limit = is_max_face ? bound - extent : bound + extent;
        const double position_component = sphere_box_dyn3d_component(body->position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (penetration > 0.0) {
            const double velocity_before = sphere_box_dyn3d_component(body->velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            double normal_impulse = 0.0;
            body->position_m = sphere_box_dyn3d_set_component(body->position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * body->mass_kg;
                body->velocity_mps = sphere_box_dyn3d_set_component(body->velocity_mps, axis, velocity_after);
                state->wall_response_events += 1;
            }
            (void)sphere_box_dyn3d_face_normal(face);
            state->wall_contacts += 1;
            state->position_corrections += 1;
            state->total_wall_normal_impulse_kg_mps += normal_impulse;
            *out_frame_had_wall_contact = 1;
        }
    }
    return ball_rigid_body_validate_3d(body);
}

bool ball_rigid3d_sphere_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DSphereDynamicBoxRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "sphere_dynamic_box_bounded_z_up_v2";
    if (!sphere_box_dyn3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = sphere_box_dyn3d_profile_is_z_up(resolved_profile);

    const double restitution = 1.0;
    const double sphere_radius = 0.280;
    const BallCollisionVec3 box_half = z_up
        ? ball_collision_vec3(0.420, 0.360, 0.300)
        : ball_collision_vec3(0.420, 0.300, 0.360);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);

    BallRigid3DSphereDynamicBoxRuntimeState state = {
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .dt_s = 1.0 / 60.0,
        .room_size_m = z_up ? ball_collision_vec3(4.0, 4.0, 3.0)
                            : ball_collision_vec3(4.0, 3.0, 4.0),
        .bounds_min_m = z_up ? ball_collision_vec3(-2.0, -2.0, 0.0)
                            : ball_collision_vec3(-2.0, 0.0, -2.0),
        .bounds_max_m = z_up ? ball_collision_vec3(2.0, 2.0, 3.0)
                            : ball_collision_vec3(2.0, 3.0, 2.0),
        .sphere_radius_m = sphere_radius,
        .box_half_extents_m = box_half,
        .restitution = restitution,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.5)
                            : ball_collision_vec3(0.0, -3.5, 0.0),
    };

    if (!ball_rigid_body_init_dynamic_3d(
            &state.sphere,
            9101,
            ball_collision_shape_3d_sphere(sphere_radius),
            z_up ? sphere_box_dyn3d_y_up_to_z_up(
                       ball_collision_vec3(-1.220, 1.740, -0.420))
                 : ball_collision_vec3(-1.220, 1.740, -0.420),
            z_up ? sphere_box_dyn3d_y_up_to_z_up(
                       ball_collision_vec3(1.750, -0.420, 0.620))
                 : ball_collision_vec3(1.750, -0.420, 0.620),
            1.0,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &state.box,
            9102,
            ball_collision_shape_3d_box(box_half),
            z_up ? sphere_box_dyn3d_y_up_to_z_up(
                       ball_collision_vec3(0.780, 1.060, 0.260))
                 : ball_collision_vec3(0.780, 1.060, 0.260),
            z_up ? sphere_box_dyn3d_y_up_to_z_up(
                       ball_collision_vec3(-0.700, 0.180, -0.350))
                 : ball_collision_vec3(-0.700, 0.180, -0.350),
            2.0,
            material)) {
        return false;
    }

    state.sphere_initial = state.sphere;
    state.box_initial = state.box;
    *out_state = state;
    return true;
}

bool ball_rigid3d_sphere_dynamic_box_runtime_state_step(BallRigid3DSphereDynamicBoxRuntimeState* state) {
    if (state == NULL ||
        !ball_rigid_body_validate_3d(&state->sphere) ||
        !ball_rigid_body_validate_3d(&state->box)) {
        return false;
    }

    if (state->gravity_enabled) {
        const BallCollisionVec3 delta_v =
            ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s);
        state->sphere.velocity_mps = ball_collision_geometry_vec3_add(state->sphere.velocity_mps, delta_v);
        state->box.velocity_mps = ball_collision_geometry_vec3_add(state->box.velocity_mps, delta_v);
        state->gravity_integration_frames += 1;
    }

    state->sphere.position_m = ball_collision_geometry_vec3_add(
        state->sphere.position_m,
        ball_collision_geometry_vec3_scale(state->sphere.velocity_mps, state->dt_s));
    state->box.position_m = ball_collision_geometry_vec3_add(
        state->box.position_m,
        ball_collision_geometry_vec3_scale(state->box.velocity_mps, state->dt_s));
    state->frame += 1;

    const int contacts_before = state->sphere_box_contacts;
    if (!sphere_box_dyn3d_resolve_sphere_box(state)) {
        return false;
    }
    if (state->sphere_box_contacts > contacts_before) {
        state->sphere_box_contact_frames += 1;
    }

    int frame_had_wall = 0;
    const BallCollisionVec3 sphere_extents = ball_collision_vec3(
        state->sphere_radius_m,
        state->sphere_radius_m,
        state->sphere_radius_m);
    if (!sphere_box_dyn3d_resolve_body_wall_contacts(state, &state->sphere, sphere_extents, &frame_had_wall) ||
        !sphere_box_dyn3d_resolve_body_wall_contacts(state, &state->box, state->box_half_extents_m, &frame_had_wall)) {
        return false;
    }
    if (frame_had_wall) {
        state->wall_contact_frames += 1;
    }
    if (!sphere_box_dyn3d_all_inside_bounds(state)) {
        state->containment_violations += 1;
    }
    return true;
}

static void sphere_box_dyn3d_store_sample(
    const BallRigid3DSphereDynamicBoxRuntimeState* state,
    BallRigid3DSphereDynamicBoxRuntimeSample* sample) {
    sample->frame = state->frame;
    sample->sphere_position_m = state->sphere.position_m;
    sample->sphere_velocity_mps = state->sphere.velocity_mps;
    sample->box_position_m = state->box.position_m;
    sample->box_velocity_mps = state->box.velocity_mps;
    sample->sphere_box_clearance_m = sphere_box_dyn3d_clearance(&state->sphere, &state->box);
    sample->max_speed_mps = sphere_box_dyn3d_max_speed(state);
}

bool ball_rigid3d_sphere_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DSphereDynamicBoxRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DSphereDynamicBoxRuntimeState state;
    if (!ball_rigid3d_sphere_dynamic_box_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 240;
    static const int sample_frames[BALL_RIGID3D_SPHERE_DYNAMIC_BOX_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    BallRigid3DSphereDynamicBoxRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = sphere_box_dyn3d_profile_is_z_up(state.profile_name)
            ? "rigid3d_runtime_sphere_dynamic_box_bounded_z_up_v2"
            : "rigid3d_runtime_sphere_dynamic_box_bounded_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_box_contacts = 1,
        .phase_wall_contacts = 1,
        .phase_gravity_integration = 1,
        .phase_bounds_readback = 1,
        .frames = frames,
        .dt_s = state.dt_s,
        .body_count = 8,
        .dynamic_bodies = 2,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .bounds_min_m = state.bounds_min_m,
        .bounds_max_m = state.bounds_max_m,
        .sphere_radius_m = state.sphere_radius_m,
        .box_half_extents_m = state.box_half_extents_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_SPHERE_DYNAMIC_BOX_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .box_box_deferred = 1,
        .rotation_deferred = 1,
        .oriented_boxes_deferred = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .sphere_initial = state.sphere_initial,
        .box_initial = state.box_initial,
    };

    int next_sample = 0;
    while (next_sample < BALL_RIGID3D_SPHERE_DYNAMIC_BOX_SAMPLE_COUNT) {
        if (state.frame == sample_frames[next_sample]) {
            sphere_box_dyn3d_store_sample(&state, &summary.samples[next_sample]);
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_sphere_dynamic_box_runtime_state_step(&state) || state.frame > frames) {
            return false;
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.sphere_box_contacts = state.sphere_box_contacts;
    summary.sphere_box_contact_frames = state.sphere_box_contact_frames;
    summary.sphere_box_response_events = state.sphere_box_response_events;
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_events = state.wall_response_events;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    summary.max_sphere_box_penetration_m = state.max_sphere_box_penetration_m;
    summary.total_sphere_box_normal_impulse_kg_mps = state.total_sphere_box_normal_impulse_kg_mps;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.final_sphere_box_clearance_m = sphere_box_dyn3d_clearance(&state.sphere, &state.box);
    summary.final_max_speed_mps = sphere_box_dyn3d_max_speed(&state);
    summary.final_inside_bounds = sphere_box_dyn3d_all_inside_bounds(&state) ? 1 : 0;
    summary.sphere_final = state.sphere;
    summary.box_final = state.box;
    summary.first_sphere_box_contact = state.first_sphere_box_contact;
    summary.last_sphere_box_contact = state.last_sphere_box_contact;

    if (summary.sphere_box_contacts < 1 ||
        summary.sphere_box_response_events < 1 ||
        summary.wall_contacts < 1 ||
        summary.wall_response_events < 1 ||
        summary.containment_violations != 0 ||
        !summary.final_inside_bounds) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_sphere_dynamic_box_runtime_summary_write(
    const BallRigid3DSphereDynamicBoxRuntimeSummary* summary,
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
        "rigid3d_runtime_sphere_dynamic_box profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d sphere_radius=%.3fm box_half=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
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
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(line, sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_coordinate_system=%s\n",
        summary->coordinate_system);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_gravity enabled=%d acceleration=(%.3f,%.3f,%.3f)mps2 integration_frames=%d\n",
        summary->gravity_enabled,
        summary->gravity_mps2.x,
        summary->gravity_mps2.y,
        summary->gravity_mps2.z,
        summary->gravity_integration_frames);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_contacts sphere_box_frames=%d sphere_box_contacts=%d sphere_box_responses=%d wall_frames=%d wall_contacts=%d wall_responses=%d position_corrections=%d max_sphere_box_penetration=%.6fm total_sphere_box_impulse=%.3fkg_mps total_wall_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->sphere_box_contact_frames,
        summary->sphere_box_contacts,
        summary->sphere_box_response_events,
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_events,
        summary->position_corrections,
        summary->max_sphere_box_penetration_m,
        summary->total_sphere_box_normal_impulse_kg_mps,
        summary->total_wall_normal_impulse_kg_mps,
        summary->containment_violations);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DSphereDynamicBoxContactSummary first = summary->first_sphere_box_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_first_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        first.frame,
        first.sphere_body_id,
        first.box_body_id,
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
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DSphereDynamicBoxContactSummary last = summary->last_sphere_box_contact;
    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_last_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        last.frame,
        last.sphere_body_id,
        last.box_body_id,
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
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DSphereDynamicBoxRuntimeSample sample = summary->samples[i];
        written = snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_sphere_dynamic_box_sample[%d]=frame=%d clearance=%.3fm max_speed=%.3fmps sphere=(%.3f,%.3f,%.3f)m sv=(%.3f,%.3f,%.3f)mps box=(%.3f,%.3f,%.3f)m bv=(%.3f,%.3f,%.3f)mps\n",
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
            sample.box_velocity_mps.z);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_final clearance=%.3fm max_speed=%.3fmps inside=%d sphere_body=%d sphere_pos=(%.3f,%.3f,%.3f)m sphere_vel=(%.3f,%.3f,%.3f)mps box_body=%d box_pos=(%.3f,%.3f,%.3f)m box_vel=(%.3f,%.3f,%.3f)mps\n",
        summary->final_sphere_box_clearance_m,
        summary->final_max_speed_mps,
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
        summary->box_final.velocity_mps.z);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_sphere_dynamic_box_scope desktop_view=ready box_box=deferred rotation=deferred oriented_boxes=deferred generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->box_box_deferred,
        summary->rotation_deferred,
        summary->oriented_boxes_deferred,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !sphere_box_dyn3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return offset < buffer_size;
}
