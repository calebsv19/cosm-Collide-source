#include "physics/rigid3d/rigid_mixed_shape_runtime_3d.h"

#include "physics/collision3d/collision_contacts_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool mixed3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool mixed3d_finite(double value) {
    return isfinite(value);
}

static double mixed3d_component(BallCollisionVec3 value, int axis) {
    return axis == 0 ? value.x : (axis == 1 ? value.y : value.z);
}

static BallCollisionVec3 mixed3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static double mixed3d_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static bool mixed3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "sphere_box_obstacle_v1") == 0 ||
        strcmp(profile_name, "sphere_box_obstacle_z_up_v2") == 0;
}

static bool mixed3d_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "sphere_box_obstacle_z_up_v2") == 0;
}

static BallCollisionVec3 mixed3d_y_up_to_z_up(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static double mixed3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static BallCollisionVec3 mixed3d_box_min(const BallRigidBody3D* box) {
    const BallCollisionVec3 half = box->shape.data.box.half_extents_m;
    return ball_collision_vec3(
        box->position_m.x - half.x,
        box->position_m.y - half.y,
        box->position_m.z - half.z);
}

static BallCollisionVec3 mixed3d_box_max(const BallRigidBody3D* box) {
    const BallCollisionVec3 half = box->shape.data.box.half_extents_m;
    return ball_collision_vec3(
        box->position_m.x + half.x,
        box->position_m.y + half.y,
        box->position_m.z + half.z);
}

static void mixed3d_record_face_if_close(
    BallRigid3DMixedShapeRuntimeState* state,
    double value,
    double face_value,
    int face_index) {
    if (fabs(value - face_value) <= 0.00001) {
        state->sphere_box_face_contacts[face_index] += 1;
    }
}

static void mixed3d_record_sphere_box_surface_contact(
    BallRigid3DMixedShapeRuntimeState* state,
    BallCollisionVec3 contact_point_m) {
    const BallCollisionVec3 min = mixed3d_box_min(&state->obstacle_box);
    const BallCollisionVec3 max = mixed3d_box_max(&state->obstacle_box);
    mixed3d_record_face_if_close(state, contact_point_m.x, min.x, 0);
    mixed3d_record_face_if_close(state, contact_point_m.x, max.x, 1);
    mixed3d_record_face_if_close(state, contact_point_m.y, min.y, 2);
    mixed3d_record_face_if_close(state, contact_point_m.y, max.y, 3);
    mixed3d_record_face_if_close(state, contact_point_m.z, min.z, 4);
    mixed3d_record_face_if_close(state, contact_point_m.z, max.z, 5);
}

static int mixed3d_distinct_face_count(const int face_contacts[BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT]) {
    int count = 0;
    for (int i = 0; i < BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT; ++i) {
        if (face_contacts[i] > 0) {
            count += 1;
        }
    }
    return count;
}

static int mixed3d_axis_coverage_count(const int face_contacts[BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT]) {
    int count = 0;
    if (face_contacts[0] > 0 || face_contacts[1] > 0) {
        count += 1;
    }
    if (face_contacts[2] > 0 || face_contacts[3] > 0) {
        count += 1;
    }
    if (face_contacts[4] > 0 || face_contacts[5] > 0) {
        count += 1;
    }
    return count;
}

static double mixed3d_obstacle_clearance(const BallRigidBody3D* sphere, const BallRigidBody3D* box) {
    const BallCollisionVec3 min = mixed3d_box_min(box);
    const BallCollisionVec3 max = mixed3d_box_max(box);
    const BallCollisionVec3 closest = ball_collision_vec3(
        mixed3d_clamp(sphere->position_m.x, min.x, max.x),
        mixed3d_clamp(sphere->position_m.y, min.y, max.y),
        mixed3d_clamp(sphere->position_m.z, min.z, max.z));
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(sphere->position_m, closest)) -
        sphere->shape.data.sphere.radius_m;
}

static double mixed3d_min_obstacle_clearance(const BallRigid3DMixedShapeRuntimeState* state) {
    double min_clearance = 1000000.0;
    for (int i = 0; i < state->sphere_count; ++i) {
        const double clearance = mixed3d_obstacle_clearance(&state->spheres[i], &state->obstacle_box);
        if (clearance < min_clearance) {
            min_clearance = clearance;
        }
    }
    return min_clearance;
}

static bool mixed3d_center_inside_obstacle(const BallRigidBody3D* sphere, const BallRigidBody3D* box) {
    const BallCollisionVec3 min = mixed3d_box_min(box);
    const BallCollisionVec3 max = mixed3d_box_max(box);
    return sphere->position_m.x > min.x && sphere->position_m.x < max.x &&
        sphere->position_m.y > min.y && sphere->position_m.y < max.y &&
        sphere->position_m.z > min.z && sphere->position_m.z < max.z;
}

static bool mixed3d_any_center_inside_obstacle(const BallRigid3DMixedShapeRuntimeState* state) {
    for (int i = 0; i < state->sphere_count; ++i) {
        if (mixed3d_center_inside_obstacle(&state->spheres[i], &state->obstacle_box)) {
            return true;
        }
    }
    return false;
}

static double mixed3d_max_speed(const BallRigid3DMixedShapeRuntimeState* state) {
    double max_speed = 0.0;
    for (int i = 0; i < state->sphere_count; ++i) {
        const double speed = mixed3d_speed(&state->spheres[i]);
        if (speed > max_speed) {
            max_speed = speed;
        }
    }
    return max_speed;
}

static bool mixed3d_position_inside_bounds(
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

static bool mixed3d_resolve_sphere_pair(
    BallRigid3DMixedShapeRuntimeState* state,
    int body_a_index,
    int body_b_index,
    int* out_frame_had_contact) {
    BallRigidBody3D* body_a = &state->spheres[body_a_index];
    BallRigidBody3D* body_b = &state->spheres[body_b_index];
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
    if (!(inverse_mass_sum > 0.0) || !mixed3d_finite(inverse_mass_sum)) {
        return false;
    }
    if (normal_speed_before < 0.0) {
        const double normal_impulse = -(1.0 + state->restitution) * normal_speed_before / inverse_mass_sum;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
        body_a->velocity_mps = ball_collision_geometry_vec3_add(
            body_a->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_a->inverse_mass));
        body_b->velocity_mps = ball_collision_geometry_vec3_sub(
            body_b->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_b->inverse_mass));
        state->sphere_sphere_response_events += 1;
        state->total_sphere_sphere_normal_impulse_kg_mps += normal_impulse;
    }

    const double correction = manifold.penetration_depth_m * 0.5;
    body_a->position_m = ball_collision_geometry_vec3_add(
        body_a->position_m,
        ball_collision_geometry_vec3_scale(normal, correction));
    body_b->position_m = ball_collision_geometry_vec3_sub(
        body_b->position_m,
        ball_collision_geometry_vec3_scale(normal, correction));

    state->sphere_sphere_contacts += 1;
    state->position_corrections += 1;
    if (manifold.penetration_depth_m > state->max_sphere_sphere_penetration_m) {
        state->max_sphere_sphere_penetration_m = manifold.penetration_depth_m;
    }
    *out_frame_had_contact = 1;
    return ball_rigid_body_validate_3d(body_a) && ball_rigid_body_validate_3d(body_b);
}

static bool mixed3d_resolve_sphere_box(
    BallRigid3DMixedShapeRuntimeState* state,
    int sphere_index,
    int* out_frame_had_contact) {
    BallRigidBody3D* sphere = &state->spheres[sphere_index];
    BallContactManifold3D manifold;
    if (!ball_contact_sphere_box_3d(
            sphere->id,
            &sphere->shape,
            sphere->position_m,
            state->obstacle_box.id,
            &state->obstacle_box.shape,
            state->obstacle_box.position_m,
            &manifold)) {
        return true;
    }

    const BallCollisionVec3 normal = manifold.normal_from_a_to_b;
    const double normal_speed_before = ball_collision_geometry_vec3_dot(sphere->velocity_mps, normal);
    double normal_impulse = 0.0;
    if (normal_speed_before < 0.0) {
        normal_impulse = -(1.0 + state->restitution) * normal_speed_before * sphere->mass_kg;
        sphere->velocity_mps = ball_collision_geometry_vec3_add(
            sphere->velocity_mps,
            ball_collision_geometry_vec3_scale(normal, normal_impulse * sphere->inverse_mass));
        state->sphere_box_response_events += 1;
        state->total_sphere_box_normal_impulse_kg_mps += normal_impulse;
    }

    sphere->position_m = ball_collision_geometry_vec3_add(
        sphere->position_m,
        ball_collision_geometry_vec3_scale(normal, manifold.penetration_depth_m));
    const double normal_speed_after = ball_collision_geometry_vec3_dot(sphere->velocity_mps, normal);
    const BallRigid3DMixedShapeContactSummary contact = {
        .frame = state->frame,
        .body_a_id = sphere->id,
        .body_b_id = state->obstacle_box.id,
        .contact_point_m = manifold.contact_points_m[0],
        .normal = normal,
        .penetration_m = manifold.penetration_depth_m,
        .normal_speed_before_mps = normal_speed_before,
        .normal_speed_after_mps = normal_speed_after,
        .normal_impulse_kg_mps = normal_impulse,
    };

    state->sphere_box_contacts += 1;
    state->position_corrections += 1;
    mixed3d_record_sphere_box_surface_contact(state, manifold.contact_points_m[0]);
    if (manifold.penetration_depth_m > state->max_sphere_box_penetration_m) {
        state->max_sphere_box_penetration_m = manifold.penetration_depth_m;
    }
    if (state->sphere_box_contacts == 1) {
        state->first_sphere_box_contact = contact;
    }
    state->last_sphere_box_contact = contact;
    *out_frame_had_contact = 1;
    return ball_rigid_body_validate_3d(sphere);
}

static bool mixed3d_resolve_body_wall_contacts(
    BallRigid3DMixedShapeRuntimeState* state,
    BallRigidBody3D* body,
    int* out_frame_had_wall_contact) {
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = mixed3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double limit = is_max_face ? bound - state->sphere_radius_m : bound + state->sphere_radius_m;
        const double position_component = mixed3d_component(body->position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (penetration > 0.0) {
            const double velocity_before = mixed3d_component(body->velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            double normal_impulse = 0.0;
            body->position_m = mixed3d_set_component(body->position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * body->mass_kg;
                body->velocity_mps = mixed3d_set_component(body->velocity_mps, axis, velocity_after);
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

static void mixed3d_store_sample(
    const BallRigid3DMixedShapeRuntimeState* state,
    BallRigid3DMixedShapeRuntimeSample* out_sample) {
    *out_sample = (BallRigid3DMixedShapeRuntimeSample){
        .frame = state->frame,
        .min_obstacle_clearance_m = mixed3d_min_obstacle_clearance(state),
        .max_speed_mps = mixed3d_max_speed(state),
    };
    for (int i = 0; i < state->sphere_count; ++i) {
        out_sample->positions_m[i] = state->spheres[i].position_m;
        out_sample->velocities_mps[i] = state->spheres[i].velocity_mps;
    }
}

bool ball_rigid3d_mixed_shape_runtime_state_init(
    const char* profile_name,
    BallRigid3DMixedShapeRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }
    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "sphere_box_obstacle_z_up_v2";
    if (!mixed3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = mixed3d_profile_is_z_up(resolved_profile);

    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(1.0, 0.0);
    BallRigidBody3D spheres[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallRigidBody3D obstacle_box;
    const double radius = 0.240;
    const BallCollisionShape3D sphere_shape = ball_collision_shape_3d_sphere(radius);
    const BallCollisionShape3D box_shape = ball_collision_shape_3d_box(ball_collision_vec3(0.440, 0.320, 0.440));
    if (!ball_rigid_body_init_dynamic_3d(
            &spheres[0],
            8901,
            sphere_shape,
            ball_collision_vec3(-1.350, 1.180, -0.240),
            ball_collision_vec3(1.550, -0.250, 0.360),
            1.0,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &spheres[1],
            8902,
            sphere_shape,
            ball_collision_vec3(1.300, 1.720, 0.260),
            ball_collision_vec3(-1.420, -0.450, -0.310),
            1.0,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &spheres[2],
            8903,
            sphere_shape,
            ball_collision_vec3(-0.220, 2.420, 1.260),
            ball_collision_vec3(0.250, -0.650, -1.360),
            1.0,
            material) ||
        !ball_rigid_body_init_static_3d(
            &obstacle_box,
            8991,
            box_shape,
            ball_collision_vec3(0.000, 0.590, 0.000),
            ball_collision_quat3d_identity(),
            material)) {
        return false;
    }
    if (z_up) {
        for (int i = 0; i < BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES; ++i) {
            spheres[i].position_m = mixed3d_y_up_to_z_up(
                spheres[i].position_m);
            spheres[i].velocity_mps = mixed3d_y_up_to_z_up(
                spheres[i].velocity_mps);
        }
        obstacle_box.position_m = mixed3d_y_up_to_z_up(
            obstacle_box.position_m);
        obstacle_box.shape.data.box.half_extents_m = ball_collision_vec3(
            box_shape.data.box.half_extents_m.x,
            box_shape.data.box.half_extents_m.z,
            box_shape.data.box.half_extents_m.y);
    }

    *out_state = (BallRigid3DMixedShapeRuntimeState){
        .profile_name = resolved_profile,
        .coordinate_system = z_up
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .frame = 0,
        .dt_s = 1.0 / 60.0,
        .room_size_m = z_up ? ball_collision_vec3(4.0, 4.0, 3.0)
                            : ball_collision_vec3(4.0, 3.0, 4.0),
        .bounds_min_m = z_up ? ball_collision_vec3(-2.0, -2.0, 0.0)
                            : ball_collision_vec3(-2.0, 0.0, -2.0),
        .bounds_max_m = z_up ? ball_collision_vec3(2.0, 2.0, 3.0)
                            : ball_collision_vec3(2.0, 3.0, 2.0),
        .sphere_radius_m = radius,
        .restitution = material.restitution,
        .sphere_count = BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.5)
                            : ball_collision_vec3(0.0, -3.5, 0.0),
        .obstacle_box = obstacle_box,
    };
    for (int i = 0; i < BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES; ++i) {
        out_state->spheres[i] = spheres[i];
        out_state->spheres_initial[i] = spheres[i];
    }
    return true;
}

bool ball_rigid3d_mixed_shape_runtime_state_step(BallRigid3DMixedShapeRuntimeState* state) {
    if (state == NULL || state->sphere_count != BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES) {
        return false;
    }

    for (int i = 0; i < state->sphere_count; ++i) {
        if (state->gravity_enabled) {
            state->spheres[i].velocity_mps = ball_collision_geometry_vec3_add(
                state->spheres[i].velocity_mps,
                ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s));
        }
        state->spheres[i].position_m = ball_collision_geometry_vec3_add(
            state->spheres[i].position_m,
            ball_collision_geometry_vec3_scale(state->spheres[i].velocity_mps, state->dt_s));
    }
    if (state->gravity_enabled) {
        state->gravity_integration_frames += 1;
    }
    state->frame += 1;

    int frame_had_sphere_sphere = 0;
    int frame_had_sphere_box = 0;
    int frame_had_wall = 0;
    for (int i = 0; i < state->sphere_count; ++i) {
        if (!mixed3d_resolve_sphere_box(state, i, &frame_had_sphere_box)) {
            return false;
        }
    }
    for (int i = 0; i < state->sphere_count; ++i) {
        for (int j = i + 1; j < state->sphere_count; ++j) {
            if (!mixed3d_resolve_sphere_pair(state, i, j, &frame_had_sphere_sphere)) {
                return false;
            }
        }
    }
    for (int i = 0; i < state->sphere_count; ++i) {
        if (!mixed3d_resolve_body_wall_contacts(state, &state->spheres[i], &frame_had_wall)) {
            return false;
        }
    }
    if (frame_had_sphere_sphere) {
        state->sphere_sphere_contact_frames += 1;
    }
    if (frame_had_sphere_box) {
        state->sphere_box_contact_frames += 1;
    }
    if (frame_had_wall) {
        state->wall_contact_frames += 1;
    }
    for (int i = 0; i < state->sphere_count; ++i) {
        if (!mixed3d_position_inside_bounds(
                state->spheres[i].position_m,
                state->bounds_min_m,
                state->bounds_max_m,
                state->sphere_radius_m)) {
            state->containment_violations += 1;
        }
    }
    const double post_solve_clearance_m = mixed3d_min_obstacle_clearance(state);
    if (post_solve_clearance_m < -0.0000001) {
        const double overlap_m = -post_solve_clearance_m;
        state->post_solve_obstacle_overlap_frames += 1;
        if (overlap_m > state->max_post_solve_obstacle_overlap_m) {
            state->max_post_solve_obstacle_overlap_m = overlap_m;
        }
    }
    if (mixed3d_any_center_inside_obstacle(state)) {
        state->center_inside_obstacle_frames += 1;
    }
    return true;
}

bool ball_rigid3d_mixed_shape_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMixedShapeRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    BallRigid3DMixedShapeRuntimeState state;
    if (!ball_rigid3d_mixed_shape_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 240;
    static const int sample_frames[BALL_RIGID3D_MIXED_SHAPE_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    BallRigid3DMixedShapeRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = mixed3d_profile_is_z_up(state.profile_name)
            ? "rigid3d_runtime_sphere_box_obstacle_z_up_v2"
            : "rigid3d_runtime_sphere_box_obstacle_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_sphere_contacts = 1,
        .phase_sphere_box_contacts = 1,
        .phase_wall_contacts = 1,
        .phase_gravity_integration = 1,
        .phase_bounds_readback = 1,
        .frames = frames,
        .dt_s = state.dt_s,
        .body_count = state.sphere_count + 1 + 6,
        .dynamic_bodies = state.sphere_count,
        .static_boxes = 1,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .bounds_min_m = state.bounds_min_m,
        .bounds_max_m = state.bounds_max_m,
        .sphere_radius_m = state.sphere_radius_m,
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = BALL_RIGID3D_MIXED_SHAPE_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .dynamic_boxes_deferred = 1,
        .oriented_boxes_deferred = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .obstacle_box = state.obstacle_box,
    };
    for (int i = 0; i < state.sphere_count; ++i) {
        summary.spheres_initial[i] = state.spheres_initial[i];
    }

    int next_sample = 0;
    while (next_sample < BALL_RIGID3D_MIXED_SHAPE_SAMPLE_COUNT) {
        if (state.frame == sample_frames[next_sample]) {
            mixed3d_store_sample(&state, &summary.samples[next_sample]);
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_mixed_shape_runtime_state_step(&state) || state.frame > frames) {
            return false;
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.sphere_sphere_contacts = state.sphere_sphere_contacts;
    summary.sphere_sphere_contact_frames = state.sphere_sphere_contact_frames;
    summary.sphere_sphere_response_events = state.sphere_sphere_response_events;
    summary.sphere_box_contacts = state.sphere_box_contacts;
    summary.sphere_box_contact_frames = state.sphere_box_contact_frames;
    summary.sphere_box_response_events = state.sphere_box_response_events;
    for (int i = 0; i < BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT; ++i) {
        summary.sphere_box_face_contacts[i] = state.sphere_box_face_contacts[i];
    }
    summary.sphere_box_distinct_faces = mixed3d_distinct_face_count(summary.sphere_box_face_contacts);
    summary.sphere_box_axis_coverage_count = mixed3d_axis_coverage_count(summary.sphere_box_face_contacts);
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_events = state.wall_response_events;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    summary.post_solve_obstacle_overlap_frames = state.post_solve_obstacle_overlap_frames;
    summary.center_inside_obstacle_frames = state.center_inside_obstacle_frames;
    summary.max_sphere_sphere_penetration_m = state.max_sphere_sphere_penetration_m;
    summary.max_sphere_box_penetration_m = state.max_sphere_box_penetration_m;
    summary.max_post_solve_obstacle_overlap_m = state.max_post_solve_obstacle_overlap_m;
    summary.total_sphere_sphere_normal_impulse_kg_mps = state.total_sphere_sphere_normal_impulse_kg_mps;
    summary.total_sphere_box_normal_impulse_kg_mps = state.total_sphere_box_normal_impulse_kg_mps;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.final_min_obstacle_clearance_m = mixed3d_min_obstacle_clearance(&state);
    summary.final_max_speed_mps = mixed3d_max_speed(&state);
    summary.final_inside_bounds = 1;
    for (int i = 0; i < state.sphere_count; ++i) {
        summary.spheres_final[i] = state.spheres[i];
        if (!mixed3d_position_inside_bounds(
                state.spheres[i].position_m,
                state.bounds_min_m,
                state.bounds_max_m,
                state.sphere_radius_m)) {
            summary.final_inside_bounds = 0;
        }
    }
    summary.first_sphere_box_contact = state.first_sphere_box_contact;
    summary.last_sphere_box_contact = state.last_sphere_box_contact;

    if (summary.sphere_box_contacts < 1 ||
        summary.sphere_box_response_events < 1 ||
        summary.wall_contacts < 1 ||
        summary.sphere_box_distinct_faces < 1 ||
        summary.sphere_box_axis_coverage_count < 1 ||
        summary.containment_violations != 0 ||
        summary.post_solve_obstacle_overlap_frames != 0 ||
        summary.center_inside_obstacle_frames != 0 ||
        summary.final_inside_bounds != 1 ||
        !mixed3d_finite(summary.final_min_obstacle_clearance_m) ||
        !mixed3d_finite(summary.final_max_speed_mps)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_mixed_shape_runtime_summary_write(
    const BallRigid3DMixedShapeRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[2048];
    size_t offset = 0;
    buffer[0] = '\0';

    const BallCollisionVec3 half = summary->obstacle_box.shape.data.box.half_extents_m;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_boxes=%d static_faces=%d sphere_radius=%.3fm obstacle_box=(%.3f,%.3f,%.3f)m half=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name,
        summary->mode_name,
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_boxes,
        summary->static_faces,
        summary->sphere_radius_m,
        summary->obstacle_box.position_m.x,
        summary->obstacle_box.position_m.y,
        summary->obstacle_box.position_m.z,
        half.x,
        half.y,
        half.z,
        summary->room_size_m.x,
        summary->room_size_m.y,
        summary->room_size_m.z,
        summary->restitution);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(line, sizeof(line),
        "rigid3d_runtime_mixed_shape_coordinate_system=%s\n",
        summary->coordinate_system);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_gravity enabled=%d acceleration=(%.3f,%.3f,%.3f)mps2 integration_frames=%d\n",
        summary->gravity_enabled,
        summary->gravity_mps2.x,
        summary->gravity_mps2.y,
        summary->gravity_mps2.z,
        summary->gravity_integration_frames);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_contacts sphere_sphere_frames=%d sphere_sphere_contacts=%d sphere_sphere_responses=%d sphere_box_frames=%d sphere_box_contacts=%d sphere_box_responses=%d wall_frames=%d wall_contacts=%d wall_responses=%d position_corrections=%d max_sphere_sphere_penetration=%.6fm max_sphere_box_penetration=%.6fm containment_violations=%d\n",
        summary->sphere_sphere_contact_frames,
        summary->sphere_sphere_contacts,
        summary->sphere_sphere_response_events,
        summary->sphere_box_contact_frames,
        summary->sphere_box_contacts,
        summary->sphere_box_response_events,
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_events,
        summary->position_corrections,
        summary->max_sphere_sphere_penetration_m,
        summary->max_sphere_box_penetration_m,
        summary->containment_violations);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_sphere_box_surface face_contacts=[x-:%d x+:%d y-:%d y+:%d z-:%d z+:%d] distinct_faces=%d axis_coverage=%d\n",
        summary->sphere_box_face_contacts[0],
        summary->sphere_box_face_contacts[1],
        summary->sphere_box_face_contacts[2],
        summary->sphere_box_face_contacts[3],
        summary->sphere_box_face_contacts[4],
        summary->sphere_box_face_contacts[5],
        summary->sphere_box_distinct_faces,
        summary->sphere_box_axis_coverage_count);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_obstacle_integrity post_solve_overlap_frames=%d max_post_solve_overlap=%.6fm center_inside_frames=%d final_min_clearance=%.6fm\n",
        summary->post_solve_obstacle_overlap_frames,
        summary->max_post_solve_obstacle_overlap_m,
        summary->center_inside_obstacle_frames,
        summary->final_min_obstacle_clearance_m);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DMixedShapeContactSummary first = summary->first_sphere_box_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_first_sphere_box frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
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
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DMixedShapeContactSummary last = summary->last_sphere_box_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_last_sphere_box frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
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
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DMixedShapeRuntimeSample sample = summary->samples[i];
        snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_mixed_shape_sample[%d]=frame=%d min_obstacle_clearance=%.3fm max_speed=%.3fmps b0=(%.3f,%.3f,%.3f)m b1=(%.3f,%.3f,%.3f)m b2=(%.3f,%.3f,%.3f)m\n",
            i,
            sample.frame,
            sample.min_obstacle_clearance_m,
            sample.max_speed_mps,
            sample.positions_m[0].x,
            sample.positions_m[0].y,
            sample.positions_m[0].z,
            sample.positions_m[1].x,
            sample.positions_m[1].y,
            sample.positions_m[1].z,
            sample.positions_m[2].x,
            sample.positions_m[2].y,
            sample.positions_m[2].z);
        if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_final min_obstacle_clearance=%.3fm max_speed=%.3fmps inside=%d b0=(%.3f,%.3f,%.3f)m v0=(%.3f,%.3f,%.3f)mps b1=(%.3f,%.3f,%.3f)m v1=(%.3f,%.3f,%.3f)mps b2=(%.3f,%.3f,%.3f)m v2=(%.3f,%.3f,%.3f)mps\n",
        summary->final_min_obstacle_clearance_m,
        summary->final_max_speed_mps,
        summary->final_inside_bounds,
        summary->spheres_final[0].position_m.x,
        summary->spheres_final[0].position_m.y,
        summary->spheres_final[0].position_m.z,
        summary->spheres_final[0].velocity_mps.x,
        summary->spheres_final[0].velocity_mps.y,
        summary->spheres_final[0].velocity_mps.z,
        summary->spheres_final[1].position_m.x,
        summary->spheres_final[1].position_m.y,
        summary->spheres_final[1].position_m.z,
        summary->spheres_final[1].velocity_mps.x,
        summary->spheres_final[1].velocity_mps.y,
        summary->spheres_final[1].velocity_mps.z,
        summary->spheres_final[2].position_m.x,
        summary->spheres_final[2].position_m.y,
        summary->spheres_final[2].position_m.z,
        summary->spheres_final[2].velocity_mps.x,
        summary->spheres_final[2].velocity_mps.y,
        summary->spheres_final[2].velocity_mps.z);
    if (!mixed3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_mixed_shape_scope desktop_view=ready dynamic_boxes=deferred oriented_boxes=deferred generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->dynamic_boxes_deferred,
        summary->oriented_boxes_deferred,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return mixed3d_append(buffer, buffer_size, &offset, line);
}
