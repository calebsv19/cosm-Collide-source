#include "physics/rigid3d/rigid_dynamic_box_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_gravity_frame_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool dynamic_box3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static bool dynamic_box3d_finite(double value) {
    return isfinite(value);
}

static const char* dynamic_box3d_face_name(int face_index) {
    static const char* names[6] = {"x_min", "x_max", "y_min", "y_max", "z_min", "z_max"};
    if (face_index < 0 || face_index >= 6) {
        return "invalid";
    }
    return names[face_index];
}

static double dynamic_box3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 dynamic_box3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static BallCollisionVec3 dynamic_box3d_face_normal(int face_index) {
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

static double dynamic_box3d_speed(const BallRigidBody3D* body) {
    return ball_collision_geometry_vec3_length(body->velocity_mps);
}

static double dynamic_box3d_min_clearance(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    BallCollisionVec3 half_extents) {
    double min_clearance = position.x - (bounds_min.x + half_extents.x);
    const double clearances[5] = {
        (bounds_max.x - half_extents.x) - position.x,
        position.y - (bounds_min.y + half_extents.y),
        (bounds_max.y - half_extents.y) - position.y,
        position.z - (bounds_min.z + half_extents.z),
        (bounds_max.z - half_extents.z) - position.z,
    };
    for (int i = 0; i < 5; ++i) {
        if (clearances[i] < min_clearance) {
            min_clearance = clearances[i];
        }
    }
    return min_clearance;
}

static bool dynamic_box3d_inside_bounds(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    BallCollisionVec3 half_extents) {
    return dynamic_box3d_min_clearance(position, bounds_min, bounds_max, half_extents) >= -0.0000001;
}

static int dynamic_box3d_distinct_face_count(const int face_contacts[6]) {
    int count = 0;
    for (int i = 0; i < 6; ++i) {
        if (face_contacts[i] > 0) {
            count += 1;
        }
    }
    return count;
}

static int dynamic_box3d_axis_coverage(const int face_contacts[6]) {
    int count = 0;
    for (int axis = 0; axis < 3; ++axis) {
        if (face_contacts[axis * 2] > 0 || face_contacts[axis * 2 + 1] > 0) {
            count += 1;
        }
    }
    return count;
}

static bool dynamic_box3d_profile_is_supported(const char* profile_name) {
    return strcmp(profile_name, "dynamic_box_bounded_v1") == 0 ||
        strcmp(profile_name, "dynamic_box_bounded_z_up_v2") == 0;
}

static BallCollisionVec3 dynamic_box3d_y_up_to_z_up(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

bool ball_rigid3d_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DDynamicBoxRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "dynamic_box_bounded_z_up_v2";
    if (!dynamic_box3d_profile_is_supported(resolved_profile)) {
        return false;
    }
    const bool z_up = strcmp(resolved_profile, "dynamic_box_bounded_z_up_v2") == 0;

    const double dt_s = 1.0 / 60.0;
    const double restitution = 1.0;
    const double mass_kg = 2.0;
    const BallCollisionVec3 legacy_half_extents = ball_collision_vec3(0.420, 0.280, 0.320);
    const BallCollisionVec3 half_extents = z_up
        ? ball_collision_vec3(legacy_half_extents.x, legacy_half_extents.z, legacy_half_extents.y)
        : legacy_half_extents;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D shape = ball_collision_shape_3d_box(half_extents);

    BallRigid3DDynamicBoxRuntimeState state = {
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
        .half_extents_m = half_extents,
        .restitution = restitution,
        .gravity_enabled = 1,
        .gravity_mps2 = z_up
            ? ball_rigid_gravity_z_up_3d(3.500)
            : ball_collision_vec3(0.0, -3.500, 0.0),
    };

    const BallCollisionVec3 legacy_position = ball_collision_vec3(-1.150, 1.350, -1.050);
    const BallCollisionVec3 legacy_velocity = ball_collision_vec3(1.200, 1.150, 0.900);

    if (!ball_rigid_body_init_dynamic_3d(
            &state.body,
            9001,
            shape,
            z_up ? dynamic_box3d_y_up_to_z_up(legacy_position) : legacy_position,
            z_up ? dynamic_box3d_y_up_to_z_up(legacy_velocity) : legacy_velocity,
            mass_kg,
            material)) {
        return false;
    }
    state.body_initial = state.body;
    *out_state = state;
    return true;
}

bool ball_rigid3d_dynamic_box_runtime_state_step(BallRigid3DDynamicBoxRuntimeState* state) {
    if (state == NULL || !ball_rigid_body_validate_3d(&state->body)) {
        return false;
    }

    if (state->gravity_enabled) {
        if (!ball_rigid_gravity_integrate_velocity_3d(
                &state->body, state->gravity_mps2, state->dt_s)) {
            return false;
        }
        state->gravity_integration_frames += 1;
    }

    state->body.position_m = ball_collision_geometry_vec3_add(
        state->body.position_m,
        ball_collision_geometry_vec3_scale(state->body.velocity_mps, state->dt_s));
    state->frame += 1;

    int frame_had_wall_contact = 0;
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = dynamic_box3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double extent = dynamic_box3d_component(state->half_extents_m, axis);
        const double limit = is_max_face ? bound - extent : bound + extent;
        const double position_component = dynamic_box3d_component(state->body.position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (penetration > 0.0) {
            const double velocity_before = dynamic_box3d_component(state->body.velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            double normal_impulse = 0.0;

            state->body.position_m = dynamic_box3d_set_component(state->body.position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * state->body.mass_kg;
                state->body.velocity_mps = dynamic_box3d_set_component(state->body.velocity_mps, axis, velocity_after);
                state->wall_response_events += 1;
            }

            const double normal_speed_after =
                ball_collision_geometry_vec3_dot(state->body.velocity_mps, dynamic_box3d_face_normal(face));
            const BallRigid3DDynamicBoxWallContactSummary contact = {
                .frame = state->frame,
                .body_id = state->body.id,
                .face_name = dynamic_box3d_face_name(face),
                .normal = dynamic_box3d_face_normal(face),
                .penetration_m = penetration,
                .position_after_m = state->body.position_m,
                .velocity_after_mps = state->body.velocity_mps,
                .normal_speed_before_mps = normal_speed_before,
                .normal_speed_after_mps = normal_speed_after,
                .normal_impulse_kg_mps = normal_impulse,
            };

            state->wall_contacts += 1;
            state->position_corrections += 1;
            state->total_wall_normal_impulse_kg_mps += normal_impulse;
            state->face_contacts[face] += 1;
            if (penetration > state->max_wall_penetration_m) {
                state->max_wall_penetration_m = penetration;
            }
            if (state->wall_contacts == 1) {
                state->first_wall_contact = contact;
            }
            state->last_wall_contact = contact;
            frame_had_wall_contact = 1;
        }
    }

    if (frame_had_wall_contact) {
        state->wall_contact_frames += 1;
    }
    if (!dynamic_box3d_inside_bounds(
            state->body.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            state->half_extents_m)) {
        state->containment_violations += 1;
    }
    return ball_rigid_body_validate_3d(&state->body);
}

static void dynamic_box3d_store_sample(
    const BallRigid3DDynamicBoxRuntimeState* state,
    BallRigid3DDynamicBoxRuntimeSample* sample) {
    sample->frame = state->frame;
    sample->position_m = state->body.position_m;
    sample->velocity_mps = state->body.velocity_mps;
    sample->min_clearance_m = dynamic_box3d_min_clearance(
        state->body.position_m,
        state->bounds_min_m,
        state->bounds_max_m,
        state->half_extents_m);
    sample->speed_mps = dynamic_box3d_speed(&state->body);
}

bool ball_rigid3d_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DDynamicBoxRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DDynamicBoxRuntimeState state;
    if (!ball_rigid3d_dynamic_box_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 240;
    static const int sample_frames[BALL_RIGID3D_DYNAMIC_BOX_SAMPLE_COUNT] = {0, 60, 120, 180, 240};
    BallRigid3DDynamicBoxRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = strcmp(state.profile_name, "dynamic_box_bounded_z_up_v2") == 0
            ? "rigid3d_runtime_dynamic_box_bounded_z_up_v2"
            : "rigid3d_runtime_dynamic_box_bounded_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_box_wall_contacts = 1,
        .phase_gravity_integration = 1,
        .phase_bounds_readback = 1,
        .frames = frames,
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
        .sample_count = BALL_RIGID3D_DYNAMIC_BOX_SAMPLE_COUNT,
        .desktop_view_ready = 1,
        .sphere_contacts_deferred = 1,
        .box_box_deferred = 1,
        .rotation_deferred = 1,
        .oriented_boxes_deferred = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .body_initial = state.body_initial,
    };

    int next_sample = 0;
    while (next_sample < BALL_RIGID3D_DYNAMIC_BOX_SAMPLE_COUNT) {
        if (state.frame == sample_frames[next_sample]) {
            dynamic_box3d_store_sample(&state, &summary.samples[next_sample]);
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_dynamic_box_runtime_state_step(&state) || state.frame > frames) {
            return false;
        }
    }

    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_events = state.wall_response_events;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    for (int i = 0; i < 6; ++i) {
        summary.face_contacts[i] = state.face_contacts[i];
    }
    summary.distinct_wall_faces = dynamic_box3d_distinct_face_count(state.face_contacts);
    summary.axis_coverage = dynamic_box3d_axis_coverage(state.face_contacts);
    summary.max_wall_penetration_m = state.max_wall_penetration_m;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.final_min_clearance_m = dynamic_box3d_min_clearance(
        state.body.position_m,
        state.bounds_min_m,
        state.bounds_max_m,
        state.half_extents_m);
    summary.final_speed_mps = dynamic_box3d_speed(&state.body);
    summary.final_inside_bounds = dynamic_box3d_inside_bounds(
        state.body.position_m,
        state.bounds_min_m,
        state.bounds_max_m,
        state.half_extents_m) ? 1 : 0;
    summary.body_final = state.body;
    summary.first_wall_contact = state.first_wall_contact;
    summary.last_wall_contact = state.last_wall_contact;

    if (summary.wall_contacts < 3 ||
        summary.wall_response_events < 3 ||
        summary.distinct_wall_faces < 3 ||
        summary.axis_coverage < 3 ||
        summary.containment_violations != 0 ||
        summary.final_inside_bounds != 1 ||
        !dynamic_box3d_finite(summary.final_min_clearance_m) ||
        !dynamic_box3d_finite(summary.final_speed_mps)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_dynamic_box_runtime_summary_write(
    const BallRigid3DDynamicBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    char line[1600];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d half_extents=(%.3f,%.3f,%.3f)m room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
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
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_coordinate_system=%s\n",
        summary->coordinate_system);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_gravity enabled=%d acceleration=(%.3f,%.3f,%.3f)mps2 integration_frames=%d\n",
        summary->gravity_enabled,
        summary->gravity_mps2.x,
        summary->gravity_mps2.y,
        summary->gravity_mps2.z,
        summary->gravity_integration_frames);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_contacts wall_contact_frames=%d wall_contacts=%d wall_responses=%d position_corrections=%d max_wall_penetration=%.6fm total_normal_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_events,
        summary->position_corrections,
        summary->max_wall_penetration_m,
        summary->total_wall_normal_impulse_kg_mps,
        summary->containment_violations);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_face_counts x_min=%d x_max=%d y_min=%d y_max=%d z_min=%d z_max=%d distinct_faces=%d axis_coverage=%d\n",
        summary->face_contacts[0],
        summary->face_contacts[1],
        summary->face_contacts[2],
        summary->face_contacts[3],
        summary->face_contacts[4],
        summary->face_contacts[5],
        summary->distinct_wall_faces,
        summary->axis_coverage);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_initial body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps\n",
        summary->body_initial.id,
        summary->body_initial.position_m.x,
        summary->body_initial.position_m.y,
        summary->body_initial.position_m.z,
        summary->body_initial.velocity_mps.x,
        summary->body_initial.velocity_mps.y,
        summary->body_initial.velocity_mps.z);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DDynamicBoxWallContactSummary first = summary->first_wall_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_first_contact frame=%d face=%s normal=(%.3f,%.3f,%.3f) penetration=%.6fm pos=(%.3f,%.3f,%.3f)m vel_after=(%.3f,%.3f,%.3f)mps normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        first.frame,
        first.face_name,
        first.normal.x,
        first.normal.y,
        first.normal.z,
        first.penetration_m,
        first.position_after_m.x,
        first.position_after_m.y,
        first.position_after_m.z,
        first.velocity_after_mps.x,
        first.velocity_after_mps.y,
        first.velocity_after_mps.z,
        first.normal_speed_before_mps,
        first.normal_speed_after_mps,
        first.normal_impulse_kg_mps);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DDynamicBoxWallContactSummary last = summary->last_wall_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_last_contact frame=%d face=%s normal=(%.3f,%.3f,%.3f) penetration=%.6fm pos=(%.3f,%.3f,%.3f)m vel_after=(%.3f,%.3f,%.3f)mps normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        last.frame,
        last.face_name,
        last.normal.x,
        last.normal.y,
        last.normal.z,
        last.penetration_m,
        last.position_after_m.x,
        last.position_after_m.y,
        last.position_after_m.z,
        last.velocity_after_mps.x,
        last.velocity_after_mps.y,
        last.velocity_after_mps.z,
        last.normal_speed_before_mps,
        last.normal_speed_after_mps,
        last.normal_impulse_kg_mps);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DDynamicBoxRuntimeSample sample = summary->samples[i];
        snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_dynamic_box_sample[%d]=frame=%d min_clearance=%.3fm speed=%.3fmps pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps\n",
            i,
            sample.frame,
            sample.min_clearance_m,
            sample.speed_mps,
            sample.position_m.x,
            sample.position_m.y,
            sample.position_m.z,
            sample.velocity_mps.x,
            sample.velocity_mps.y,
            sample.velocity_mps.z);
        if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_final body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps inside=%d min_clearance=%.6fm speed=%.3fmps\n",
        summary->body_final.id,
        summary->body_final.position_m.x,
        summary->body_final.position_m.y,
        summary->body_final.position_m.z,
        summary->body_final.velocity_mps.x,
        summary->body_final.velocity_mps.y,
        summary->body_final.velocity_mps.z,
        summary->final_inside_bounds,
        summary->final_min_clearance_m,
        summary->final_speed_mps);
    if (!dynamic_box3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_dynamic_box_scope desktop_view=ready sphere_contacts=deferred box_box=deferred rotation=deferred oriented_boxes=deferred generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->sphere_contacts_deferred,
        summary->box_box_deferred,
        summary->rotation_deferred,
        summary->oriented_boxes_deferred,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return dynamic_box3d_append(buffer, buffer_size, &offset, line);
}
