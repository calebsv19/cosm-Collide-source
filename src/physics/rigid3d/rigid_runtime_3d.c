#include "physics/rigid3d/rigid_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool runtime3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static double runtime3d_sphere_plane_signed_distance(
    BallCollisionVec3 sphere_center_m,
    BallCollisionVec3 plane_normal,
    double plane_offset_m) {
    return ball_collision_geometry_vec3_dot(sphere_center_m, plane_normal) - plane_offset_m;
}

static double runtime3d_overlap_from_signed_distance(double radius_m, double signed_distance_m) {
    const double overlap = radius_m - signed_distance_m;
    return overlap > 0.0 ? overlap : 0.0;
}

static bool runtime3d_finite(double value) {
    return isfinite(value);
}

static double runtime3d_abs(double value) {
    return value < 0.0 ? -value : value;
}

static const char* runtime3d_box_face_name(int face_index) {
    static const char* names[6] = {"x_min", "x_max", "y_min", "y_max", "z_min", "z_max"};
    if (face_index < 0 || face_index >= 6) {
        return "invalid";
    }
    return names[face_index];
}

static BallCollisionVec3 runtime3d_box_face_normal(int face_index) {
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

static double runtime3d_component(BallCollisionVec3 value, int axis) {
    if (axis == 0) {
        return value.x;
    }
    if (axis == 1) {
        return value.y;
    }
    return value.z;
}

static BallCollisionVec3 runtime3d_set_component(BallCollisionVec3 value, int axis, double component) {
    if (axis == 0) {
        value.x = component;
    } else if (axis == 1) {
        value.y = component;
    } else {
        value.z = component;
    }
    return value;
}

static double runtime3d_min_clearance(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    double radius) {
    double min_clearance = position.x - (bounds_min.x + radius);
    const double clearances[5] = {
        (bounds_max.x - radius) - position.x,
        position.y - (bounds_min.y + radius),
        (bounds_max.y - radius) - position.y,
        position.z - (bounds_min.z + radius),
        (bounds_max.z - radius) - position.z,
    };
    for (int i = 0; i < 5; ++i) {
        if (clearances[i] < min_clearance) {
            min_clearance = clearances[i];
        }
    }
    return min_clearance;
}

static bool runtime3d_position_inside_bounds(
    BallCollisionVec3 position,
    BallCollisionVec3 bounds_min,
    BallCollisionVec3 bounds_max,
    double radius) {
    const double min_clearance = runtime3d_min_clearance(position, bounds_min, bounds_max, radius);
    return min_clearance >= -0.0000001;
}

bool ball_rigid3d_runtime_step_summary_init(
    const char* profile_name,
    BallRigid3DRuntimeStepSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "solver_fixture_z_up_v2";
    const bool z_up=strcmp(resolved_profile,"solver_fixture_z_up_v2")==0;
    if(!z_up&&strcmp(resolved_profile,"solver_fixture_v1")!=0) return false;
    BallRigid3DSolverResponseSummary solver_response;
    if (!ball_rigid3d_solver_response_summary_init(z_up?"basic_z_up_v2":"basic_v1", &solver_response)) {
        return false;
    }

    const double dt_s = 1.0 / 60.0;
    BallRigidBody3D body_after_step = solver_response.body_after;
    const BallCollisionVec3 position_delta_m =
        ball_collision_geometry_vec3_scale(body_after_step.velocity_mps, dt_s);
    body_after_step.position_m = ball_collision_geometry_vec3_add(body_after_step.position_m, position_delta_m);
    if (!ball_rigid_body_validate_3d(&body_after_step)) {
        return false;
    }

    const BallCollisionVec3 plane_normal = solver_response.point.normal;
    const double plane_offset_m = 0.0;
    const double signed_before = runtime3d_sphere_plane_signed_distance(
        solver_response.body_before.position_m,
        plane_normal,
        plane_offset_m);
    const double signed_after = runtime3d_sphere_plane_signed_distance(
        body_after_step.position_m,
        plane_normal,
        plane_offset_m);
    const double overlap_before = runtime3d_overlap_from_signed_distance(
        solver_response.body_before.shape.data.sphere.radius_m,
        signed_before);
    const double overlap_after = runtime3d_overlap_from_signed_distance(
        body_after_step.shape.data.sphere.radius_m,
        signed_after);
    const double overlap_reduction = overlap_before - overlap_after;

    if (!runtime3d_finite(signed_before) ||
        !runtime3d_finite(signed_after) ||
        !runtime3d_finite(overlap_before) ||
        !runtime3d_finite(overlap_after) ||
        !runtime3d_finite(overlap_reduction)) {
        return false;
    }

    *out_summary = (BallRigid3DRuntimeStepSummary){
        .profile_name = resolved_profile,
        .mode_name = z_up?"rigid3d_runtime_step_solver_fixture_z_up_v2":"rigid3d_runtime_step_solver_fixture_v1",
        .coordinate_system = z_up?"right_handed_z_up_meters":"right_handed_y_up_meters",
        .phase_contact_generation = 1,
        .phase_contact_world = 1,
        .phase_solver_response = 1,
        .phase_velocity_integration = 1,
        .phase_position_integration = 1,
        .phase_runtime_readback = 1,
        .frames = 1,
        .dt_s = dt_s,
        .body_count = 2,
        .dynamic_bodies = 1,
        .static_bodies = 1,
        .contacts = solver_response.contacts,
        .solver_points = solver_response.prepared_points,
        .response_applied_frames = solver_response.normal_speed_changed ? 1 : 0,
        .same_frame_response_frames = solver_response.normal_speed_changed ? 1 : 0,
        .position_integrated_frames = 1,
        .position_correction_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .artifact_static_fixture_only = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .signed_distance_before_m = signed_before,
        .signed_distance_after_m = signed_after,
        .overlap_before_m = overlap_before,
        .overlap_after_m = overlap_after,
        .overlap_reduction_m = overlap_reduction,
        .solver_response = solver_response,
        .body_before = solver_response.body_before,
        .body_after_solve = solver_response.body_after,
        .body_after_step = body_after_step,
        .position_delta_m = position_delta_m,
    };
    return true;
}

bool ball_rigid3d_runtime_step_summary_write(
    const BallRigid3DRuntimeStepSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_step profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static=%d contacts=%d solver_points=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
        summary->frames,
        summary->dt_s,
        summary->body_count,
        summary->dynamic_bodies,
        summary->static_bodies,
        summary->contacts,
        summary->solver_points);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(line,sizeof(line),"rigid3d_runtime_step_coordinate_system=%s\n",
        summary->coordinate_system != NULL ? summary->coordinate_system : "unspecified");
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) return false;

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_phases contact_generation=%d contact_world=%d solver_response=%d velocity_integration=%d position_integration=%d position_correction=deferred runtime_readback=%d\n",
        summary->phase_contact_generation,
        summary->phase_contact_world,
        summary->phase_solver_response,
        summary->phase_velocity_integration,
        summary->phase_position_integration,
        summary->phase_runtime_readback);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_body body=%d pos_before=(%.3f,%.3f,%.3f)m vel_before=(%.3f,%.3f,%.3f)mps vel_after_solve=(%.3f,%.3f,%.3f)mps pos_after_step=(%.3f,%.3f,%.3f)m delta=(%.3f,%.3f,%.3f)m\n",
        summary->body_before.id,
        summary->body_before.position_m.x,
        summary->body_before.position_m.y,
        summary->body_before.position_m.z,
        summary->body_before.velocity_mps.x,
        summary->body_before.velocity_mps.y,
        summary->body_before.velocity_mps.z,
        summary->body_after_solve.velocity_mps.x,
        summary->body_after_solve.velocity_mps.y,
        summary->body_after_solve.velocity_mps.z,
        summary->body_after_step.position_m.x,
        summary->body_after_step.position_m.y,
        summary->body_after_step.position_m.z,
        summary->position_delta_m.x,
        summary->position_delta_m.y,
        summary->position_delta_m.z);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_contact body_a=%d body_b=%d normal=(%.3f,%.3f,%.3f) signed_distance_before=%.6fm signed_distance_after=%.6fm overlap_before=%.6fm overlap_after=%.6fm overlap_reduction=%.6fm same_frame_response=%d\n",
        summary->solver_response.point.body_a_id,
        summary->solver_response.point.body_b_id,
        summary->solver_response.point.normal.x,
        summary->solver_response.point.normal.y,
        summary->solver_response.point.normal.z,
        summary->signed_distance_before_m,
        summary->signed_distance_after_m,
        summary->overlap_before_m,
        summary->overlap_after_m,
        summary->overlap_reduction_m,
        summary->same_frame_response_frames);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_solver normal_speed_before=%.3fmps normal_speed_after=%.3fmps normal_impulse=%.3fkg_mps response_applied_frames=%d manual_velocity_edits=%d manual_angular_edits=%d\n",
        summary->solver_response.point.normal_speed_before_mps,
        summary->solver_response.point.normal_speed_after_mps,
        summary->solver_response.point.normal_impulse_kg_mps,
        summary->response_applied_frames,
        summary->solver_response.manual_velocity_edits,
        summary->solver_response.manual_angular_edits);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_scope random_scene=deferred sdl=deferred artifact=static_fixture_only stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d\n",
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->artifact_static_fixture_only,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return runtime3d_append(buffer, buffer_size, &offset, line);
}

bool ball_rigid3d_bounded_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DBoundedBoxRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "bounded_box_z_up_v2";
    const bool z_up = strcmp(resolved_profile,"bounded_box_z_up_v2")==0;
    if(!z_up && strcmp(resolved_profile,"bounded_box_v1")!=0) return false;
    const double dt_s = 1.0 / 60.0;
    const double radius_m = 0.250;
    const double restitution = 1.0;
    const double mass_kg = 1.0;
    const BallCollisionVec3 room_size = z_up?ball_collision_vec3(4.0,4.0,3.0):ball_collision_vec3(4.0,3.0,4.0);
    const BallCollisionVec3 bounds_min = z_up?ball_collision_vec3(-2.0,-2.0,0.0):ball_collision_vec3(-2.0,0.0,-2.0);
    const BallCollisionVec3 bounds_max = z_up?ball_collision_vec3(2.0,2.0,3.0):ball_collision_vec3(2.0,3.0,2.0);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(radius_m);
    BallRigidBody3D body;

    if (!ball_rigid_body_init_dynamic_3d(
            &body,
            8501,
            sphere,
            z_up?ball_collision_vec3(-1.350,1.100,0.750):ball_collision_vec3(-1.350,0.750,-1.100),
            z_up?ball_collision_vec3(1.350,-1.000,1.100):ball_collision_vec3(1.350,1.100,1.000),
            mass_kg,
            material)) {
        return false;
    }

    *out_state = (BallRigid3DBoundedBoxRuntimeState){
        .profile_name = resolved_profile,
        .coordinate_system = z_up?"right_handed_z_up_meters":"right_handed_y_up_meters",
        .dt_s = dt_s,
        .room_size_m = room_size,
        .bounds_min_m = bounds_min,
        .bounds_max_m = bounds_max,
        .sphere_radius_m = radius_m,
        .restitution = restitution,
        .body_initial = body,
        .body = body,
    };
    return true;
}

bool ball_rigid3d_bounded_box_runtime_state_step(BallRigid3DBoundedBoxRuntimeState* state) {
    if (state == NULL || !ball_rigid_body_validate_3d(&state->body)) {
        return false;
    }

    state->body.position_m = ball_collision_geometry_vec3_add(
        state->body.position_m,
        ball_collision_geometry_vec3_scale(state->body.velocity_mps, state->dt_s));
    state->frame += 1;

    int frame_had_contact = 0;
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = runtime3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double limit = is_max_face ? bound - state->sphere_radius_m : bound + state->sphere_radius_m;
        const double position_component = runtime3d_component(state->body.position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (penetration > 0.0) {
            const double velocity_before = runtime3d_component(state->body.velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            const BallCollisionVec3 normal = runtime3d_box_face_normal(face);
            double normal_impulse = 0.0;

            state->body.position_m = runtime3d_set_component(state->body.position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * state->body.mass_kg;
                state->body.velocity_mps = runtime3d_set_component(state->body.velocity_mps, axis, velocity_after);
                state->velocity_reflection_frames += 1;
            }

            state->contacts += 1;
            state->face_contacts[face] += 1;
            state->position_corrections += 1;
            state->total_normal_impulse_kg_mps += normal_impulse;
            if (penetration > state->max_penetration_m) {
                state->max_penetration_m = penetration;
            }
            const BallRigid3DBoundedBoxContactSummary contact = {
                .frame = state->frame,
                .face_name = runtime3d_box_face_name(face),
                .normal = normal,
                .position_m = state->body.position_m,
                .velocity_after_mps = state->body.velocity_mps,
                .penetration_m = penetration,
                .normal_impulse_kg_mps = normal_impulse,
            };
            if (state->contacts == 1) {
                state->first_contact = contact;
            }
            state->last_contact = contact;
            frame_had_contact = 1;
        }
    }

    if (frame_had_contact) {
        state->contact_frames += 1;
    }
    if (!runtime3d_position_inside_bounds(
            state->body.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            state->sphere_radius_m)) {
        state->containment_violations += 1;
    }
    return ball_rigid_body_validate_3d(&state->body);
}

bool ball_rigid3d_bounded_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DBoundedBoxRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DBoundedBoxRuntimeState state;
    if (!ball_rigid3d_bounded_box_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 180;
    BallRigid3DBoundedBoxRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = strcmp(state.coordinate_system,"right_handed_z_up_meters")==0?"rigid3d_runtime_bounded_box_z_up_v2":"rigid3d_runtime_bounded_box_v1",
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_plane_contacts = 1,
        .phase_velocity_reflection = 1,
        .phase_position_correction = 1,
        .phase_bounds_readback = 1,
        .frames = frames,
        .dt_s = state.dt_s,
        .body_count = 7,
        .dynamic_bodies = 1,
        .static_faces = 6,
        .room_size_m = state.room_size_m,
        .bounds_min_m = state.bounds_min_m,
        .bounds_max_m = state.bounds_max_m,
        .sphere_radius_m = state.sphere_radius_m,
        .restitution = state.restitution,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .artifact_deferred = 1,
        .two_sphere_deferred = 1,
        .generalized_shapes_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .body_initial = state.body_initial,
    };

    for (int frame = 1; frame <= frames; ++frame) {
        (void)frame;
        if (!ball_rigid3d_bounded_box_runtime_state_step(&state)) {
            return false;
        }
    }

    summary.contacts = state.contacts;
    summary.contact_frames = state.contact_frames;
    summary.velocity_reflection_frames = state.velocity_reflection_frames;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    for (int face = 0; face < 6; ++face) {
        summary.face_contacts[face] = state.face_contacts[face];
    }
    summary.max_penetration_m = state.max_penetration_m;
    summary.total_normal_impulse_kg_mps = state.total_normal_impulse_kg_mps;
    summary.body_final = state.body;
    summary.first_contact = state.first_contact;
    summary.last_contact = state.last_contact;
    summary.final_min_clearance_m = runtime3d_min_clearance(
        state.body.position_m,
        state.bounds_min_m,
        state.bounds_max_m,
        state.sphere_radius_m);
    summary.final_inside_bounds = summary.final_min_clearance_m >= -0.0000001 ? 1 : 0;

    if (!runtime3d_finite(summary.max_penetration_m) ||
        !runtime3d_finite(summary.total_normal_impulse_kg_mps) ||
        !runtime3d_finite(summary.final_min_clearance_m) ||
        summary.contacts <= 0 ||
        summary.containment_violations != 0) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_bounded_box_runtime_summary_write(
    const BallRigid3DBoundedBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d sphere_radius=%.3fm room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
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
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(line,sizeof(line),"rigid3d_runtime_box_coordinate_system=%s\n",
        summary->coordinate_system != NULL ? summary->coordinate_system : "unspecified");
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) return false;

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_phases runtime_loop=%d sphere_plane_contacts=%d velocity_reflection=%d position_correction=%d bounds_readback=%d\n",
        summary->phase_runtime_loop,
        summary->phase_sphere_plane_contacts,
        summary->phase_velocity_reflection,
        summary->phase_position_correction,
        summary->phase_bounds_readback);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_bounds min=(%.3f,%.3f,%.3f)m max=(%.3f,%.3f,%.3f)m face_count=%d\n",
        summary->bounds_min_m.x,
        summary->bounds_min_m.y,
        summary->bounds_min_m.z,
        summary->bounds_max_m.x,
        summary->bounds_max_m.y,
        summary->bounds_max_m.z,
        summary->static_faces);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_initial body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps\n",
        summary->body_initial.id,
        summary->body_initial.position_m.x,
        summary->body_initial.position_m.y,
        summary->body_initial.position_m.z,
        summary->body_initial.velocity_mps.x,
        summary->body_initial.velocity_mps.y,
        summary->body_initial.velocity_mps.z);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_contacts contact_frames=%d contacts=%d reflections=%d position_corrections=%d max_penetration=%.6fm total_normal_impulse=%.3fkg_mps containment_violations=%d\n",
        summary->contact_frames,
        summary->contacts,
        summary->velocity_reflection_frames,
        summary->position_corrections,
        summary->max_penetration_m,
        summary->total_normal_impulse_kg_mps,
        summary->containment_violations);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_face_counts x_min=%d x_max=%d y_min=%d y_max=%d z_min=%d z_max=%d\n",
        summary->face_contacts[0],
        summary->face_contacts[1],
        summary->face_contacts[2],
        summary->face_contacts[3],
        summary->face_contacts[4],
        summary->face_contacts[5]);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DBoundedBoxContactSummary first = summary->first_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_first_contact frame=%d face=%s normal=(%.3f,%.3f,%.3f) penetration=%.6fm pos=(%.3f,%.3f,%.3f)m vel_after=(%.3f,%.3f,%.3f)mps impulse=%.3fkg_mps\n",
        first.frame,
        first.face_name != NULL ? first.face_name : "(null)",
        first.normal.x,
        first.normal.y,
        first.normal.z,
        first.penetration_m,
        first.position_m.x,
        first.position_m.y,
        first.position_m.z,
        first.velocity_after_mps.x,
        first.velocity_after_mps.y,
        first.velocity_after_mps.z,
        first.normal_impulse_kg_mps);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DBoundedBoxContactSummary last = summary->last_contact;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_last_contact frame=%d face=%s normal=(%.3f,%.3f,%.3f) penetration=%.6fm pos=(%.3f,%.3f,%.3f)m vel_after=(%.3f,%.3f,%.3f)mps impulse=%.3fkg_mps\n",
        last.frame,
        last.face_name != NULL ? last.face_name : "(null)",
        last.normal.x,
        last.normal.y,
        last.normal.z,
        last.penetration_m,
        last.position_m.x,
        last.position_m.y,
        last.position_m.z,
        last.velocity_after_mps.x,
        last.velocity_after_mps.y,
        last.velocity_after_mps.z,
        last.normal_impulse_kg_mps);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_final body=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps inside=%d min_clearance=%.6fm\n",
        summary->body_final.id,
        summary->body_final.position_m.x,
        summary->body_final.position_m.y,
        summary->body_final.position_m.z,
        summary->body_final.velocity_mps.x,
        summary->body_final.velocity_mps.y,
        summary->body_final.velocity_mps.z,
        summary->final_inside_bounds,
        runtime3d_abs(summary->final_min_clearance_m) < 0.0000005 ? 0.0 : summary->final_min_clearance_m);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_box_scope random_scene=deferred sdl=deferred artifact=deferred two_sphere=deferred generalized_shapes=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d/%d/%d\n",
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->artifact_deferred,
        summary->two_sphere_deferred,
        summary->generalized_shapes_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return runtime3d_append(buffer, buffer_size, &offset, line);
}

static bool runtime3d_resolve_two_sphere_contact(
    BallRigid3DTwoSphereRuntimeState* state,
    int* out_frame_had_contact) {
    BallContactManifold3D manifold;
    if (!ball_contact_sphere_sphere_3d(
            state->body_a.id,
            &state->body_a.shape,
            state->body_a.position_m,
            state->body_b.id,
            &state->body_b.shape,
            state->body_b.position_m,
            &manifold)) {
        return true;
    }

    const BallCollisionVec3 normal = manifold.normal_from_a_to_b;
    const double normal_speed_before = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(state->body_a.velocity_mps, state->body_b.velocity_mps),
        normal);
    const double inverse_mass_sum = state->body_a.inverse_mass + state->body_b.inverse_mass;
    if (!(inverse_mass_sum > 0.0) || !runtime3d_finite(inverse_mass_sum)) {
        return false;
    }

    double normal_impulse = 0.0;
    if (normal_speed_before < 0.0) {
        normal_impulse = -(1.0 + state->restitution) * normal_speed_before / inverse_mass_sum;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, normal_impulse);
        state->body_a.velocity_mps = ball_collision_geometry_vec3_add(
            state->body_a.velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, state->body_a.inverse_mass));
        state->body_b.velocity_mps = ball_collision_geometry_vec3_sub(
            state->body_b.velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, state->body_b.inverse_mass));
        state->sphere_response_frames += 1;
        state->total_sphere_normal_impulse_kg_mps += normal_impulse;
    }

    const double correction = manifold.penetration_depth_m * 0.5;
    state->body_a.position_m = ball_collision_geometry_vec3_add(
        state->body_a.position_m,
        ball_collision_geometry_vec3_scale(normal, correction));
    state->body_b.position_m = ball_collision_geometry_vec3_sub(
        state->body_b.position_m,
        ball_collision_geometry_vec3_scale(normal, correction));

    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(state->body_a.velocity_mps, state->body_b.velocity_mps),
        normal);
    const BallRigid3DTwoSphereRuntimeContactSummary contact = {
        .frame = state->frame,
        .body_a_id = state->body_a.id,
        .body_b_id = state->body_b.id,
        .contact_point_m = manifold.contact_points_m[0],
        .normal = normal,
        .penetration_m = manifold.penetration_depth_m,
        .normal_speed_before_mps = normal_speed_before,
        .normal_speed_after_mps = normal_speed_after,
        .normal_impulse_kg_mps = normal_impulse,
        .body_a_velocity_after_mps = state->body_a.velocity_mps,
        .body_b_velocity_after_mps = state->body_b.velocity_mps,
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
    return ball_rigid_body_validate_3d(&state->body_a) && ball_rigid_body_validate_3d(&state->body_b);
}

static bool runtime3d_resolve_body_wall_contacts(
    BallRigid3DTwoSphereRuntimeState* state,
    BallRigidBody3D* body,
    int* out_frame_had_wall_contact) {
    for (int face = 0; face < 6; ++face) {
        const int axis = face / 2;
        const int is_max_face = (face % 2) != 0;
        const double bound = runtime3d_component(is_max_face ? state->bounds_max_m : state->bounds_min_m, axis);
        const double limit = is_max_face ? bound - state->sphere_radius_m : bound + state->sphere_radius_m;
        const double position_component = runtime3d_component(body->position_m, axis);
        const double penetration = is_max_face ? position_component - limit : limit - position_component;
        if (penetration > 0.0) {
            const double velocity_before = runtime3d_component(body->velocity_mps, axis);
            const double normal_speed_before = is_max_face ? -velocity_before : velocity_before;
            double normal_impulse = 0.0;

            body->position_m = runtime3d_set_component(body->position_m, axis, limit);
            if (normal_speed_before < 0.0) {
                const double velocity_after = -velocity_before * state->restitution;
                normal_impulse = -(1.0 + state->restitution) * normal_speed_before * body->mass_kg;
                body->velocity_mps = runtime3d_set_component(body->velocity_mps, axis, velocity_after);
                state->wall_response_frames += 1;
            }
            state->wall_contacts += 1;
            state->position_corrections += 1;
            state->total_wall_normal_impulse_kg_mps += normal_impulse;
            *out_frame_had_wall_contact = 1;
        }
    }
    return ball_rigid_body_validate_3d(body);
}

static double runtime3d_two_sphere_center_distance(const BallRigidBody3D* body_a, const BallRigidBody3D* body_b) {
    return ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(body_a->position_m, body_b->position_m));
}

static bool runtime3d_two_sphere_profile_is_axis(const char* profile_name) {
    return strcmp(profile_name, "two_sphere_box_v1") == 0;
}

static bool runtime3d_two_sphere_profile_is_glance(const char* profile_name) {
    return strcmp(profile_name, "two_sphere_glance_box_v1") == 0;
}

static bool runtime3d_two_sphere_profile_is_gravity(const char* profile_name) {
    return strcmp(profile_name, "two_sphere_gravity_box_v1") == 0 ||
        strcmp(profile_name, "two_sphere_gravity_box_z_up_v2") == 0;
}

static bool runtime3d_two_sphere_profile_is_z_up(const char* profile_name) {
    return strcmp(profile_name, "two_sphere_gravity_box_z_up_v2") == 0;
}

static BallCollisionVec3 runtime3d_y_up_to_z_up(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

bool ball_rigid3d_two_sphere_runtime_state_init(
    const char* profile_name,
    BallRigid3DTwoSphereRuntimeState* out_state) {
    if (out_state == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "two_sphere_gravity_box_z_up_v2";
    const bool is_axis_profile = runtime3d_two_sphere_profile_is_axis(resolved_profile);
    const bool is_glance_profile = runtime3d_two_sphere_profile_is_glance(resolved_profile);
    const bool is_gravity_profile = runtime3d_two_sphere_profile_is_gravity(resolved_profile);
    const bool is_z_up_profile = runtime3d_two_sphere_profile_is_z_up(resolved_profile);
    if (!is_axis_profile && !is_glance_profile && !is_gravity_profile) {
        return false;
    }

    const double dt_s = 1.0 / 60.0;
    const double radius_m = 0.350;
    const double restitution = 1.0;
    const double mass_kg = 1.0;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(restitution, 0.0);
    const BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(radius_m);
    BallRigidBody3D body_a;
    BallRigidBody3D body_b;
    const int body_a_id = is_gravity_profile ? 8721 : (is_glance_profile ? 8711 : 8701);
    const int body_b_id = is_gravity_profile ? 8722 : (is_glance_profile ? 8712 : 8702);
    BallCollisionVec3 body_a_position =
        is_gravity_profile ? ball_collision_vec3(-1.200, 1.200, -0.450) :
        (is_glance_profile ? ball_collision_vec3(-1.200, 1.100, -0.450) : ball_collision_vec3(-1.000, 1.300, 0.000));
    BallCollisionVec3 body_b_position =
        is_gravity_profile ? ball_collision_vec3(1.150, 1.850, 0.350) :
        (is_glance_profile ? ball_collision_vec3(1.150, 1.700, 0.350) : ball_collision_vec3(1.000, 1.300, 0.000));
    BallCollisionVec3 body_a_velocity =
        is_gravity_profile ? ball_collision_vec3(1.150, 0.700, 0.450) :
        (is_glance_profile ? ball_collision_vec3(1.150, 0.350, 0.450) : ball_collision_vec3(1.000, 0.000, 0.000));
    BallCollisionVec3 body_b_velocity =
        is_gravity_profile ? ball_collision_vec3(-1.050, 0.100, -0.350) :
        (is_glance_profile ? ball_collision_vec3(-1.050, -0.250, -0.350) : ball_collision_vec3(-1.000, 0.000, 0.000));
    BallCollisionVec3 room_size = ball_collision_vec3(4.0, 3.0, 4.0);
    BallCollisionVec3 bounds_min = ball_collision_vec3(-2.0, 0.0, -2.0);
    BallCollisionVec3 bounds_max = ball_collision_vec3(2.0, 3.0, 2.0);
    BallCollisionVec3 gravity = is_gravity_profile
        ? ball_collision_vec3(0.0, -3.500, 0.0)
        : ball_collision_vec3(0.0, 0.0, 0.0);
    if (is_z_up_profile) {
        body_a_position = runtime3d_y_up_to_z_up(body_a_position);
        body_b_position = runtime3d_y_up_to_z_up(body_b_position);
        body_a_velocity = runtime3d_y_up_to_z_up(body_a_velocity);
        body_b_velocity = runtime3d_y_up_to_z_up(body_b_velocity);
        gravity = runtime3d_y_up_to_z_up(gravity);
        room_size = ball_collision_vec3(4.0, 4.0, 3.0);
        bounds_min = ball_collision_vec3(-2.0, -2.0, 0.0);
        bounds_max = ball_collision_vec3(2.0, 2.0, 3.0);
    }

    if (!ball_rigid_body_init_dynamic_3d(
            &body_a,
            body_a_id,
            sphere,
            body_a_position,
            body_a_velocity,
            mass_kg,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &body_b,
            body_b_id,
            sphere,
            body_b_position,
            body_b_velocity,
            mass_kg,
            material)) {
        return false;
    }

    *out_state = (BallRigid3DTwoSphereRuntimeState){
        .profile_name = resolved_profile,
        .coordinate_system = is_z_up_profile
            ? "right_handed_z_up_meters"
            : "right_handed_y_up_meters_legacy_v1",
        .dt_s = dt_s,
        .room_size_m = room_size,
        .bounds_min_m = bounds_min,
        .bounds_max_m = bounds_max,
        .sphere_radius_m = radius_m,
        .restitution = restitution,
        .gravity_enabled = is_gravity_profile ? 1 : 0,
        .gravity_mps2 = gravity,
        .body_a_initial = body_a,
        .body_b_initial = body_b,
        .body_a = body_a,
        .body_b = body_b,
    };
    return true;
}

bool ball_rigid3d_two_sphere_runtime_state_step(BallRigid3DTwoSphereRuntimeState* state) {
    if (state == NULL ||
        !ball_rigid_body_validate_3d(&state->body_a) ||
        !ball_rigid_body_validate_3d(&state->body_b)) {
        return false;
    }

    if (state->gravity_enabled) {
        const BallCollisionVec3 delta_v =
            ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s);
        state->body_a.velocity_mps = ball_collision_geometry_vec3_add(state->body_a.velocity_mps, delta_v);
        state->body_b.velocity_mps = ball_collision_geometry_vec3_add(state->body_b.velocity_mps, delta_v);
        state->gravity_integration_frames += 1;
    }

    state->body_a.position_m = ball_collision_geometry_vec3_add(
        state->body_a.position_m,
        ball_collision_geometry_vec3_scale(state->body_a.velocity_mps, state->dt_s));
    state->body_b.position_m = ball_collision_geometry_vec3_add(
        state->body_b.position_m,
        ball_collision_geometry_vec3_scale(state->body_b.velocity_mps, state->dt_s));
    state->frame += 1;

    int frame_had_sphere_contact = 0;
    int frame_had_wall_contact = 0;
    if (!runtime3d_resolve_two_sphere_contact(state, &frame_had_sphere_contact) ||
        !runtime3d_resolve_body_wall_contacts(state, &state->body_a, &frame_had_wall_contact) ||
        !runtime3d_resolve_body_wall_contacts(state, &state->body_b, &frame_had_wall_contact)) {
        return false;
    }
    if (frame_had_sphere_contact) {
        state->sphere_contact_frames += 1;
    }
    if (frame_had_wall_contact) {
        state->wall_contact_frames += 1;
    }
    if (!runtime3d_position_inside_bounds(
            state->body_a.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            state->sphere_radius_m) ||
        !runtime3d_position_inside_bounds(
            state->body_b.position_m,
            state->bounds_min_m,
            state->bounds_max_m,
            state->sphere_radius_m)) {
        state->containment_violations += 1;
    }
    return true;
}

bool ball_rigid3d_two_sphere_runtime_summary_init(
    const char* profile_name,
    BallRigid3DTwoSphereRuntimeSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigid3DTwoSphereRuntimeState state;
    if (!ball_rigid3d_two_sphere_runtime_state_init(profile_name, &state)) {
        return false;
    }

    const int frames = 180;
    static const int sample_frames[5] = {0, 40, 80, 120, 180};
    BallRigid3DTwoSphereRuntimeSummary summary = {
        .profile_name = state.profile_name,
        .mode_name = runtime3d_two_sphere_profile_is_z_up(state.profile_name) ?
            "rigid3d_runtime_two_sphere_gravity_box_z_up_v2" :
            (runtime3d_two_sphere_profile_is_glance(state.profile_name) ?
            "rigid3d_runtime_two_sphere_glance_box_v1" :
            (runtime3d_two_sphere_profile_is_gravity(state.profile_name) ?
                "rigid3d_runtime_two_sphere_gravity_box_v1" :
                "rigid3d_runtime_two_sphere_box_v1")),
        .coordinate_system = state.coordinate_system,
        .phase_runtime_loop = 1,
        .phase_sphere_sphere_contact = 1,
        .phase_sphere_sphere_response = 1,
        .phase_wall_contacts = 1,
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
        .restitution = state.restitution,
        .gravity_enabled = state.gravity_enabled,
        .gravity_mps2 = state.gravity_mps2,
        .sample_count = 5,
        .desktop_view_ready = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .stack_classifiers_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .body_a_initial = state.body_a_initial,
        .body_b_initial = state.body_b_initial,
    };

    int next_sample = 0;
    while (next_sample < 5) {
        if (state.frame == sample_frames[next_sample]) {
            summary.samples[next_sample] = (BallRigid3DTwoSphereRuntimeSample){
                .frame = state.frame,
                .body_a_position_m = state.body_a.position_m,
                .body_b_position_m = state.body_b.position_m,
                .body_a_velocity_mps = state.body_a.velocity_mps,
                .body_b_velocity_mps = state.body_b.velocity_mps,
                .center_distance_m = runtime3d_two_sphere_center_distance(&state.body_a, &state.body_b),
            };
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_two_sphere_runtime_state_step(&state) || state.frame > frames) {
            return false;
        }
    }

    summary.sphere_contacts = state.sphere_contacts;
    summary.sphere_contact_frames = state.sphere_contact_frames;
    summary.sphere_response_frames = state.sphere_response_frames;
    summary.wall_contacts = state.wall_contacts;
    summary.wall_contact_frames = state.wall_contact_frames;
    summary.wall_response_frames = state.wall_response_frames;
    summary.position_corrections = state.position_corrections;
    summary.containment_violations = state.containment_violations;
    summary.max_sphere_penetration_m = state.max_sphere_penetration_m;
    summary.total_sphere_normal_impulse_kg_mps = state.total_sphere_normal_impulse_kg_mps;
    summary.total_wall_normal_impulse_kg_mps = state.total_wall_normal_impulse_kg_mps;
    summary.gravity_integration_frames = state.gravity_integration_frames;
    summary.final_center_distance_m = runtime3d_two_sphere_center_distance(&state.body_a, &state.body_b);
    summary.final_inside_bounds =
        runtime3d_position_inside_bounds(state.body_a.position_m, state.bounds_min_m, state.bounds_max_m, state.sphere_radius_m) &&
        runtime3d_position_inside_bounds(state.body_b.position_m, state.bounds_min_m, state.bounds_max_m, state.sphere_radius_m) ? 1 : 0;
    summary.body_a_final = state.body_a;
    summary.body_b_final = state.body_b;
    summary.first_sphere_contact = state.first_sphere_contact;
    summary.last_sphere_contact = state.last_sphere_contact;

    if (summary.sphere_contacts <= 0 ||
        summary.sphere_response_frames <= 0 ||
        summary.containment_violations != 0 ||
        summary.final_inside_bounds != 1 ||
        !runtime3d_finite(summary.final_center_distance_m)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid3d_two_sphere_runtime_summary_write(
    const BallRigid3DTwoSphereRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere profile=%s mode=%s frames=%d dt=%.6fs bodies=%d dynamic=%d static_faces=%d sphere_radius=%.3fm room=(%.3f,%.3f,%.3f)m restitution=%.3f\n",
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
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(line, sizeof(line),
        "rigid3d_runtime_two_sphere_coordinate_system=%s\n",
        summary->coordinate_system);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere_gravity enabled=%d acceleration=(%.3f,%.3f,%.3f)mps2 integration_frames=%d\n",
        summary->gravity_enabled,
        summary->gravity_mps2.x,
        summary->gravity_mps2.y,
        summary->gravity_mps2.z,
        summary->gravity_integration_frames);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere_contacts sphere_contact_frames=%d sphere_contacts=%d sphere_responses=%d wall_contact_frames=%d wall_contacts=%d wall_responses=%d position_corrections=%d max_sphere_penetration=%.6fm containment_violations=%d\n",
        summary->sphere_contact_frames,
        summary->sphere_contacts,
        summary->sphere_response_frames,
        summary->wall_contact_frames,
        summary->wall_contacts,
        summary->wall_response_frames,
        summary->position_corrections,
        summary->max_sphere_penetration_m,
        summary->containment_violations);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere_first_contact frame=%d bodies=%d/%d point=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) penetration=%.6fm normal_speed_before=%.3fmps normal_speed_after=%.3fmps impulse=%.3fkg_mps\n",
        summary->first_sphere_contact.frame,
        summary->first_sphere_contact.body_a_id,
        summary->first_sphere_contact.body_b_id,
        summary->first_sphere_contact.contact_point_m.x,
        summary->first_sphere_contact.contact_point_m.y,
        summary->first_sphere_contact.contact_point_m.z,
        summary->first_sphere_contact.normal.x,
        summary->first_sphere_contact.normal.y,
        summary->first_sphere_contact.normal.z,
        summary->first_sphere_contact.penetration_m,
        summary->first_sphere_contact.normal_speed_before_mps,
        summary->first_sphere_contact.normal_speed_after_mps,
        summary->first_sphere_contact.normal_impulse_kg_mps);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigid3DTwoSphereRuntimeSample sample = summary->samples[i];
        snprintf(
            line,
            sizeof(line),
            "rigid3d_runtime_two_sphere_sample[%d]=frame=%d a_pos=(%.3f,%.3f,%.3f)m b_pos=(%.3f,%.3f,%.3f)m a_vel=(%.3f,%.3f,%.3f)mps b_vel=(%.3f,%.3f,%.3f)mps center_distance=%.3fm\n",
            i,
            sample.frame,
            sample.body_a_position_m.x,
            sample.body_a_position_m.y,
            sample.body_a_position_m.z,
            sample.body_b_position_m.x,
            sample.body_b_position_m.y,
            sample.body_b_position_m.z,
            sample.body_a_velocity_mps.x,
            sample.body_a_velocity_mps.y,
            sample.body_a_velocity_mps.z,
            sample.body_b_velocity_mps.x,
            sample.body_b_velocity_mps.y,
            sample.body_b_velocity_mps.z,
            sample.center_distance_m);
        if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere_final a_body=%d a_pos=(%.3f,%.3f,%.3f)m a_vel=(%.3f,%.3f,%.3f)mps b_body=%d b_pos=(%.3f,%.3f,%.3f)m b_vel=(%.3f,%.3f,%.3f)mps center_distance=%.3fm inside=%d\n",
        summary->body_a_final.id,
        summary->body_a_final.position_m.x,
        summary->body_a_final.position_m.y,
        summary->body_a_final.position_m.z,
        summary->body_a_final.velocity_mps.x,
        summary->body_a_final.velocity_mps.y,
        summary->body_a_final.velocity_mps.z,
        summary->body_b_final.id,
        summary->body_b_final.position_m.x,
        summary->body_b_final.position_m.y,
        summary->body_b_final.position_m.z,
        summary->body_b_final.velocity_mps.x,
        summary->body_b_final.velocity_mps.y,
        summary->body_b_final.velocity_mps.z,
        summary->final_center_distance_m,
        summary->final_inside_bounds);
    if (!runtime3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_runtime_two_sphere_scope desktop_view=ready generalized_shapes=deferred random_scene=deferred stack_classifiers=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d\n",
        summary->desktop_view_ready,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->stack_classifiers_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return runtime3d_append(buffer, buffer_size, &offset, line);
}
