#include "physics/rigid3d/rigid_convex_world_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    CONVEX_WORLD_FLOOR_ID = 10401,
    CONVEX_WORLD_WEDGE_ID = 10402,
    CONVEX_WORLD_BEVELED_ID = 10403,
    CONVEX_WORLD_UPPER_ID = 10404,
    CONVEX_WORLD_RAMP_ID = 10405
};

static bool runtime_profile(const char* name) {
    return name != NULL && (strcmp(name, "convex_world_mixed_bounded_v1") == 0 ||
        strcmp(name, "convex_world_mixed_bounded_z_up_v2") == 0);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, -v.z, v.y);
}
static BallCollisionVec3 map_half(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, v.z, v.y);
}
static bool map_hull(BallCollisionConvexHull3D* hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    for(int i=0;i<hull->vertex_count;++i) vertices[i]=map_vec(hull->local_vertices[i]);
    for(int i=0;i<hull->face_count;++i){faces[i]=hull->faces[i];faces[i].outward_normal=map_vec(faces[i].outward_normal);}
    BallCollisionConvexHull3D mapped;
    if(!ball_collision_convex_hull_3d_init(&mapped,hull->name,vertices,hull->vertex_count,faces,hull->face_count)) return false;
    *hull=mapped; return true;
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static bool integrate_dynamic_body(BallRigidBody3D* body, BallCollisionVec3 gravity_mps2, double dt_s) {
    if (body == NULL || body->is_static || !ball_rigid_body_validate_3d(body)) return false;
    body->velocity_mps = ball_collision_geometry_vec3_add(body->velocity_mps,
        ball_collision_geometry_vec3_scale(gravity_mps2, dt_s));
    body->position_m = ball_collision_geometry_vec3_add(
        body->position_m, ball_collision_geometry_vec3_scale(body->velocity_mps, dt_s));
    const double angular_speed =
        ball_collision_geometry_vec3_length(body->angular_velocity_radps);
    if (angular_speed > 0.0) {
        const double half_angle = 0.5 * angular_speed * dt_s;
        const double scale = sin(half_angle) / angular_speed;
        const BallCollisionQuat3D delta = {
            cos(half_angle),
            body->angular_velocity_radps.x * scale,
            body->angular_velocity_radps.y * scale,
            body->angular_velocity_radps.z * scale};
        const BallCollisionQuat3D q = quat_mul(delta, body->orientation);
        const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
        if (!(length > 0.0) || !isfinite(length)) return false;
        body->orientation = (BallCollisionQuat3D){
            q.w/length, q.x/length, q.y/length, q.z/length};
    }
    return ball_rigid_body_validate_3d(body);
}

static bool pair_has_id(
    const BallRigid3DConvexWorldRuntimeState* state,
    const BallRigid3DConvexWorldConstraint* constraint,
    int id) {
    return state->world.bodies[constraint->body_a_index].body->id == id ||
        state->world.bodies[constraint->body_b_index].body->id == id;
}

static bool constraint_is_dynamic_pair(
    const BallRigid3DConvexWorldRuntimeState* state,
    const BallRigid3DConvexWorldConstraint* constraint) {
    return !state->world.bodies[constraint->body_a_index].body->is_static &&
        !state->world.bodies[constraint->body_b_index].body->is_static;
}

static void record_speed(BallRigid3DConvexWorldRuntimeState* state, const BallRigidBody3D* body) {
    const double linear = ball_collision_geometry_vec3_length(body->velocity_mps);
    const double angular = ball_collision_geometry_vec3_length(body->angular_velocity_radps);
    if (linear > state->maximum_linear_speed_mps) state->maximum_linear_speed_mps = linear;
    if (angular > state->maximum_angular_speed_radps) state->maximum_angular_speed_radps = angular;
}

bool ball_rigid3d_convex_world_runtime_state_init(
    const char* profile_name, BallRigid3DConvexWorldRuntimeState* out_state) {
    if (out_state == NULL) return false;
    const char* profile = profile_name != NULL && profile_name[0] != '\0'
        ? profile_name : "convex_world_mixed_bounded_z_up_v2";
    if (!runtime_profile(profile)) return false;
    const bool z_up=strcmp(profile,"convex_world_mixed_bounded_z_up_v2")==0;
    memset(out_state, 0, sizeof(*out_state));
    out_state->profile_name = profile;
    out_state->coordinate_system = z_up ? "right_handed_z_up_meters" :
        "right_handed_y_up_meters";
    out_state->gravity_mps2 = z_up ? ball_collision_vec3(0.0,0.0,-9.81) :
        ball_collision_vec3(0.0,-9.81,0.0);
    out_state->dt_s = 1.0 / 120.0;
    if (!ball_collision_convex_hull_3d_wedge_fixture(&out_state->wedge_hull) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&out_state->beveled_hull))
        return false;
    if(z_up && (!map_hull(&out_state->wedge_hull) || !map_hull(&out_state->beveled_hull))) return false;
    const BallRigidBodyMaterial3D static_material = ball_rigid_body_material_3d(0.0, 0.78);
    const BallRigidBodyMaterial3D dynamic_material = ball_rigid_body_material_3d(0.04, 0.72);
    if (!ball_rigid_body_init_static_3d(&out_state->floor, CONVEX_WORLD_FLOOR_ID,
            ball_collision_shape_3d_box(z_up?map_half(ball_collision_vec3(3.0,0.15,1.8)):ball_collision_vec3(3.0,0.15,1.8)),
            z_up?map_vec(ball_collision_vec3(0.0,-0.15,0.0)):ball_collision_vec3(0.0,-0.15,0.0), ball_collision_quat3d_identity(),
            static_material) ||
        !ball_rigid3d_convex_body_init_static(&out_state->wedge, CONVEX_WORLD_WEDGE_ID,
            &out_state->wedge_hull, z_up?map_vec(ball_collision_vec3(-1.35,0.30,0.0)):ball_collision_vec3(-1.35,0.30,0.0),
            ball_collision_quat3d_identity(), static_material) ||
        !ball_rigid3d_convex_body_init_dynamic(&out_state->lower_beveled,
            CONVEX_WORLD_BEVELED_ID, &out_state->beveled_hull,
            z_up?map_vec(ball_collision_vec3(0.55,0.397,0.0)):ball_collision_vec3(0.55,0.397,0.0), ball_collision_vec3(0.0,0.0,0.0),
            1.9, dynamic_material) ||
        !ball_rigid_body_init_dynamic_3d(&out_state->upper_box, CONVEX_WORLD_UPPER_ID,
            ball_collision_shape_3d_box(z_up?map_half(ball_collision_vec3(0.34,0.34,0.32)):ball_collision_vec3(0.34,0.34,0.32)),
            z_up?map_vec(ball_collision_vec3(0.55,1.132,0.0)):ball_collision_vec3(0.55,1.132,0.0), ball_collision_vec3(0.0,0.0,0.0),
            1.2, dynamic_material) ||
        !ball_rigid_body_init_dynamic_3d(&out_state->ramp_box, CONVEX_WORLD_RAMP_ID,
            ball_collision_shape_3d_box(ball_collision_vec3(0.26,0.26,0.26)),
            z_up?map_vec(ball_collision_vec3(-1.55,1.45,0.04)):ball_collision_vec3(-1.55,1.45,0.04), z_up?map_vec(ball_collision_vec3(0.18,-0.10,0.0)):ball_collision_vec3(0.18,-0.10,0.0),
            0.9, dynamic_material)) return false;
    ball_rigid3d_convex_constraint_world_init(&out_state->world);
    out_state->world_config = ball_rigid3d_convex_constraint_world_default_config();
    if (!ball_rigid3d_convex_constraint_world_add_body(
            &out_state->world, &out_state->floor, NULL) ||
        !ball_rigid3d_convex_constraint_world_add_body(
            &out_state->world, &out_state->wedge.body, &out_state->wedge_hull) ||
        !ball_rigid3d_convex_constraint_world_add_body(
            &out_state->world, &out_state->lower_beveled.body, &out_state->beveled_hull) ||
        !ball_rigid3d_convex_constraint_world_add_body(
            &out_state->world, &out_state->upper_box, NULL) ||
        !ball_rigid3d_convex_constraint_world_add_body(
            &out_state->world, &out_state->ramp_box, NULL)) return false;
    return ball_rigid3d_convex_constraint_world_validate(&out_state->world);
}

bool ball_rigid3d_convex_world_runtime_state_step(
    BallRigid3DConvexWorldRuntimeState* state) {
    if (state == NULL) return false;
    state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_NONE;
    if (!runtime_profile(state->profile_name) ||
        !ball_rigid3d_convex_constraint_world_validate(&state->world)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INVALID_STATE;
        return false;
    }
    if (!integrate_dynamic_body(&state->lower_beveled.body, state->gravity_mps2, state->dt_s)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_LOWER;
        return false;
    }
    if (!integrate_dynamic_body(&state->upper_box, state->gravity_mps2, state->dt_s)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_UPPER;
        return false;
    }
    if (!integrate_dynamic_body(&state->ramp_box, state->gravity_mps2, state->dt_s)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_RAMP;
        return false;
    }
    if (!ball_rigid3d_convex_constraint_world_prepare(&state->world,
            (unsigned long)state->frame, &state->world_config)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_PREPARE;
        state->latest_result = state->world.last_result;
        return false;
    }
    bool static_hull_contact = false;
    bool dynamic_hull_contact = false;
    bool dynamic_pair_contact = false;
    state->visual_manifold_count = state->world.constraint_count;
    for (int i = 0; i < state->world.constraint_count; ++i) {
        const BallRigid3DConvexWorldConstraint* constraint = &state->world.constraints[i];
        state->visual_manifolds[i] = constraint->manifold;
        if (pair_has_id(state, constraint, CONVEX_WORLD_WEDGE_ID)) static_hull_contact = true;
        if (pair_has_id(state, constraint, CONVEX_WORLD_BEVELED_ID)) dynamic_hull_contact = true;
        if (constraint_is_dynamic_pair(state, constraint)) dynamic_pair_contact = true;
    }
    if (!ball_rigid3d_convex_constraint_world_solve_prepared(
            &state->world, &state->latest_result)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_SOLVE;
        state->latest_result = state->world.last_result;
        return false;
    }
    if (state->latest_result.constraints_solved > 0) ++state->contact_frames;
    if (state->latest_result.constraints_solved > 1) ++state->simultaneous_contact_frames;
    if (state->latest_result.anchored_constraint_islands > 0) ++state->anchored_contact_frames;
    if (state->latest_result.warm_started_points > 0) ++state->warm_started_frames;
    state->broadphase_possible_pairs += state->latest_result.candidate_pairs;
    state->broadphase_aabb_tests += state->latest_result.broadphase_aabb_tests;
    state->broadphase_candidate_pairs += state->latest_result.broadphase_candidates;
    state->broadphase_rejected_pairs += state->latest_result.broadphase_rejected_pairs;
    if (state->latest_result.broadphase_high_water_mark >
        state->broadphase_high_water_mark)
        state->broadphase_high_water_mark =
            state->latest_result.broadphase_high_water_mark;
    if (state->latest_result.constraints_solved > state->maximum_constraints)
        state->maximum_constraints = state->latest_result.constraints_solved;
    if (state->latest_result.max_penetration_depth_m > state->maximum_penetration_depth_m)
        state->maximum_penetration_depth_m = state->latest_result.max_penetration_depth_m;
    if (static_hull_contact) ++state->static_hull_contact_frames;
    if (dynamic_hull_contact) ++state->dynamic_hull_contact_frames;
    if (dynamic_pair_contact) ++state->dynamic_pair_contact_frames;
    record_speed(state, &state->lower_beveled.body);
    record_speed(state, &state->upper_box);
    record_speed(state, &state->ramp_box);
    ++state->frame;
    if (!ball_rigid3d_convex_constraint_world_validate(&state->world)) {
        state->last_failure_stage = BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_POST_VALIDATE;
        return false;
    }
    return true;
}

const char* ball_rigid3d_convex_world_runtime_failure_stage_name(
    BallRigid3DConvexWorldRuntimeFailureStage failure_stage) {
    switch (failure_stage) {
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INVALID_STATE: return "invalid_state";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_LOWER: return "integrate_lower";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_UPPER: return "integrate_upper";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_RAMP: return "integrate_ramp";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_PREPARE: return "world_prepare";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_SOLVE: return "world_solve";
        case BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_POST_VALIDATE: return "post_validate";
    }
    return "unknown";
}

bool ball_rigid3d_convex_world_runtime_failure_write(
    const BallRigid3DConvexWorldRuntimeState* state,
    char* buffer,
    size_t buffer_size) {
    if (state == NULL || buffer == NULL || buffer_size == 0 ||
        !runtime_profile(state->profile_name) ||
        state->last_failure_stage == BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_NONE)
        return false;
    const BallRigid3DConvexWorldResult* result = &state->world.last_result;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_world_runtime_failure profile=%s frame=%d stage=%s world_failure=%s solver_prepare_detail=%s solver_body_detail=%s failure_pair=%d:%d possible=%d broadphase_tests=%d broadphase_candidates=%d broadphase_rejected=%d broadphase_high_water=%d broadphase_capacity=%d overlaps=%d prepared=%d capacity_exceeded=%d",
        state->profile_name, state->frame,
        ball_rigid3d_convex_world_runtime_failure_stage_name(state->last_failure_stage),
        ball_rigid3d_convex_constraint_world_failure_name(result->failure_kind),
        ball_rigid3d_convex_solver_prepare_failure_name(result->solver_prepare_failure),
        ball_rigid_body_validation_failure_name_3d(
            result->solver_body_validation_failure),
        result->failure_body_a_id, result->failure_body_b_id,
        result->candidate_pairs, result->broadphase_aabb_tests,
        result->broadphase_candidates, result->broadphase_rejected_pairs,
        result->broadphase_high_water_mark, result->broadphase_pair_capacity,
        result->overlap_pairs, result->constraints_prepared,
        result->capacity_exceeded ? 1 : 0);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid3d_convex_world_runtime_summary_init(
    const char* profile_name, BallRigid3DConvexWorldRuntimeSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DConvexWorldRuntimeState state;
    if (!ball_rigid3d_convex_world_runtime_state_init(profile_name, &state)) return false;
    for (int i = 0; i < 480; ++i)
        if (!ball_rigid3d_convex_world_runtime_state_step(&state)) return false;
    *out_summary = (BallRigid3DConvexWorldRuntimeSummary){
        .profile_name = state.profile_name,
        .coordinate_system = state.coordinate_system,
        .frames = state.frame,
        .body_count = state.world.body_count,
        .contact_frames = state.contact_frames,
        .simultaneous_contact_frames = state.simultaneous_contact_frames,
        .anchored_contact_frames = state.anchored_contact_frames,
        .static_hull_contact_frames = state.static_hull_contact_frames,
        .dynamic_hull_contact_frames = state.dynamic_hull_contact_frames,
        .dynamic_pair_contact_frames = state.dynamic_pair_contact_frames,
        .warm_started_frames = state.warm_started_frames,
        .broadphase_possible_pairs = state.broadphase_possible_pairs,
        .broadphase_aabb_tests = state.broadphase_aabb_tests,
        .broadphase_candidate_pairs = state.broadphase_candidate_pairs,
        .broadphase_rejected_pairs = state.broadphase_rejected_pairs,
        .broadphase_high_water_mark = state.broadphase_high_water_mark,
        .maximum_constraints = state.maximum_constraints,
        .maximum_penetration_depth_m = state.maximum_penetration_depth_m,
        .maximum_linear_speed_mps = state.maximum_linear_speed_mps,
        .maximum_angular_speed_radps = state.maximum_angular_speed_radps,
        .final_lower_position_m = state.lower_beveled.body.position_m,
        .final_upper_position_m = state.upper_box.position_m,
        .final_ramp_position_m = state.ramp_box.position_m};
    return true;
}

bool ball_rigid3d_convex_world_runtime_summary_write(
    const BallRigid3DConvexWorldRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0 ||
        !runtime_profile(summary->profile_name) || summary->frames <= 0 ||
        summary->body_count != 5) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_world_runtime profile=%s coordinate_system=%s frames=%d bodies=%d contacts=%d simultaneous=%d anchored=%d static_hull=%d dynamic_hull=%d dynamic_pairs=%d warm=%d broadphase_possible=%d broadphase_tests=%d broadphase_candidates=%d broadphase_rejected=%d broadphase_high_water=%d max_constraints=%d max_depth=%.9fm peak_linear=%.6fmps peak_angular=%.6fradps final_lower=(%.6f,%.6f,%.6f)m final_upper=(%.6f,%.6f,%.6f)m final_ramp=(%.6f,%.6f,%.6f)m\n",
        summary->profile_name, summary->coordinate_system, summary->frames, summary->body_count,
        summary->contact_frames, summary->simultaneous_contact_frames,
        summary->anchored_contact_frames, summary->static_hull_contact_frames,
        summary->dynamic_hull_contact_frames, summary->dynamic_pair_contact_frames,
        summary->warm_started_frames, summary->broadphase_possible_pairs,
        summary->broadphase_aabb_tests, summary->broadphase_candidate_pairs,
        summary->broadphase_rejected_pairs, summary->broadphase_high_water_mark,
        summary->maximum_constraints,
        summary->maximum_penetration_depth_m, summary->maximum_linear_speed_mps,
        summary->maximum_angular_speed_radps,
        summary->final_lower_position_m.x, summary->final_lower_position_m.y,
        summary->final_lower_position_m.z, summary->final_upper_position_m.x,
        summary->final_upper_position_m.y, summary->final_upper_position_m.z,
        summary->final_ramp_position_m.x, summary->final_ramp_position_m.y,
        summary->final_ramp_position_m.z);
    return written >= 0 && (size_t)written < buffer_size;
}
