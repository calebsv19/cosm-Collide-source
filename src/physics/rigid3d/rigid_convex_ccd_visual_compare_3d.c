// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid3d/rigid_convex_ccd_visual_compare_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool supported_profile(const char* profile_name) {
    return profile_name != NULL &&
        strcmp(profile_name, "convex_ccd_visual_compare_v1") == 0;
}

static BallRigidBodyMaterial3D material(
    double restitution,
    double friction) {
    return ball_rigid_body_material_3d(restitution, friction);
}

static BallRigid3DConvexCcdRuntimeConfig compare_config(bool enable_ccd) {
    BallRigid3DConvexCcdRuntimeConfig config =
        ball_rigid3d_convex_ccd_runtime_default_config();
    config.enable_ccd = enable_ccd;
    config.enable_gravity = false;
    config.response.solver.restitution_velocity_threshold_mps = 0.0;
    config.maximum_collision_energy_growth_j = 1.0e-4;
    config.response.maximum_kinetic_energy_growth_j = 1.0e-4;
    return config;
}

static bool init_wall_lane(
    BallRigid3DCcdVisualCompareLane* lane,
    bool enable_ccd,
    int id_base) {
    memset(lane, 0, sizeof(*lane));
    lane->fixture = BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL;
    lane->ccd_enabled = enable_ccd;
    lane->dt_s = 0.1;
    lane->config = compare_config(enable_ccd);
    lane->start_position_m = ball_collision_vec3(-2.0, 0.0, 0.0);
    if (!ball_rigid_body_init_dynamic_3d(
            &lane->dynamic_body,
            id_base,
            ball_collision_shape_3d_sphere(0.20),
            lane->start_position_m,
            ball_collision_vec3(30.0, 0.0, 0.0),
            1.0,
            material(0.9, 0.25)) ||
        !ball_rigid_body_init_static_3d(
            &lane->static_body,
            id_base + 1,
            ball_collision_shape_3d_box(
                ball_collision_vec3(0.05, 1.4, 0.45)),
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(),
            material(0.9, 0.35))) return false;
    lane->endpoint_position_m = ball_collision_geometry_vec3_add(
        lane->start_position_m,
        ball_collision_geometry_vec3_scale(
            lane->dynamic_body.velocity_mps, lane->dt_s));
    ball_rigid3d_contact_cache_init(&lane->contact_cache);
    return true;
}

static bool init_wedge_lane(
    BallRigid3DCcdVisualCompareLane* lane,
    bool enable_ccd,
    int id_base) {
    memset(lane, 0, sizeof(*lane));
    lane->fixture = BALL_RIGID3D_CCD_VISUAL_COMPARE_WEDGE;
    lane->ccd_enabled = enable_ccd;
    lane->dt_s = 0.1;
    lane->config = compare_config(enable_ccd);
    lane->start_position_m = ball_collision_vec3(0.90, 2.20, 0.08);
    if (!ball_collision_convex_hull_3d_wedge_fixture(&lane->static_hull))
        return false;
    BallRigid3DConvexBody wedge;
    if (!ball_rigid3d_convex_body_init_static(
            &wedge,
            id_base + 1,
            &lane->static_hull,
            ball_collision_vec3(0.15, 0.72, 0.0),
            ball_collision_quat3d_identity(),
            material(0.15, 0.45)) ||
        !ball_rigid_body_init_dynamic_3d(
            &lane->dynamic_body,
            id_base,
            ball_collision_shape_3d_box(
                ball_collision_vec3(0.32, 0.22, 0.26)),
            lane->start_position_m,
            ball_collision_vec3(-15.0, -20.0, -0.30),
            1.8,
            material(0.20, 0.35))) return false;
    lane->static_body = wedge.body;
    lane->endpoint_position_m = ball_collision_geometry_vec3_add(
        lane->start_position_m,
        ball_collision_geometry_vec3_scale(
            lane->dynamic_body.velocity_mps, lane->dt_s));
    ball_rigid3d_contact_cache_init(&lane->contact_cache);
    return true;
}

static bool init_lanes(BallRigid3DCcdVisualCompareState* state) {
    return init_wall_lane(&state->lanes[0], true, 4100) &&
        init_wall_lane(&state->lanes[1], false, 4200) &&
        init_wedge_lane(&state->lanes[2], true, 4300) &&
        init_wedge_lane(&state->lanes[3], false, 4400);
}

static bool lane_validate(const BallRigid3DCcdVisualCompareLane* lane) {
    if (lane == NULL || !(lane->dt_s > 0.0) || !isfinite(lane->dt_s) ||
        !ball_rigid_body_validate_3d(&lane->dynamic_body) ||
        !ball_rigid_body_validate_3d(&lane->static_body) ||
        !ball_rigid3d_contact_cache_validate(&lane->contact_cache) ||
        !ball_rigid3d_convex_ccd_runtime_config_validate(&lane->config) ||
        lane->config.enable_ccd != lane->ccd_enabled) return false;
    if (lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL) return true;
    if (lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WEDGE)
        return ball_collision_convex_hull_3d_validate(&lane->static_hull);
    return false;
}

bool ball_rigid3d_ccd_visual_compare_state_validate(
    const BallRigid3DCcdVisualCompareState* state) {
    if (state == NULL || !supported_profile(state->profile_name) ||
        state->loop_frame < 0 ||
        state->loop_frame >= BALL_RIGID3D_CCD_VISUAL_COMPARE_LOOP_FRAMES ||
        state->completed_cycles < 0 || state->comparison_events < 0 ||
        state->ccd_caught_events < 0 || state->discrete_tunneling_events < 0 ||
        state->wedge_angular_events < 0 || state->failures < 0) return false;
    for (int i = 0; i < BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT; ++i)
        if (!lane_validate(&state->lanes[i])) return false;
    return true;
}

bool ball_rigid3d_ccd_visual_compare_state_init(
    const char* profile_name,
    BallRigid3DCcdVisualCompareState* out_state) {
    if (out_state == NULL || !supported_profile(profile_name)) return false;
    BallRigid3DCcdVisualCompareState state = {
        .profile_name = "convex_ccd_visual_compare_v1"};
    if (!init_lanes(&state) ||
        !ball_rigid3d_ccd_visual_compare_state_validate(&state)) return false;
    *out_state = state;
    return true;
}

static bool lane_step(BallRigid3DCcdVisualCompareLane* lane) {
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&lane->dynamic_body, NULL},
        {&lane->static_body,
            lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WEDGE
                ? &lane->static_hull : NULL}};
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &lane->contact_cache, 1, lane->dt_s,
            &lane->config, &lane->result)) return false;
    lane->event_executed = true;
    if (lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL) {
        lane->ccd_caught = lane->ccd_enabled &&
            lane->result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED &&
            lane->dynamic_body.position_m.x <= -0.25;
        lane->discrete_tunneled = !lane->ccd_enabled &&
            lane->result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED &&
            lane->dynamic_body.position_m.x >= 0.25;
    } else {
        const double angular_speed = ball_collision_geometry_vec3_length(
            lane->dynamic_body.angular_velocity_radps);
        lane->ccd_caught = lane->ccd_enabled &&
            lane->result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED;
        lane->angular_response = lane->ccd_enabled && angular_speed > 1.0e-5;
        lane->discrete_tunneled = !lane->ccd_enabled &&
            lane->result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED &&
            lane->dynamic_body.position_m.x < -0.25 &&
            lane->dynamic_body.position_m.y < 0.45;
    }
    return lane->ccd_enabled ? lane->ccd_caught : lane->discrete_tunneled;
}

static bool execute_comparison(BallRigid3DCcdVisualCompareState* state) {
    for (int i = 0; i < BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT; ++i) {
        if (!lane_step(&state->lanes[i])) {
            ++state->failures;
            return false;
        }
        ++state->comparison_events;
        if (state->lanes[i].ccd_caught) ++state->ccd_caught_events;
        if (state->lanes[i].discrete_tunneled)
            ++state->discrete_tunneling_events;
        if (state->lanes[i].angular_response) ++state->wedge_angular_events;
    }
    return true;
}

bool ball_rigid3d_ccd_visual_compare_state_step(
    BallRigid3DCcdVisualCompareState* state) {
    if (!ball_rigid3d_ccd_visual_compare_state_validate(state)) return false;
    ++state->display_frame;
    ++state->loop_frame;
    if (state->loop_frame == BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES &&
        !execute_comparison(state)) return false;
    if (state->loop_frame >= BALL_RIGID3D_CCD_VISUAL_COMPARE_LOOP_FRAMES) {
        const unsigned long display_frame = state->display_frame;
        const int completed_cycles = state->completed_cycles + 1;
        const int comparison_events = state->comparison_events;
        const int ccd_caught_events = state->ccd_caught_events;
        const int discrete_tunneling_events = state->discrete_tunneling_events;
        const int wedge_angular_events = state->wedge_angular_events;
        const int failures = state->failures;
        if (!init_lanes(state)) return false;
        state->profile_name = "convex_ccd_visual_compare_v1";
        state->display_frame = display_frame;
        state->loop_frame = 0;
        state->completed_cycles = completed_cycles;
        state->comparison_events = comparison_events;
        state->ccd_caught_events = ccd_caught_events;
        state->discrete_tunneling_events = discrete_tunneling_events;
        state->wedge_angular_events = wedge_angular_events;
        state->failures = failures;
    }
    return ball_rigid3d_ccd_visual_compare_state_validate(state);
}

double ball_rigid3d_ccd_visual_compare_preview_fraction(
    const BallRigid3DCcdVisualCompareState* state) {
    if (state == NULL || state->loop_frame >=
            BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES) return 1.0;
    return (double)state->loop_frame /
        (double)BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES;
}

BallCollisionVec3 ball_rigid3d_ccd_visual_compare_display_position(
    const BallRigid3DCcdVisualCompareState* state,
    int lane_index) {
    if (state == NULL || lane_index < 0 ||
        lane_index >= BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT)
        return ball_collision_vec3(0.0, 0.0, 0.0);
    const BallRigid3DCcdVisualCompareLane* lane = &state->lanes[lane_index];
    if (lane->event_executed) return lane->dynamic_body.position_m;
    const double fraction = ball_rigid3d_ccd_visual_compare_preview_fraction(state);
    return ball_collision_geometry_vec3_add(
        lane->start_position_m,
        ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_sub(
                lane->endpoint_position_m, lane->start_position_m),
            fraction));
}

bool ball_rigid3d_ccd_visual_compare_summary_write(
    const BallRigid3DCcdVisualCompareState* state,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid3d_ccd_visual_compare_state_validate(state) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_ccd_visual_compare profile=%s display_frame=%lu loop_frame=%d "
        "phase=%s cycles=%d events=%d ccd_caught=%d discrete_tunneled=%d "
        "wedge_angular=%d failures=%d normal_alias=unchanged",
        state->profile_name, state->display_frame, state->loop_frame,
        state->loop_frame < BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES
            ? "sweep_preview" : "result_hold",
        state->completed_cycles, state->comparison_events,
        state->ccd_caught_events, state->discrete_tunneling_events,
        state->wedge_angular_events, state->failures);
    return written >= 0 && (size_t)written < buffer_size;
}
