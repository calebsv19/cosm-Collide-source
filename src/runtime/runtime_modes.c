// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "app/ball_bounce_sim_types.h"
#include "artifacts/rigid_multi_scene_artifacts.h"
#include "runtime/runtime_summary_output.h"
#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/collision2d/collision_mask_fixture_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "artifacts/headless_artifacts.h"
#include "physics/rigid2d/rigid_mask_runtime_2d.h"
#include "physics/rigid2d/rigid_generated_pair_response_2d.h"
#include "physics/rigid2d/rigid_generated_pair_visual_scene_2d.h"
#include "physics/rigid2d/rigid_multi_scene_2d.h"
#include "physics/rigid2d/rigid_runtime_2d.h"
#include "physics/rigid2d/rigid_runtime_world_response_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"
#include "physics/rigid2d/rigid_world_2d.h"
#include "scenario/scenario_catalog.h"
#include "sim/simulation_core.h"

#include <stdbool.h>
#include <errno.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

enum {
    BALL_CONTACT_DEBUG_WALL_BODY_ID_BASE = 1000,
    BALL_CONTACT_DEBUG_MAX_REPLAY_CONTACTS = MAX_BALLS * BALL_ROOM_WALL_COUNT + ((MAX_BALLS * (MAX_BALLS - 1)) / 2),
};

static BallRigidBody2D* ball_contact_debug_find_body(BallRigidWorld2D* world, int body_id) {
    if (world == NULL) {
        return NULL;
    }

    for (int i = 0; i < world->body_count; ++i) {
        if (world->bodies[i].id == body_id) {
            return &world->bodies[i];
        }
    }
    return NULL;
}

static bool ball_contact_debug_init_wall_body(
    BallRigidBody2D* out_body,
    int wall_body_id,
    int wall_index,
    double room_width_m,
    double room_height_m,
    BallRigidBodyMaterial2D material) {
    const double wall_half_thickness_m = 0.01;
    BallCollisionShape2D shape = {0};
    BallCollisionVec2 position = ball_collision_vec2(0.0, 0.0);

    switch (wall_index) {
        case BALL_ROOM_WALL_LEFT:
            shape = ball_collision_shape_box(wall_half_thickness_m, room_height_m * 0.5);
            position = ball_collision_vec2(0.0, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_RIGHT:
            shape = ball_collision_shape_box(wall_half_thickness_m, room_height_m * 0.5);
            position = ball_collision_vec2(room_width_m, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_FLOOR:
            shape = ball_collision_shape_box(room_width_m * 0.5, wall_half_thickness_m);
            position = ball_collision_vec2(room_width_m * 0.5, 0.0);
            break;
        case BALL_ROOM_WALL_CEILING:
            shape = ball_collision_shape_box(room_width_m * 0.5, wall_half_thickness_m);
            position = ball_collision_vec2(room_width_m * 0.5, room_height_m);
            break;
        default:
            return false;
    }

    return ball_rigid_body_init_static(out_body, wall_body_id, shape, position, 0.0, material);
}

static bool ball_contact_debug_store_solver_replay_summary(
    char summaries[BALL_CONTACT_DEBUG_MAX_REPLAY_CONTACTS][1024],
    int* replay_count,
    const char* source,
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D solver_config) {
    if (summaries == NULL ||
        replay_count == NULL ||
        *replay_count < 0 ||
        *replay_count >= BALL_CONTACT_DEBUG_MAX_REPLAY_CONTACTS ||
        source == NULL ||
        body_a == NULL ||
        body_b == NULL ||
        manifold == NULL) {
        return false;
    }

    BallRigidBody2D body_a_copy = *body_a;
    BallRigidBody2D body_b_copy = *body_b;
    BallRigidSolverResult2D result = {0};
    char result_summary[512];

    const BallCollisionVec2 pre_velocity_a = body_a_copy.velocity_mps;
    const BallCollisionVec2 pre_velocity_b = body_b_copy.velocity_mps;

    if (!ball_rigid_solver_apply_contact(
            &body_a_copy,
            &body_b_copy,
            manifold,
            solver_config,
            &result) ||
        !ball_rigid_solver_result_write_summary(
            &result,
            body_a_copy.id,
            body_b_copy.id,
            result_summary,
            sizeof(result_summary))) {
        return false;
    }

    const int written = snprintf(
        summaries[*replay_count],
        sizeof(summaries[*replay_count]),
        "source=%s pre_a_vel=(%.3f,%.3f)m/s pre_b_vel=(%.3f,%.3f)m/s post_a_vel=(%.3f,%.3f)m/s post_b_vel=(%.3f,%.3f)m/s %s",
        source,
        pre_velocity_a.x,
        pre_velocity_a.y,
        pre_velocity_b.x,
        pre_velocity_b.y,
        body_a_copy.velocity_mps.x,
        body_a_copy.velocity_mps.y,
        body_b_copy.velocity_mps.x,
        body_b_copy.velocity_mps.y,
        result_summary);
    if (written < 0 || (size_t)written >= sizeof(summaries[*replay_count])) {
        return false;
    }

    ++(*replay_count);
    return true;
}

int run_headless_summary_mode(FILE* stream, int scenario_index, int wall_solver_mode) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }

    world_reset(&world, scenario_index);
    world_set_wall_solver_mode(&world, wall_solver_mode);
    world_run_fixed_ticks(&world, HEADLESS_CONTRACT_TICKS);
    print_headless_summary(stream, &world, HEADLESS_CONTRACT_TICKS);
    return 0;
}

int run_rigid_state_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidWorld2D rigid_world;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid state summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_world_init(&rigid_world, BALL_RIGID_WORLD_MAX_BODIES)) {
        fprintf(stderr, "Rigid world initialization failed\n");
        return 1;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_world_load_from_world_state(&rigid_world, &world)) {
        fprintf(stderr, "Rigid world load failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_world_write_summary(&rigid_world, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid world summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_state\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_runtime_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid runtime summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_runtime_write_summary(&runtime, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid runtime summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_runtime\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=unchanged\n");
    return 0;
}

int run_rigid_polygon_runtime_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid polygon runtime summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_polygon_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid polygon runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_runtime_write_summary(&runtime, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid polygon runtime summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_polygon_runtime\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_compound_runtime_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid compound runtime summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_compound_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid compound runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_runtime_write_summary(&runtime, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid compound runtime summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_compound_runtime\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_compound_contact_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallCompoundRoomContactSummary2D contact_summary;
    char runtime_summary[4096];
    char compound_contact_summary[8192];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid compound contact summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_compound_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid compound runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(0.500, 0.280);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.450, -0.180);
    if (!ball_rigid_runtime_set_compound_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.0,
            0.120) ||
        !ball_rigid_runtime_write_summary(&runtime, runtime_summary, sizeof(runtime_summary)) ||
        !ball_rigid_runtime_generate_compound_contacts(&runtime, &contact_summary) ||
        !ball_compound_room_contact_summary_write(
            &contact_summary,
            runtime.compound_shape.part_count,
            compound_contact_summary,
            sizeof(compound_contact_summary))) {
        fprintf(stderr, "Rigid compound contact summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_compound_contact\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=compound_room_parts_v1\n");
    fprintf(stream, "fixture=compound_left_floor_penetration\n");
    fprintf(stream, "%s\n", runtime_summary);
    fprintf(stream, "%s\n", compound_contact_summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_rigid_compound_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallRigidRuntimeCompoundFrictionSolveSummary2D solve_summary;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid compound response summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_compound_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid compound runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(0.500, 0.280);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.750, -1.250);
    if (!ball_rigid_runtime_set_compound_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.0,
            0.120) ||
        !ball_rigid_runtime_apply_first_compound_contact_friction_response(
            &runtime,
            1.0 / (double)FIXED_TICK_HZ,
            &solve_summary) ||
        !ball_rigid_runtime_write_compound_friction_solve_summary(
            &solve_summary,
            summary,
            sizeof(summary))) {
        fprintf(stderr, "Rigid compound response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_compound_response\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=compound_response_v1\n");
    fprintf(stream, "fixture=compound_left_floor_sliding_contact\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_polygon_contact_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid polygon contact summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_polygon_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid polygon runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(0.55, 0.35);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.55, -0.20);
    if (!ball_rigid_runtime_set_polygon_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.0,
            0.150) ||
        !ball_rigid_runtime_write_summary(&runtime, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid polygon contact summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_polygon_contact\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=polygon_room_sat_v1\n");
    fprintf(stream, "fixture=polygon_left_floor_penetration\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_rigid_polygon_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallRigidRuntimeFrictionSolveSummary2D solve_summary;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid polygon response summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_polygon_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid polygon runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(
        runtime.room_width_m * 0.5,
        0.350);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.750, -1.250);
    if (!ball_rigid_runtime_set_polygon_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.350,
            0.0) ||
        !ball_rigid_runtime_apply_first_contact_friction_response(
            &runtime,
            1.0 / (double)FIXED_TICK_HZ,
            &solve_summary) ||
        !ball_rigid_runtime_write_friction_solve_summary(&solve_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid polygon response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_polygon_response\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=polygon_response_v1\n");
    fprintf(stream, "fixture=polygon_floor_sliding_contact\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_box_runtime_gate_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallRigidRuntimeSolveSummary2D solve_summary;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid box runtime gate summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(
        runtime.room_width_m * 0.5,
        BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M - 0.050);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.750, -1.250);
    if (!ball_rigid_runtime_set_box_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps) ||
        !ball_rigid_runtime_apply_first_contact_response(&runtime, &solve_summary) ||
        !ball_rigid_runtime_write_solve_summary(&solve_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid box runtime gate summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_box_runtime_gate\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=normal_response_v1\n");
    fprintf(stream, "fixture=box_floor_penetration\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_box_angular_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallRigidRuntimeAngularSolveSummary2D solve_summary;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid box angular summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(
        runtime.room_width_m * 0.5,
        BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M - 0.050);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.750, -1.250);
    if (!ball_rigid_runtime_set_box_angular_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.0,
            0.0) ||
        !ball_rigid_runtime_apply_first_contact_angular_response(
            &runtime,
            1.0 / (double)FIXED_TICK_HZ,
            &solve_summary) ||
        !ball_rigid_runtime_write_angular_solve_summary(&solve_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid box angular summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_box_angular\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=angular_response_v1\n");
    fprintf(stream, "fixture=box_floor_offcenter_contact\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_rigid_box_friction_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidRuntime2D runtime;
    BallRigidRuntimeFrictionSolveSummary2D solve_summary;
    char summary[4096];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "rigid box friction summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_runtime_init_from_world_state(&runtime, &world)) {
        fprintf(stderr, "Rigid runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }

    const BallCollisionVec2 fixture_position_m = ball_collision_vec2(
        runtime.room_width_m * 0.5,
        BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M - 0.050);
    const BallCollisionVec2 fixture_velocity_mps = ball_collision_vec2(0.750, -1.250);
    if (!ball_rigid_runtime_set_box_angular_kinematics(
            &runtime,
            fixture_position_m,
            fixture_velocity_mps,
            0.0,
            0.0) ||
        !ball_rigid_runtime_apply_first_contact_friction_response(
            &runtime,
            1.0 / (double)FIXED_TICK_HZ,
            &solve_summary) ||
        !ball_rigid_runtime_write_friction_solve_summary(&solve_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid box friction summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_box_friction\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=friction_response_v1\n");
    fprintf(stream, "fixture=box_floor_sliding_contact\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_contact_debug_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidWorld2D rigid_world;
    WorldState replay_world;
    BallRigidWorld2D replay_rigid_world;
    BallRigidSolverConfig2D solver_config = ball_rigid_solver_config_default();
    int wall_contact_count = 0;
    int pair_contact_count = 0;
    int solver_replay_count = 0;
    int solver_replay_sample_count = 0;
    int solver_replay_fixture_count = 0;
    int wall_counts[BALL_ROOM_WALL_COUNT] = {0};
    char wall_contact_summaries[MAX_BALLS * BALL_ROOM_WALL_COUNT][512];
    char pair_contact_summaries[(MAX_BALLS * (MAX_BALLS - 1)) / 2][512];
    char solver_replay_summaries[BALL_CONTACT_DEBUG_MAX_REPLAY_CONTACTS][1024];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!stream) {
        fprintf(stderr, "contact debug summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_world_init(&rigid_world, BALL_RIGID_WORLD_MAX_BODIES)) {
        fprintf(stderr, "Rigid world initialization failed\n");
        return 1;
    }
    if (!ball_rigid_world_init(&replay_rigid_world, BALL_RIGID_WORLD_MAX_BODIES)) {
        fprintf(stderr, "Replay rigid world initialization failed\n");
        return 1;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_world_load_from_world_state(&rigid_world, &world)) {
        fprintf(stderr, "Rigid world load failed for scenario %s\n", scenario->name);
        return 1;
    }

    for (int ball_index = 0; ball_index < world.ball_count; ++ball_index) {
        const BallState* ball = &world.balls[ball_index];
        BallContactManifold2D manifolds[BALL_ROOM_WALL_COUNT];
        const int count = ball_contact_circle_room_walls(
            ball_index,
            1000,
            ball_collision_vec2(ball->position_x_m, ball->position_y_m),
            ball->radius_m,
            world.room_width_m,
            world.room_height_m,
            manifolds,
            BALL_ROOM_WALL_COUNT);
        if (count < 0) {
            fprintf(stderr, "Circle-wall contact generation failed for scenario %s ball %d\n", scenario->name, ball_index);
            return 1;
        }

        for (int contact_index = 0; contact_index < count; ++contact_index) {
            char contact_summary[512];
            const int wall_index = manifolds[contact_index].body_b_id - 1000;
            if (wall_index >= 0 && wall_index < BALL_ROOM_WALL_COUNT) {
                ++wall_counts[wall_index];
            }
            if (wall_contact_count >= MAX_BALLS * BALL_ROOM_WALL_COUNT ||
                !ball_contact_manifold_write_summary(&manifolds[contact_index], contact_summary, sizeof(contact_summary))) {
                fprintf(stderr, "Contact summary failed for scenario %s ball %d\n", scenario->name, ball_index);
                return 1;
            }
            snprintf(
                wall_contact_summaries[wall_contact_count],
                sizeof(wall_contact_summaries[wall_contact_count]),
                "%s",
                contact_summary);
            ++wall_contact_count;
        }
    }

    for (int body_a_index = 0; body_a_index < world.ball_count; ++body_a_index) {
        const BallState* ball_a = &world.balls[body_a_index];
        for (int body_b_index = body_a_index + 1; body_b_index < world.ball_count; ++body_b_index) {
            const BallState* ball_b = &world.balls[body_b_index];
            BallContactManifold2D manifold = ball_contact_manifold_zero();
            char contact_summary[512];
            const int count = ball_contact_circle_circle(
                body_a_index,
                body_b_index,
                ball_collision_vec2(ball_a->position_x_m, ball_a->position_y_m),
                ball_a->radius_m,
                ball_collision_vec2(ball_b->position_x_m, ball_b->position_y_m),
                ball_b->radius_m,
                &manifold);
            if (count < 0) {
                fprintf(stderr, "Circle-circle contact generation failed for scenario %s bodies %d/%d\n", scenario->name, body_a_index, body_b_index);
                return 1;
            }
            if (count == 0) {
                continue;
            }
            if (pair_contact_count >= (MAX_BALLS * (MAX_BALLS - 1)) / 2 ||
                !ball_contact_manifold_write_summary(&manifold, contact_summary, sizeof(contact_summary))) {
                fprintf(stderr, "Pair contact summary failed for scenario %s bodies %d/%d\n", scenario->name, body_a_index, body_b_index);
                return 1;
            }
            snprintf(
                pair_contact_summaries[pair_contact_count],
                sizeof(pair_contact_summaries[pair_contact_count]),
                "%s",
                contact_summary);
            ++pair_contact_count;
        }
    }

    replay_world = world;
    world_run_fixed_ticks(&replay_world, HEADLESS_CONTRACT_TICKS);
    if (!ball_rigid_world_load_from_world_state(&replay_rigid_world, &replay_world)) {
        fprintf(stderr, "Replay rigid world load failed for scenario %s\n", scenario->name);
        return 1;
    }

    for (int ball_index = 0; ball_index < replay_world.ball_count; ++ball_index) {
        const BallState* ball = &replay_world.balls[ball_index];
        BallContactManifold2D manifolds[BALL_ROOM_WALL_COUNT];
        const int count = ball_contact_circle_room_walls(
            ball_index,
            BALL_CONTACT_DEBUG_WALL_BODY_ID_BASE,
            ball_collision_vec2(ball->position_x_m, ball->position_y_m),
            ball->radius_m,
            replay_world.room_width_m,
            replay_world.room_height_m,
            manifolds,
            BALL_ROOM_WALL_COUNT);
        if (count < 0) {
            fprintf(stderr, "Replay circle-wall contact generation failed for scenario %s ball %d\n", scenario->name, ball_index);
            return 1;
        }

        for (int contact_index = 0; contact_index < count; ++contact_index) {
            const int wall_index = manifolds[contact_index].body_b_id - BALL_CONTACT_DEBUG_WALL_BODY_ID_BASE;
            BallRigidBody2D* body_a = ball_contact_debug_find_body(&replay_rigid_world, manifolds[contact_index].body_a_id);
            BallRigidBody2D wall_body;
            if (manifolds[contact_index].penetration_depth_m <= 0.000001) {
                continue;
            }
            if (body_a == NULL ||
                !ball_contact_debug_init_wall_body(
                    &wall_body,
                    manifolds[contact_index].body_b_id,
                    wall_index,
                    replay_world.room_width_m,
                    replay_world.room_height_m,
                    ball_rigid_body_material(replay_world.restitution, 1.0 - replay_world.wall_tangent_damping)) ||
                !ball_contact_debug_store_solver_replay_summary(
                    solver_replay_summaries,
                    &solver_replay_count,
                    "sample_wall",
                    body_a,
                    &wall_body,
                    &manifolds[contact_index],
                    solver_config)) {
                fprintf(stderr, "Replay wall solver summary failed for scenario %s ball %d\n", scenario->name, ball_index);
                return 1;
            }
            ++solver_replay_sample_count;
        }
    }

    for (int body_a_index = 0; body_a_index < replay_world.ball_count; ++body_a_index) {
        const BallState* ball_a = &replay_world.balls[body_a_index];
        for (int body_b_index = body_a_index + 1; body_b_index < replay_world.ball_count; ++body_b_index) {
            const BallState* ball_b = &replay_world.balls[body_b_index];
            BallContactManifold2D manifold = ball_contact_manifold_zero();
            const int count = ball_contact_circle_circle(
                body_a_index,
                body_b_index,
                ball_collision_vec2(ball_a->position_x_m, ball_a->position_y_m),
                ball_a->radius_m,
                ball_collision_vec2(ball_b->position_x_m, ball_b->position_y_m),
                ball_b->radius_m,
                &manifold);
            if (count < 0) {
                fprintf(stderr, "Replay circle-circle contact generation failed for scenario %s bodies %d/%d\n", scenario->name, body_a_index, body_b_index);
                return 1;
            }
            if (count == 0) {
                continue;
            }
            if (manifold.penetration_depth_m <= 0.000001) {
                continue;
            }

            BallRigidBody2D* body_a = ball_contact_debug_find_body(&replay_rigid_world, manifold.body_a_id);
            BallRigidBody2D* body_b = ball_contact_debug_find_body(&replay_rigid_world, manifold.body_b_id);
            if (body_a == NULL ||
                body_b == NULL ||
                !ball_contact_debug_store_solver_replay_summary(
                    solver_replay_summaries,
                    &solver_replay_count,
                    "sample_pair",
                    body_a,
                    body_b,
                    &manifold,
                    solver_config)) {
                fprintf(stderr, "Replay pair solver summary failed for scenario %s bodies %d/%d\n", scenario->name, body_a_index, body_b_index);
                return 1;
            }
            ++solver_replay_sample_count;
        }
    }

    if (replay_world.ball_count > 0) {
        BallRigidBody2D* source_body = ball_contact_debug_find_body(&replay_rigid_world, 0);
        if (source_body == NULL ||
            source_body->shape.kind != BALL_COLLISION_SHAPE_CIRCLE) {
            fprintf(stderr, "Replay fixture source body failed for scenario %s\n", scenario->name);
            return 1;
        }

        BallRigidBody2D fixture_body = *source_body;
        const double fixture_radius_m = fixture_body.shape.data.circle.radius_m;
        fixture_body.position_m = ball_collision_vec2(replay_world.room_width_m * 0.5, fixture_radius_m - 0.050);
        fixture_body.velocity_mps = ball_collision_vec2(0.250, -1.250);
        if (!ball_rigid_body_validate(&fixture_body)) {
            fprintf(stderr, "Replay fixture body validation failed for scenario %s\n", scenario->name);
            return 1;
        }

        BallContactManifold2D fixture_manifolds[BALL_ROOM_WALL_COUNT];
        const int fixture_contact_count = ball_contact_circle_room_walls(
            fixture_body.id,
            BALL_CONTACT_DEBUG_WALL_BODY_ID_BASE,
            fixture_body.position_m,
            fixture_radius_m,
            replay_world.room_width_m,
            replay_world.room_height_m,
            fixture_manifolds,
            BALL_ROOM_WALL_COUNT);
        if (fixture_contact_count < 0) {
            fprintf(stderr, "Replay fixture contact generation failed for scenario %s\n", scenario->name);
            return 1;
        }

        for (int fixture_contact_index = 0; fixture_contact_index < fixture_contact_count; ++fixture_contact_index) {
            const int wall_index = fixture_manifolds[fixture_contact_index].body_b_id - BALL_CONTACT_DEBUG_WALL_BODY_ID_BASE;
            if (wall_index != BALL_ROOM_WALL_FLOOR) {
                continue;
            }

            BallRigidBody2D wall_body;
            if (!ball_contact_debug_init_wall_body(
                    &wall_body,
                    fixture_manifolds[fixture_contact_index].body_b_id,
                    wall_index,
                    replay_world.room_width_m,
                    replay_world.room_height_m,
                    ball_rigid_body_material(replay_world.restitution, 1.0 - replay_world.wall_tangent_damping)) ||
                !ball_contact_debug_store_solver_replay_summary(
                    solver_replay_summaries,
                    &solver_replay_count,
                    "fixture_floor",
                    &fixture_body,
                    &wall_body,
                    &fixture_manifolds[fixture_contact_index],
                    solver_config)) {
                fprintf(stderr, "Replay fixture solver summary failed for scenario %s\n", scenario->name);
                return 1;
            }
            ++solver_replay_fixture_count;
            break;
        }
    }

    fprintf(stream, "summary_mode=contact_debug\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "contact_profile=circle_wall_pair_initial_solver_replay_v1\n");
    fprintf(stream, "runtime_balls=%d\n", world.ball_count);
    fprintf(stream, "rigid_bodies=%d\n", rigid_world.body_count);
    fprintf(stream, "generated_contacts=%d\n", wall_contact_count + pair_contact_count);
    fprintf(stream, "wall_contacts=%d\n", wall_contact_count);
    fprintf(stream, "wall_left_contacts=%d\n", wall_counts[BALL_ROOM_WALL_LEFT]);
    fprintf(stream, "wall_right_contacts=%d\n", wall_counts[BALL_ROOM_WALL_RIGHT]);
    fprintf(stream, "wall_floor_contacts=%d\n", wall_counts[BALL_ROOM_WALL_FLOOR]);
    fprintf(stream, "wall_ceiling_contacts=%d\n", wall_counts[BALL_ROOM_WALL_CEILING]);
    fprintf(stream, "pair_contacts=%d\n", pair_contact_count);
    fprintf(stream, "contact_generation=circle_wall_pair_initial\n");
    fprintf(stream, "solver_replay_source=fixed_tick_sample_copy_and_fixture_copy\n");
    fprintf(stream, "solver_replay_sample_ticks=%d\n", HEADLESS_CONTRACT_TICKS);
    fprintf(stream, "solver_replay_contacts=%d\n", solver_replay_count);
    fprintf(stream, "solver_replay_sample_contacts=%d\n", solver_replay_sample_count);
    fprintf(stream, "solver_replay_fixture_contacts=%d\n", solver_replay_fixture_count);
    fprintf(stream, "solver_replay_mutates_runtime=0\n");
    for (int i = 0; i < wall_contact_count; ++i) {
        fprintf(stream, "wall_contact[%d]=%s\n", i, wall_contact_summaries[i]);
    }
    for (int i = 0; i < pair_contact_count; ++i) {
        fprintf(stream, "pair_contact[%d]=%s\n", i, pair_contact_summaries[i]);
    }
    for (int i = 0; i < solver_replay_count; ++i) {
        fprintf(stream, "solver_replay[%d]=%s\n", i, solver_replay_summaries[i]);
    }
    fprintf(stream, "runtime_behavior=unchanged\n");
    return 0;
}

int run_headless_artifact_mode(
    int scenario_index,
    const char* output_dir,
    int wall_solver_mode,
    int rigid_runtime_render_mode) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (!output_dir || output_dir[0] == '\0') {
        fprintf(stderr, "headless artifact mode requires --output-dir=dir\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    world_set_wall_solver_mode(&world, wall_solver_mode);
    world_run_fixed_ticks(&world, HEADLESS_CONTRACT_TICKS);
    return write_headless_artifacts(&world, HEADLESS_CONTRACT_TICKS, output_dir, rigid_runtime_render_mode);
}
