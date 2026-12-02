// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/collision2d/collision_mask_fixture_2d.h"
#include "physics/rigid2d/rigid_mask_runtime_2d.h"
#include "scenario/scenario_catalog.h"
#include "sim/simulation_core.h"

#include <stdio.h>

int run_collider_mask_fixture_summary_mode(FILE* stream, const char* fixture_name) {
    BallCollisionMaskFixture2D fixture = {0};
    char summary[1024];

    if (stream == NULL) {
        fprintf(stderr, "collider mask fixture summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_fixture_named(fixture_name, &fixture)) {
        fprintf(stderr, "Unknown collider mask fixture %s\n", fixture_name != NULL ? fixture_name : "(null)");
        return 2;
    }
    if (!ball_collision_mask_fixture_write_fixture_summary(&fixture, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask fixture summary failed for %s\n", fixture.name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_fixture\n");
    fprintf(stream, "fixture=%s\n", fixture.name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_outline_summary_mode(FILE* stream, const char* fixture_name) {
    BallCollisionMaskFixture2D fixture = {0};
    char summary[2048];

    if (stream == NULL) {
        fprintf(stderr, "collider mask outline summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_fixture_named(fixture_name, &fixture)) {
        fprintf(stderr, "Unknown collider mask fixture %s\n", fixture_name != NULL ? fixture_name : "(null)");
        return 2;
    }
    if (!ball_collision_mask_fixture_write_outline_summary(&fixture, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask outline summary failed for %s\n", fixture.name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_outline\n");
    fprintf(stream, "fixture=%s\n", fixture.name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_curated_fixture_summary_mode(FILE* stream, const char* set_name) {
    char summary[8192];

    if (stream == NULL) {
        fprintf(stderr, "collider mask curated fixture summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_fixture_write_curated_summary(set_name, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask curated fixture summary failed for %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }

    fprintf(stream, "summary_mode=collider_mask_curated_fixture\n");
    fprintf(stream, "fixture_set=%s\n", set_name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_decomposition_summary_mode(FILE* stream, const char* fixture_name) {
    BallCollisionMaskDecomposition2D decomposition = {0};
    char summary[2048];

    if (stream == NULL) {
        fprintf(stderr, "collider mask decomposition summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_decompose_named(fixture_name, &decomposition)) {
        fprintf(stderr, "Collider mask decomposition failed for %s\n", fixture_name != NULL ? fixture_name : "(null)");
        return 2;
    }
    if (!ball_collision_mask_decomposition_write_summary(&decomposition, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask decomposition summary failed for %s\n", decomposition.fixture_name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_decomposition\n");
    fprintf(stream, "fixture=%s\n", decomposition.fixture_name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_curated_decomposition_summary_mode(FILE* stream, const char* set_name) {
    char summary[8192];

    if (stream == NULL) {
        fprintf(stderr, "collider mask curated decomposition summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_decomposition_write_curated_summary(set_name, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask curated decomposition summary failed for %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }

    fprintf(stream, "summary_mode=collider_mask_curated_decomposition\n");
    fprintf(stream, "fixture_set=%s\n", set_name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_compound_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    BallCollisionMaskDecomposition2D decomposition = {0};
    char summary[4096];

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "collider mask compound summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_decompose_named("mask_notch_v1", &decomposition)) {
        fprintf(stderr, "Collider mask decomposition failed for mask_notch_v1\n");
        return 2;
    }
    if (!ball_collision_mask_decomposition_write_compound_summary(
            &decomposition,
            1.0,
            summary,
            sizeof(summary))) {
        fprintf(stderr, "Collider mask compound summary failed for %s\n", decomposition.fixture_name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_compound\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "fixture=%s\n", decomposition.fixture_name);
    fprintf(stream, "generated_fixture=mask_notch_compound_v1\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_curated_compound_summary_mode(FILE* stream, const char* set_name) {
    char summary[12288];

    if (stream == NULL) {
        fprintf(stderr, "collider mask curated compound summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_collision_mask_decomposition_write_curated_compound_summary(set_name, 1.0, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask curated compound summary failed for %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }

    fprintf(stream, "summary_mode=collider_mask_curated_compound\n");
    fprintf(stream, "fixture_set=%s\n", set_name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_runtime_contact_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidMaskRuntime2D runtime;
    BallCompoundRoomContactSummary2D contacts;
    char summary[12288];

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "collider mask runtime contact summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_mask_runtime_init(
            &runtime,
            world.room_width_m,
            world.room_height_m,
            world.gravity_y_mps2,
            world.linear_drag_per_second,
            world.restitution,
            world.wall_tangent_damping,
            world.pair_tangent_damping) ||
        !ball_rigid_mask_runtime_set_contact_fixture(&runtime) ||
        !ball_rigid_mask_runtime_generate_contacts(&runtime, &contacts) ||
        !ball_rigid_mask_runtime_write_summary(&runtime, &contacts, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask runtime contact summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_runtime_contact\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "fixture=mask_notch_v1\n");
    fprintf(stream, "generated_fixture=mask_notch_compound_v1\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_curated_runtime_contact_summary_mode(FILE* stream, const char* set_name) {
    const int scenario_index = scenario_index_from_name("impact-gauntlet");
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    char summary[32768];

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for impact-gauntlet\n");
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "collider mask curated runtime contact summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_mask_runtime_write_curated_contact_summary(
            set_name,
            world.room_width_m,
            world.room_height_m,
            world.gravity_y_mps2,
            world.linear_drag_per_second,
            world.restitution,
            world.wall_tangent_damping,
            world.pair_tangent_damping,
            summary,
            sizeof(summary))) {
        fprintf(stderr, "Collider mask curated runtime contact summary failed for %s\n", set_name != NULL ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_curated_runtime_contact\n");
    fprintf(stream, "fixture_set=%s\n", set_name);
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=summary_only\n");
    return 0;
}

int run_collider_mask_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    BallRigidMaskRuntime2D runtime;
    BallRigidMaskRuntimeResponseSummary2D response;
    char summary[8192];

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "collider mask response summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_mask_runtime_init(
            &runtime,
            world.room_width_m,
            world.room_height_m,
            world.gravity_y_mps2,
            world.linear_drag_per_second,
            world.restitution,
            world.wall_tangent_damping,
            world.pair_tangent_damping)) {
        fprintf(stderr, "Collider mask response runtime initialization failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_mask_runtime_set_contact_fixture(&runtime)) {
        fprintf(stderr, "Collider mask response fixture setup failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_mask_runtime_apply_first_contact_response(
            &runtime,
            1.0 / (double)FIXED_TICK_HZ,
            &response)) {
        fprintf(stderr, "Collider mask response solve failed for scenario %s\n", scenario->name);
        return 1;
    }
    if (!ball_rigid_mask_runtime_write_response_summary(&response, summary, sizeof(summary))) {
        fprintf(stderr, "Collider mask response summary write failed for scenario %s\n", scenario->name);
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_response\n");
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "runtime_gate=mask_notch_compound_response_v1\n");
    fprintf(stream, "fixture=mask_notch_compound_left_floor_contact\n");
    fprintf(stream, "generated_fixture=mask_notch_compound_v1\n");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}

int run_collider_mask_curated_response_summary_mode(FILE* stream, const char* set_name) {
    const int scenario_index = scenario_index_from_name("impact-gauntlet");
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    char summary[32768];

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for impact-gauntlet\n");
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "collider mask curated response summary mode requires an output stream\n");
        return 2;
    }

    world_reset(&world, scenario_index);
    if (!ball_rigid_mask_runtime_write_curated_response_summary(
            set_name,
            world.room_width_m,
            world.room_height_m,
            world.gravity_y_mps2,
            world.linear_drag_per_second,
            world.restitution,
            world.wall_tangent_damping,
            world.pair_tangent_damping,
            1.0 / (double)FIXED_TICK_HZ,
            summary,
            sizeof(summary))) {
        fprintf(stderr, "Collider mask curated response summary failed for %s\n", set_name != NULL ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=collider_mask_curated_response\n");
    fprintf(stream, "fixture_set=%s\n", set_name);
    fprintf(stream, "scenario=%s\n", scenario->name);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "runtime_behavior=gate_only\n");
    return 0;
}
