// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "physics/rigid2d/rigid_pair_response_2d.h"
#include "runtime/runtime_summary_output.h"
#include "scenario/scenario_catalog.h"

#include <stdio.h>

int run_rigid_pair_circle_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = NULL;
    BallRigidPairCircleResponseSummary2D response_summary;
    char summary[4096];
    int status = ball_runtime_summary_require_stream_and_scenario(
        stream,
        scenario_index,
        "rigid pair circle response",
        &scenario);

    if (status != 0) {
        return status;
    }
    if (!ball_rigid_pair_circle_response_summary_init(&response_summary) ||
        !ball_rigid_pair_circle_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid pair circle response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_pair_circle_response",
        scenario->name,
        "rigid_pair_circle_response_v1");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_pair_square_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = NULL;
    BallRigidPairSquareResponseSummary2D response_summary;
    char summary[4096];
    int status = ball_runtime_summary_require_stream_and_scenario(
        stream,
        scenario_index,
        "rigid pair square response",
        &scenario);

    if (status != 0) {
        return status;
    }
    if (!ball_rigid_pair_square_response_summary_init(&response_summary) ||
        !ball_rigid_pair_square_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid pair square response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_pair_square_response",
        scenario->name,
        "rigid_pair_square_response_v1");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_pair_hex_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = NULL;
    BallRigidPairHexResponseSummary2D response_summary;
    char summary[4096];
    int status = ball_runtime_summary_require_stream_and_scenario(
        stream,
        scenario_index,
        "rigid pair hex response",
        &scenario);

    if (status != 0) {
        return status;
    }
    if (!ball_rigid_pair_hex_response_summary_init(&response_summary) ||
        !ball_rigid_pair_hex_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid pair hex response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_pair_hex_response",
        scenario->name,
        "rigid_pair_hex_response_v1");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_pair_compound_response_summary_mode(FILE* stream, int scenario_index) {
    const ScenarioSeed* scenario = NULL;
    BallRigidPairCompoundResponseSummary2D response_summary;
    char summary[4096];
    int status = ball_runtime_summary_require_stream_and_scenario(
        stream,
        scenario_index,
        "rigid pair compound response",
        &scenario);

    if (status != 0) {
        return status;
    }
    if (!ball_rigid_pair_compound_response_summary_init(&response_summary) ||
        !ball_rigid_pair_compound_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid pair compound response summary failed for scenario %s\n", scenario->name);
        return 1;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_pair_compound_response",
        scenario->name,
        "rigid_pair_compound_response_v1");
    fprintf(stream, "%s\n", summary);
    return 0;
}
