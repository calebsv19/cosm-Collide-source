// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_summary_output.h"

int ball_runtime_summary_require_stream_and_scenario(
    FILE* stream,
    int scenario_index,
    const char* mode_label,
    const ScenarioSeed** out_scenario) {
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);

    if (scenario == NULL) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }
    if (stream == NULL) {
        fprintf(stderr, "%s summary mode requires an output stream\n", mode_label);
        return 2;
    }
    if (out_scenario != NULL) {
        *out_scenario = scenario;
    }
    return 0;
}

void ball_runtime_summary_write_gate_header(
    FILE* stream,
    const char* summary_mode,
    const char* scenario_name,
    const char* runtime_gate) {
    fprintf(stream, "summary_mode=%s\n", summary_mode);
    fprintf(stream, "scenario=%s\n", scenario_name);
    fprintf(stream, "runtime_gate=%s\n", runtime_gate);
}
