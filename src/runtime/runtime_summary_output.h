#ifndef BALL_BOUNCE_SIM_RUNTIME_SUMMARY_OUTPUT_H
#define BALL_BOUNCE_SIM_RUNTIME_SUMMARY_OUTPUT_H

#include "scenario/scenario_catalog.h"

#include <stdio.h>

int ball_runtime_summary_require_stream_and_scenario(
    FILE* stream,
    int scenario_index,
    const char* mode_label,
    const ScenarioSeed** out_scenario);

void ball_runtime_summary_write_gate_header(
    FILE* stream,
    const char* summary_mode,
    const char* scenario_name,
    const char* runtime_gate);

#endif
