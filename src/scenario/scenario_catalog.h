#ifndef BALL_BOUNCE_SIM_SCENARIO_CATALOG_H
#define BALL_BOUNCE_SIM_SCENARIO_CATALOG_H

#include <stdio.h>

#include "app/ball_bounce_sim_types.h"

int scenario_seed_count(void);
const ScenarioSeed* scenario_seed_at(int index);
void print_scenario_list(FILE* stream);
void print_scenario_details(FILE* stream, int index);
int scenario_index_from_name(const char* name);
void print_usage(FILE* stream, const char* program_name);
void world_reset(WorldState* world, int scenario_index);
int validate_scenarios(FILE* stream);

#endif
