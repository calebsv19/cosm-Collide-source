#ifndef BALL_BOUNCE_SIM_SIMULATION_CORE_H
#define BALL_BOUNCE_SIM_SIMULATION_CORE_H

#include <stdio.h>

#include "app/ball_bounce_sim_types.h"

void world_run_fixed_tick(WorldState* world);
void world_run_fixed_ticks(WorldState* world, int tick_count);
const char* world_wall_solver_mode_name(int wall_solver_mode);
int world_parse_wall_solver_mode(const char* value, int* out_wall_solver_mode);
void world_set_wall_solver_mode(WorldState* world, int wall_solver_mode);
double world_total_kinetic_energy(const WorldState* world);
void print_headless_summary(FILE* stream, const WorldState* world, int tick_count);

#endif
