#ifndef BALL_BOUNCE_SIM_TYPES_H
#define BALL_BOUNCE_SIM_TYPES_H

#include <SDL2/SDL.h>

#include "core_sim.h"
#include "input/ball_bounce_sim_input_routing.h"

enum {
    WINDOW_WIDTH = 960,
    WINDOW_HEIGHT = 640,
    ROOM_MARGIN_PX = 80,
    FIXED_TICK_HZ = 60,
    MAX_BALLS = 5,
    HEADLESS_CONTRACT_SECONDS = 10,
    HEADLESS_CONTRACT_TICKS = FIXED_TICK_HZ * HEADLESS_CONTRACT_SECONDS
};

typedef enum BallWallSolverMode {
    BALL_WALL_SOLVER_LEGACY = 0,
    BALL_WALL_SOLVER_FIXTURE = 1
} BallWallSolverMode;

typedef struct BallState {
    double position_x_m;
    double position_y_m;
    double velocity_x_mps;
    double velocity_y_mps;
    double radius_m;
    double mass_kg;
    double kinetic_energy_j;
    Uint8 color_r;
    Uint8 color_g;
    Uint8 color_b;
} BallState;

typedef struct WorldState {
    const char* scenario_name;
    const char* scenario_description;
    double room_width_m;
    double room_height_m;
    double gravity_y_mps2;
    double linear_drag_per_second;
    double restitution;
    double wall_tangent_damping;
    double pair_tangent_damping;
    double simulation_time_s;
    int solver_substeps;
    int wall_solver_mode;
    int ball_count;
    BallState balls[MAX_BALLS];
} WorldState;

typedef struct ScenarioSeed {
    const char* name;
    const char* description;
    WorldState world;
} ScenarioSeed;

typedef struct AppShell {
    int running;
    int requested_reset;
    int scenario_index;
    int frame_index;
    int wall_solver_mode;
    int rigid_runtime_render_mode;
    double accumulator_seconds;
    Uint64 last_counter;
    CoreSimLoopState sim_loop;
    BallBounceSimInputDiagnostics input_diagnostics;
} AppShell;

#endif
