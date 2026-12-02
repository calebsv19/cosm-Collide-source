#ifndef BALL_BOUNCE_SIM_APP_SIMULATION_MENU_SHELL_H
#define BALL_BOUNCE_SIM_APP_SIMULATION_MENU_SHELL_H

#include "app/app_simulation_menu_model.h"

typedef enum SimulationMenuAction {
    SIMULATION_MENU_ACTION_QUIT = 0,
    SIMULATION_MENU_ACTION_LAUNCH
} SimulationMenuAction;

typedef struct SimulationMenuResult {
    SimulationMenuAction action;
    const char* launch_id;
} SimulationMenuResult;

SimulationMenuResult run_simulation_menu_app(SimulationMenuState* state);
int run_simulation_menu_vulkan_self_test(void);
int run_simulation_menu_sdl_fallback_self_test(void);

#endif
