#ifndef BALL_BOUNCE_SIM_APP_SIMULATION_MENU_SEARCH_H
#define BALL_BOUNCE_SIM_APP_SIMULATION_MENU_SEARCH_H

#include "app/app_simulation_menu_model.h"

int simulation_menu_search_focused(const SimulationMenuState* state);
void simulation_menu_search_set_focused(SimulationMenuState* state, int focused);
int simulation_menu_search_append(SimulationMenuState* state, const char* text);
int simulation_menu_search_backspace(SimulationMenuState* state);

#endif
