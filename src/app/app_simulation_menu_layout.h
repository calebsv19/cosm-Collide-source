#ifndef APP_SIMULATION_MENU_LAYOUT_H
#define APP_SIMULATION_MENU_LAYOUT_H

#include <SDL2/SDL.h>

#include "app/app_simulation_menu_model.h"

enum {
    SIMULATION_MENU_DEFAULT_WIDTH = 760,
    SIMULATION_MENU_DEFAULT_HEIGHT = 500,
    SIMULATION_MENU_MIN_WIDTH = 520,
    SIMULATION_MENU_MIN_HEIGHT = 360
};

typedef struct SimulationMenuLayout {
    int width;
    int height;
    int margin;
    SDL_Rect mode[SIMULATION_MENU_SECTION_COUNT];
    SDL_Rect search;
    SDL_Rect list;
    SDL_Rect secondary;
    SDL_Rect run;
    int title_x;
    int title_y;
    int footer_text_y;
} SimulationMenuLayout;

void simulation_menu_layout_compute(int width, int height, SimulationMenuLayout* out_layout);

#endif
