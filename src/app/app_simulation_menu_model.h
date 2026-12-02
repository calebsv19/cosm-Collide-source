#ifndef BALL_BOUNCE_SIM_APP_SIMULATION_MENU_MODEL_H
#define BALL_BOUNCE_SIM_APP_SIMULATION_MENU_MODEL_H

#include <stddef.h>

#include "catalog/simulation_catalog.h"
#include "scene/scene_library.h"

typedef enum SimulationMenuSection {
    SIMULATION_MENU_2D = 0,
    SIMULATION_MENU_3D,
    SIMULATION_MENU_SCENES,
    SIMULATION_MENU_SECTION_COUNT
} SimulationMenuSection;

typedef enum SimulationMenuItemKind {
    SIMULATION_MENU_ITEM_PRESET = 0,
    SIMULATION_MENU_ITEM_SCENE
} SimulationMenuItemKind;

typedef struct SimulationMenuItem {
    SimulationMenuItemKind kind;
    const char* id;
    const char* title;
    const char* description;
    const char* category;
    SimulationDimension dimension;
    int favorite;
    const SimulationPresetDescriptor* preset;
    const BallSceneProject* scene;
} SimulationMenuItem;

typedef struct SimulationMenuState {
    SimulationMenuSection section;
    size_t selected[SIMULATION_MENU_SECTION_COUNT];
    int scroll_offset[SIMULATION_MENU_SECTION_COUNT];
    char query[SIMULATION_MENU_SECTION_COUNT][64];
    int search_focused;
    BallSceneLibrary* scene_library;
} SimulationMenuState;

void simulation_menu_state_init(SimulationMenuState* state);
void simulation_menu_bind_scene_library(SimulationMenuState* state, BallSceneLibrary* library);
void simulation_menu_set_section(SimulationMenuState* state, SimulationMenuSection section);
size_t simulation_menu_selected(const SimulationMenuState* state);
void simulation_menu_set_selected(SimulationMenuState* state, size_t selected);
int simulation_menu_scroll_offset(const SimulationMenuState* state);
void simulation_menu_set_scroll_offset(SimulationMenuState* state, int scroll_offset);
const char* simulation_menu_query(const SimulationMenuState* state);
char* simulation_menu_query_mutable(SimulationMenuState* state);
size_t simulation_menu_visible_count(const SimulationMenuState* state);
const SimulationPresetDescriptor* simulation_menu_visible_at(const SimulationMenuState* state, size_t index);
int simulation_menu_visible_item_at(const SimulationMenuState* state, size_t index, SimulationMenuItem* out_item);
const char* simulation_menu_section_name(SimulationMenuSection section);

#endif
