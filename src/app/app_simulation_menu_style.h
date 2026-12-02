#ifndef BALL_BOUNCE_SIM_APP_SIMULATION_MENU_STYLE_H
#define BALL_BOUNCE_SIM_APP_SIMULATION_MENU_STYLE_H

#include <stdint.h>

#include "core_font.h"
#include "core_theme.h"

typedef enum SimulationMenuColorRole {
    SIMULATION_MENU_COLOR_BACKGROUND = 0,
    SIMULATION_MENU_COLOR_PANEL,
    SIMULATION_MENU_COLOR_PANEL_RAISED,
    SIMULATION_MENU_COLOR_BORDER,
    SIMULATION_MENU_COLOR_TEXT_PRIMARY,
    SIMULATION_MENU_COLOR_TEXT_MUTED,
    SIMULATION_MENU_COLOR_ACCENT,
    SIMULATION_MENU_COLOR_MODE_2D,
    SIMULATION_MENU_COLOR_MODE_3D,
    SIMULATION_MENU_COLOR_LIBRARY,
    SIMULATION_MENU_COLOR_ERROR,
    SIMULATION_MENU_COLOR_COUNT
} SimulationMenuColorRole;

typedef enum SimulationMenuFontUsage {
    SIMULATION_MENU_FONT_DISPLAY = 0,
    SIMULATION_MENU_FONT_HEADING,
    SIMULATION_MENU_FONT_BODY,
    SIMULATION_MENU_FONT_SMALL,
    SIMULATION_MENU_FONT_USAGE_COUNT
} SimulationMenuFontUsage;

typedef struct SimulationMenuColor {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t a;
} SimulationMenuColor;

typedef struct SimulationMenuFontSpec {
    CoreFontRoleSpec role;
    int point_size;
} SimulationMenuFontSpec;

typedef struct SimulationMenuStyle {
    CoreThemePreset theme;
    CoreFontPreset fonts;
    SimulationMenuColor colors[SIMULATION_MENU_COLOR_COUNT];
} SimulationMenuStyle;

int simulation_menu_style_init(SimulationMenuStyle* style);
SimulationMenuColor simulation_menu_style_color(const SimulationMenuStyle* style,
                                                 SimulationMenuColorRole role);
int simulation_menu_style_font(const SimulationMenuStyle* style,
                               SimulationMenuFontUsage usage,
                               SimulationMenuFontSpec* out_spec);

#endif
