#include "app/app_simulation_menu_layout.h"

static int clamp_int(int value, int minimum, int maximum) {
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

void simulation_menu_layout_compute(int width, int height, SimulationMenuLayout* out_layout) {
    int margin;
    int mode_width;
    int search_width;
    int list_y;
    int footer_height;
    if (!out_layout) return;
    width = width < SIMULATION_MENU_MIN_WIDTH ? SIMULATION_MENU_MIN_WIDTH : width;
    height = height < SIMULATION_MENU_MIN_HEIGHT ? SIMULATION_MENU_MIN_HEIGHT : height;
    margin = clamp_int(width / 27, 20, 36);
    mode_width = clamp_int((width - margin * 2) / 7, 86, 112);
    search_width = clamp_int((width - margin * 2) * 2 / 5, 190, 320);
    list_y = 118;
    footer_height = 82;
    *out_layout = (SimulationMenuLayout){
        .width = width,
        .height = height,
        .margin = margin,
        .mode = {
            {margin, 64, mode_width, 36},
            {margin + mode_width + 8, 64, mode_width, 36},
            {margin + (mode_width + 8) * 2, 64, mode_width, 36},
        },
        .search = {width - margin - search_width, 64, search_width, 36},
        .list = {margin, list_y, width - margin * 2, height - list_y - footer_height},
        .secondary = {width - margin - 236, height - 56, 120, 36},
        .run = {width - margin - 104, height - 56, 104, 36},
        .title_x = margin,
        .title_y = 22,
        .footer_text_y = height - 50,
    };
}
