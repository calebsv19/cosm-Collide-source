#include "app/app_simulation_menu_style.h"

#include <string.h>

static SimulationMenuColor from_core(CoreThemeColor color) {
    return (SimulationMenuColor){color.r, color.g, color.b, color.a};
}

static SimulationMenuColor blend(SimulationMenuColor base, SimulationMenuColor overlay, unsigned overlay_percent) {
    const unsigned base_percent = 100u - overlay_percent;
    return (SimulationMenuColor){
        (uint8_t)((base.r * base_percent + overlay.r * overlay_percent) / 100u),
        (uint8_t)((base.g * base_percent + overlay.g * overlay_percent) / 100u),
        (uint8_t)((base.b * base_percent + overlay.b * overlay_percent) / 100u),
        255
    };
}

int simulation_menu_style_init(SimulationMenuStyle* style) {
    SimulationMenuColor surface_0;
    SimulationMenuColor surface_1;
    SimulationMenuColor surface_2;
    SimulationMenuColor accent;
    if (!style) return 0;
    memset(style, 0, sizeof(*style));
    if (core_theme_get_preset(CORE_THEME_PRESET_MAP_FORGE_DEFAULT, &style->theme).code != CORE_OK ||
        core_font_get_preset(CORE_FONT_PRESET_IDE, &style->fonts).code != CORE_OK) return 0;

    surface_0 = from_core(style->theme.colors[CORE_THEME_COLOR_SURFACE_0]);
    surface_1 = from_core(style->theme.colors[CORE_THEME_COLOR_SURFACE_1]);
    surface_2 = from_core(style->theme.colors[CORE_THEME_COLOR_SURFACE_2]);
    accent = from_core(style->theme.colors[CORE_THEME_COLOR_ACCENT_PRIMARY]);
    style->colors[SIMULATION_MENU_COLOR_BACKGROUND] = surface_0;
    style->colors[SIMULATION_MENU_COLOR_PANEL] = surface_1;
    style->colors[SIMULATION_MENU_COLOR_PANEL_RAISED] = blend(surface_1, surface_2, 30);
    style->colors[SIMULATION_MENU_COLOR_BORDER] = blend(surface_1, surface_2, 54);
    style->colors[SIMULATION_MENU_COLOR_TEXT_PRIMARY] = from_core(style->theme.colors[CORE_THEME_COLOR_TEXT_PRIMARY]);
    style->colors[SIMULATION_MENU_COLOR_TEXT_MUTED] = from_core(style->theme.colors[CORE_THEME_COLOR_TEXT_MUTED]);
    style->colors[SIMULATION_MENU_COLOR_ACCENT] = accent;
    style->colors[SIMULATION_MENU_COLOR_MODE_2D] = from_core(style->theme.colors[CORE_THEME_COLOR_STATUS_OK]);
    style->colors[SIMULATION_MENU_COLOR_MODE_3D] = accent;
    style->colors[SIMULATION_MENU_COLOR_LIBRARY] = from_core(style->theme.colors[CORE_THEME_COLOR_STATUS_WARN]);
    style->colors[SIMULATION_MENU_COLOR_ERROR] = from_core(style->theme.colors[CORE_THEME_COLOR_STATUS_ERROR]);
    return 1;
}

SimulationMenuColor simulation_menu_style_color(const SimulationMenuStyle* style,
                                                 SimulationMenuColorRole role) {
    if (!style || role < SIMULATION_MENU_COLOR_BACKGROUND || role >= SIMULATION_MENU_COLOR_COUNT)
        return (SimulationMenuColor){255, 0, 255, 255};
    return style->colors[role];
}

int simulation_menu_style_font(const SimulationMenuStyle* style,
                               SimulationMenuFontUsage usage,
                               SimulationMenuFontSpec* out_spec) {
    static const CoreFontRoleId roles[] = {
        CORE_FONT_ROLE_UI_BOLD,
        CORE_FONT_ROLE_UI_BOLD,
        CORE_FONT_ROLE_UI_REGULAR,
        CORE_FONT_ROLE_UI_REGULAR
    };
    static const CoreFontTextSizeTier tiers[] = {
        CORE_FONT_TEXT_SIZE_HEADER,
        CORE_FONT_TEXT_SIZE_TITLE,
        CORE_FONT_TEXT_SIZE_PARAGRAPH,
        CORE_FONT_TEXT_SIZE_CAPTION
    };
    static const unsigned scale_percent[] = {150, 120, 112, 108};
    int tier_points;
    if (!style || !out_spec || usage < SIMULATION_MENU_FONT_DISPLAY || usage >= SIMULATION_MENU_FONT_USAGE_COUNT)
        return 0;
    if (core_font_resolve_role(&style->fonts, roles[usage], &out_spec->role).code != CORE_OK ||
        core_font_point_size_for_tier(&out_spec->role, tiers[usage], &tier_points).code != CORE_OK) return 0;
    out_spec->point_size = (tier_points * (int)scale_percent[usage] + 50) / 100;
    return out_spec->point_size > 0;
}
