#include "app/ball_control_strip.h"
#include "render/ball_ui_painter.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int ball_control_strip_init(BallControlStrip *s) {
    memset(s, 0, sizeof(*s));
    kit_ui_surface_reset(&s->controls.surface);
    return simulation_menu_style_init(&s->style);
}
void ball_control_strip_destroy(BallControlStrip *s) {
    ball_ui_font_close(s->font);
    s->font = NULL;
}
int ball_control_strip_sync(BallControlStrip *s, float scale, int enabled) {
    if (!isfinite(scale) || scale < 1) return 0;
    if (!s->font || s->scale != scale) {
        SimulationMenuFontSpec spec;
        if (!simulation_menu_style_font(&s->style, SIMULATION_MENU_FONT_SMALL, &spec)) return 0;
        const char *root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
        if (!root) root = getenv("CORE_FONT_RESOURCE_ROOT");
        char bundled[2048];
        const char *paths[6] = {NULL, spec.role.fallback_path, spec.role.primary_path,
            "/System/Library/Fonts/SFNS.ttf", "/System/Library/Fonts/Supplemental/Arial.ttf",
            "/Library/Fonts/Arial.ttf"};
        if (root && snprintf(bundled, sizeof(bundled), "%s/fonts/Lato-Regular.ttf", root) < (int)sizeof(bundled))
            paths[0] = bundled;
        TTF_Font *next = NULL;
        int points = (int)lroundf(spec.point_size * scale);
        for (int i = 0; i < 6 && !next; ++i) {
            if (!paths[i] || !paths[i][0]) continue;
            next = TTF_OpenFont(paths[i], points);
            if (next) ball_ui_font_register(next, paths[i], spec.point_size, points);
        }
        if (!next) return 0;
        ball_ui_font_close(s->font);
        s->font = next;
        s->scale = scale;
    }
    kit_ui_surface_begin(&s->controls.surface, 1);
    for (uint64_t i = 0; i < 5; ++i) {
        if (kit_ui_surface_register(&s->controls.surface, (KitUiSurfaceKey){1,i+1},
                (KitRenderRect){20+148*i,58,138,40}, NULL, enabled, NULL).code != CORE_OK)
            return 0;
    }
    return kit_ui_surface_end(&s->controls.surface).code == CORE_OK;
}
int ball_control_strip_event(BallControlStrip *s, const SDL_Event *e, int *claimed) {
    return ball_ui_menu_event(&s->controls, e, claimed);
}
void ball_control_strip_text(BallControlStrip *s, SDL_Renderer *r, int x, int y, const char *text) {
    SimulationMenuColor c = simulation_menu_style_color(&s->style, SIMULATION_MENU_COLOR_TEXT_PRIMARY);
    ball_ui_painter_text(r, s->font, s->scale, x, y, 4096,
                         (SDL_Color){c.r,c.g,c.b,c.a}, text);
}
int ball_control_strip_draw(BallControlStrip *s, SDL_Renderer *r, const char *const labels[5]) {
    for (uint64_t i = 0; i < 5; ++i) {
        if (!ball_ui_draw_button(r, (SDL_Rect){20+148*i,58,138,40}, s->font, s->scale,
                &s->style.theme, ball_ui_menu_state(&s->controls, i+1), labels[i], 0, 0))
            return 0;
    }
    return 1;
}
