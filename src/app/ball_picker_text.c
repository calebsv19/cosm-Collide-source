#include "app/ball_picker_text.h"
#include "app/app_simulation_menu_search.h"
#include "kit_ui_native_text_sdl.h"
#include "kit_ui_text_edit_sdl.h"
#include "render/ball_ui_painter.h"
#include <math.h>
typedef struct PickerText {
    SDL_Renderer *r;
    TTF_Font *font;
    float scale;
    SDL_Color color;
} PickerText;
static SDL_Color color(const SimulationMenuStyle *s, SimulationMenuColorRole role) {
    SimulationMenuColor c = simulation_menu_style_color(s, role);
    return (SDL_Color){c.r, c.g, c.b, c.a};
}
static CoreResult measure(void *data, const char *s, float *width) {
    PickerText *p = data;
    int w, h;
    if (TTF_SizeUTF8(p->font, s, &w, &h))
        return (CoreResult){CORE_ERR_IO, "picker text measure"};
    *width = w / p->scale;
    return core_result_ok();
}
static CoreResult paint(void *data, KitRenderVec2 at, const char *s) {
    PickerText *p = data;
    return ball_ui_painter_text(p->r, p->font, p->scale, (int)at.x, (int)at.y, 4096, p->color, s)
               ? core_result_ok()
               : (CoreResult){CORE_ERR_IO, "picker text paint"};
}
static int bind(BallMenuControls *u, SimulationMenuState *s) {
    return kit_ui_text_bind(&u->search, simulation_menu_query_mutable(s), sizeof(s->query[0]),
                            KIT_UI_TEXT_SINGLE_LINE)
               .code == CORE_OK;
}
static int view(BallMenuControls *u, SimulationMenuState *s, SDL_Rect rect, PickerText *p,
                KitUiTextPresentation *out) {
    KitUiTextPresentationOptions options = {{rect.x + 12, rect.y + 8, rect.w - 24, rect.h - 16},
                                            TTF_FontHeight(p->font) / p->scale,
                                            1,
                                            0,
                                            0,
                                            s->search_focused,
                                            1};
    return bind(u, s) &&
           kit_ui_text_presentation_build(out, &u->search, &options, measure, p).code == CORE_OK;
}
int ball_picker_text_event(BallMenuControls *u, SimulationMenuState *s, const SDL_Event *event) {
    if (!s->search_focused || !bind(u, s))
        return 0;
    KitUiTextEventResult result = kit_ui_text_event_sdl(&u->search, event);
    if (result.changed) {
        simulation_menu_set_selected(s, 0);
        simulation_menu_set_scroll_offset(s, 0);
    }
    return result.consumed && !result.submit && !result.cancel;
}
void ball_picker_text_hit(BallMenuControls *u, SimulationMenuState *s, TTF_Font *f, float scale,
                          SDL_Rect rect, int x, int y, int extend) {
    PickerText p = {NULL, f, scale, {0}};
    KitUiTextPresentation v;
    size_t at;
    if (view(u, s, rect, &p, &v) &&
        kit_ui_text_presentation_hit(&v, x, y, measure, &p, &at).code == CORE_OK)
        kit_ui_text_position(&u->search, at, extend ? u->search.anchor : at);
}
void ball_picker_text_draw(BallMenuControls *u, SimulationMenuState *s, SDL_Window *window,
                           SDL_Renderer *r, TTF_Font *f, float scale,
                           const SimulationMenuStyle *style, SDL_Rect rect) {
    SDL_Color edge = color(style, s->search_focused ? SIMULATION_MENU_COLOR_ACCENT
                                                    : SIMULATION_MENU_COLOR_BORDER);
    ball_ui_painter_rect(r, rect, edge, 7);
    SDL_Rect inside = {rect.x + 1, rect.y + 1, rect.w - 2, rect.h - 2};
    ball_ui_painter_rect(r, inside, color(style, SIMULATION_MENU_COLOR_PANEL), 6);
    PickerText p = {r, f, scale, color(style, SIMULATION_MENU_COLOR_TEXT_PRIMARY)};
    KitUiTextPresentation v;
    if (!view(u, s, rect, &p, &v))
        return;
    if (!simulation_menu_query(s)[0] && !s->search_focused) {
        p.color = color(style, SIMULATION_MENU_COLOR_TEXT_MUTED);
        ball_ui_painter_text(r, f, scale, rect.x + 12, rect.y + 8, rect.w - 24, p.color,
                             s->section == SIMULATION_MENU_SCENES ? "Search scenes"
                                                                  : "Search presets");
    } else {
        KitUiTextPresentationColors colors = ball_ui_text_colors(&style->theme);
        ball_ui_draw_text_view(r, &v, &colors, paint, &p);
    }
    if (s->search_focused) {
        int w, h;
        SDL_GetWindowSize(window, &w, &h);
        kit_ui_native_text_rect_sdl(window, &v, w, h, NULL);
    }
}
