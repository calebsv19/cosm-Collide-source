#include "app/ball_shared_ui.h"
#include "kit_ui_interaction_sdl.h"
#include <math.h>

#include "render/ball_ui_painter.h"
int ball_ui_draw_button(SDL_Renderer *r, SDL_Rect rect, TTF_Font *font, float scale,
                        const CoreThemePreset *theme, KitUiButtonState state, const char *label,
                        int primary, int pill) {
    if (!r || !font || scale <= 0 || !theme || !label)
        return 0;
    KitUiButtonSpec spec;
    KitUiButtonStyle style;
    KitUiButtonAppearance appearance;
    kit_ui_button_spec_init(&spec, label);
    spec.state = state;
    spec.variant = primary ? KIT_UI_BUTTON_VARIANT_PRIMARY : KIT_UI_BUTTON_VARIANT_DEFAULT;
    if (!kit_ui_button_style_resolve_preset(theme, &spec, &style) ||
        !kit_ui_button_appearance_preset(pill ? KIT_UI_BUTTON_APPEARANCE_PILL
                                              : KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,
                                         &appearance))
        return 0;
    float radius = kit_ui_corner_radius_clamp(appearance.corner_radius, rect.w, rect.h);
    SDL_Color outline = {style.outline.r, style.outline.g, style.outline.b, style.outline.a};
    SDL_Color fill = {style.fill.r, style.fill.g, style.fill.b, style.fill.a};
    SDL_Color ink = {style.text.r, style.text.g, style.text.b, style.text.a};
    if (state.focused) {
        SDL_Rect ring = {rect.x - 2, rect.y - 2, rect.w + 4, rect.h + 4};
        if (!ball_ui_painter_rect(r, ring, outline, radius + 2))
            return 0;
    }
    if (!ball_ui_painter_rect(r, rect, outline, radius))
        return 0;
    int inset = (int)appearance.border_thickness;
    SDL_Rect inner = {rect.x + inset, rect.y + inset, rect.w - 2 * inset, rect.h - 2 * inset};
    if (!ball_ui_painter_rect(r, inner, fill, kit_ui_corner_radius_for_inset(radius, inset)))
        return 0;
    int w, h;
    if (TTF_SizeUTF8(font, label, &w, &h))
        return 0;
    w = (int)lroundf(w / scale);
    h = (int)lroundf(h / scale);
    SDL_Rect old;
    int clipped = SDL_RenderIsClipEnabled(r);
    SDL_RenderGetClipRect(r, &old);
    SDL_Rect clip = rect;
    if (clipped)
        SDL_IntersectRect(&old, &rect, &clip);
    ball_ui_painter_clip(r, &clip);
    int ok = ball_ui_painter_text(r, font, scale, rect.x + (rect.w - w) / 2,
                                  rect.y + (rect.h - h) / 2, rect.w, ink, label);
    ball_ui_painter_clip(r, clipped ? &old : NULL);
    return ok;
}
int ball_ui_menu_sync(BallMenuControls *u, const SimulationMenuLayout *l, int enabled) {
    kit_ui_surface_begin(&u->surface, 1);
    for (uint64_t key = 1; key <= 5; key++) {
        SDL_Rect r = key <= 3 ? l->mode[key - 1] : key == 4 ? l->secondary : l->run;
        KitRenderRect bounds = {(float)r.x, (float)r.y, (float)r.w, (float)r.h};
        if (kit_ui_surface_register(&u->surface, (KitUiSurfaceKey){1, key}, bounds, NULL,
                                    key <= 3 || enabled, NULL)
                .code != CORE_OK)
            return 0;
    }
    return kit_ui_surface_end(&u->surface).code == CORE_OK;
}
int ball_ui_menu_event(BallMenuControls *u, const SDL_Event *event, int *claimed) {
    *claimed = 0;

    KitUiInteractionEvent routed;
    KitUiInteractionResult result;
    if (!kit_ui_interaction_event_from_sdl(event, &routed))
        return 0;
    if (kit_ui_surface_route(&u->surface, &routed, &result).code != CORE_OK)
        return 0;
    *claimed = result.consumed;
    if (result.activated_id) {
        KitUiSurfaceKey key;
        if (kit_ui_surface_key(&u->surface, result.activated_id, &key) &&
            kit_ui_surface_take_activation(&u->surface, result.activated_id)) {
            if (key.domain == 1)
                return (int)key.value;
            for (size_t i = 0; i < u->row_count; i++)
                if (u->row_keys[i] == key.value)
                    return 100 + (int)u->row_indices[i];
        }
    }
    return 0;
}
KitUiButtonState ball_ui_menu_state(const BallMenuControls *u, uint64_t key) {
    KitUiButtonState state = {0};
    const KitUiSurface *s = &u->surface;
    for (uint32_t i = 0; i < s->count; i++) {
        if (s->keys[i].value != key)
            continue;
        const KitUiInteractionControl *c = &s->controls[i];
        state.disabled = !c->enabled;
        state.hovered =
            s->interaction.pointer_known &&
            kit_ui_point_in_rect(c->bounds, s->interaction.pointer_x, s->interaction.pointer_y);
        state.pressed = s->interaction.captured_id == c->id && state.hovered;
        state.focused = s->interaction.focused_id == c->id;
        break;
    }
    return state;
}

typedef struct BallTextViewPainter {
    SDL_Renderer *renderer;
    CoreResult (*text)(void *, KitRenderVec2, const char *);
    void *user;
} BallTextViewPainter;
static CoreResult view_rect(void *data, KitRenderRect b, KitRenderColor c) {
    BallTextViewPainter *p = data;
    SDL_Rect r = {(int)floorf(b.x), (int)floorf(b.y), (int)ceilf(b.x + b.width) - (int)floorf(b.x),
                  (int)ceilf(b.y + b.height) - (int)floorf(b.y)};
    return ball_ui_painter_rect(p->renderer, r, (SDL_Color){c.r, c.g, c.b, c.a}, 0)
               ? core_result_ok()
               : (CoreResult){CORE_ERR_IO, "UI text rectangle failed"};
}
static CoreResult view_text(void *data, KitRenderVec2 at, const char *value) {
    BallTextViewPainter *p = data;
    return p->text(p->user, at, value);
}
int ball_ui_draw_text_view(SDL_Renderer *r, const KitUiTextPresentation *v,
                           const KitUiTextPresentationColors *colors,
                           CoreResult (*paint)(void *, KitRenderVec2, const char *), void *user) {
    SDL_Rect old;
    int clipped = SDL_RenderIsClipEnabled(r);
    SDL_RenderGetClipRect(r, &old);
    KitRenderRect b = v->options.viewport;
    SDL_Rect clip = {(int)ceilf(b.x), (int)ceilf(b.y), (int)floorf(b.width), (int)floorf(b.height)};
    if (clipped)
        SDL_IntersectRect(&old, &clip, &clip);
    ball_ui_painter_clip(r, &clip);
    BallTextViewPainter p = {r, paint, user};
    KitUiTextPainter callbacks = {&p, view_rect, view_text};
    int ok = kit_ui_text_presentation_paint(v, colors, &callbacks).code == CORE_OK;
    ball_ui_painter_clip(r, clipped ? &old : NULL);
    return ok;
}

int ball_ui_menu_scroll(BallMenuControls *u, SimulationMenuState *s, SDL_Rect list,
                        int content_height, const SDL_Event *e) {
    if (e->type == SDL_WINDOWEVENT &&
        (e->window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
         e->window.event == SDL_WINDOWEVENT_HIDDEN || e->window.event == SDL_WINDOWEVENT_RESIZED ||
         e->window.event == SDL_WINDOWEVENT_SIZE_CHANGED)) {
        u->scroll_dragging = 0;
        return 0;
    }
    KitUiSdlScrollbarLayout bar;
    kit_ui_sdl_scrollbar_layout(&list, content_height, simulation_menu_scroll_offset(s), &bar);
    if (!bar.scrollable) {
        u->scroll_dragging = 0;
        return 0;
    }
    if (e->type == SDL_MOUSEBUTTONDOWN && e->button.button == SDL_BUTTON_LEFT &&
        kit_ui_point_in_rect((KitRenderRect){bar.track.x, bar.track.y, bar.track.w, bar.track.h},
                             e->button.x, e->button.y)) {
        u->scroll_dragging = 1;
        u->scroll_grab = e->button.y >= bar.thumb.y && e->button.y < bar.thumb.y + bar.thumb.h
                             ? e->button.y - bar.thumb.y
                             : bar.thumb.h / 2;
        KitUiInteractionEvent cancel = {0};
        cancel.type = KIT_UI_INTERACTION_CANCEL;
        KitUiInteractionResult ignored;
        kit_ui_surface_route(&u->surface, &cancel, &ignored);
    } else if (e->type == SDL_MOUSEBUTTONUP && e->button.button == SDL_BUTTON_LEFT &&
               u->scroll_dragging) {
        u->scroll_dragging = 0;
        return 1;
    } else if (e->type != SDL_MOUSEMOTION || !u->scroll_dragging)
        return 0;
    int y = e->type == SDL_MOUSEMOTION ? e->motion.y : e->button.y;
    int travel = bar.track.h - bar.thumb.h, maximum = content_height - list.h;
    float offset = travel > 0 ? (float)(y - bar.track.y - u->scroll_grab) * maximum / travel : 0;
    KitUiScrollResult result = kit_ui_eval_scroll((KitRenderRect){list.x, list.y, list.w, list.h},
                                                  offset, content_height, 0);
    simulation_menu_set_scroll_offset(s, (int)result.offset_y);
    return 1;
}

KitUiTextPresentationColors ball_ui_text_colors(const CoreThemePreset *theme) {
    CoreThemeColor accent = theme->colors[CORE_THEME_COLOR_ACCENT_PRIMARY];
    CoreThemeColor ink = theme->colors[CORE_THEME_COLOR_TEXT_PRIMARY];
    return (KitUiTextPresentationColors){
        {accent.r, accent.g, accent.b, 100},
        {ink.r, ink.g, ink.b, ink.a},
        {accent.r, accent.g, accent.b, accent.a}};
}
