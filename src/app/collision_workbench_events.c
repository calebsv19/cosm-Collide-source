#include "app/collision_workbench_ui.h"
#include "kit_ui_text_edit_sdl.h"
#include "kit_ui_window_sdl.h"
#include <string.h>
static bool inside(SDL_Rect r, int x, int y) {
    return x >= r.x && y >= r.y && x < r.x + r.w && y < r.y + r.h;
}
static const BallWorkbenchControl *hit(const BallWorkbenchLayout *l, int x,
                                       int y) {
    for (uint32_t i = 0; i < l->count; i++)
        if (inside(l->controls[i].rect, x, y))
            return &l->controls[i];
    return NULL;
}
static const BallWorkbenchControl *key(const BallWorkbenchLayout *l,
                                       uint64_t value) {
    for (uint32_t i = 0; i < l->count; i++)
        if (l->controls[i].key == value)
            return &l->controls[i];
    return NULL;
}
static void focus_text(BallWorkbench *w) {
    if (w->focus.active && w->focus.kind == KIT_UI_FOCUS_FIELD) {
        size_t cap;
        char *s = ball_workbench_field(w, w->focus.key.value, &cap);
        if (s &&
            kit_ui_text_bind(&w->text, s, cap, KIT_UI_TEXT_SINGLE_LINE).code ==
                CORE_OK)
            SDL_StartTextInput();
    } else {
        kit_ui_text_cancel_composition(&w->text);
        SDL_StopTextInput();
    }
}
void ball_workbench_ui_event(BallWorkbenchUi *u, BallWorkbench *w,
                             SDL_Window *window, const BallWorkbenchLayout *l,
                             const SDL_Event *event) {
    KitUiFocusItem items[BALL_WB_CONTROL_MAX];
    for (uint32_t i = 0; i < l->count; i++)
        items[i] = (KitUiFocusItem){{1, l->controls[i].key},
                                    l->controls[i].field ? KIT_UI_FOCUS_FIELD
                                                         : KIT_UI_FOCUS_BUTTON,
                                    l->controls[i].enabled};
    kit_ui_focus_order_sync(&w->focus, (uint32_t)w->modal + 1, items, l->count);
    if (event->type == SDL_WINDOWEVENT &&
        kit_ui_window_event_invalidates_sdl(event)) {
        w->captured = 0;
        kit_ui_text_cancel_composition(&w->text);
        if (event->window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
            event->window.event == SDL_WINDOWEVENT_HIDDEN ||
            event->window.event == SDL_WINDOWEVENT_MINIMIZED) {
            w->focus.active = 0;
            w->resume_after_cancel = false;
            SDL_StopTextInput();
            ball_collision_session_set_paused(w->session, true);
            ball_workbench_refresh(w);
        }
        return;
    }
    if (event->type == SDL_MOUSEMOTION || event->type == SDL_MOUSEBUTTONDOWN ||
        event->type == SDL_MOUSEBUTTONUP) {
        int x = event->type == SDL_MOUSEMOTION ? event->motion.x
                                               : event->button.x,
            y = event->type == SDL_MOUSEMOTION ? event->motion.y
                                               : event->button.y;
        KitUiWindowState metrics = {0};
        uint32_t changes;
        if (window &&
            kit_ui_window_refresh_sdl(&metrics, window, &changes).code ==
                CORE_OK)
            kit_ui_window_map_point_sdl(&metrics, l->width, l->height, x, y, &x,
                                        &y);
        const BallWorkbenchControl *c = hit(l, x, y);
        u->hovered = c ? c->key : 0;
        if (event->type == SDL_MOUSEMOTION) {
            if (w->captured >= 100 &&
                (event->motion.state & SDL_BUTTON_LMASK)) {
                const BallWorkbenchControl *captured = key(l, w->captured);
                if (captured)
                    ball_workbench_ui_focus_field(u, w, captured, x, y, true);
            }
            return;
        }
        if (event->button.button != SDL_BUTTON_LEFT)
            return;
        if (event->type == SDL_MOUSEBUTTONDOWN) {
            w->captured = 0;
            if (c && c->enabled) {
                w->captured = (uint32_t)c->key;
                if (c->field)
                    ball_workbench_ui_focus_field(
                        u, w, c, x, y, (SDL_GetModState() & KMOD_SHIFT) != 0);
                else
                    w->focus = (KitUiFocusOrder){{1, c->key},
                                                 KIT_UI_FOCUS_BUTTON,
                                                 (uint32_t)w->modal + 1,
                                                 1};
                focus_text(w);
            } else if (c) {
                const char *reason = ball_workbench_disabled_reason(
                    w, (BallWorkbenchCommand)c->key);
                ball_workbench_message(w, true, reason);
            } else {
                w->focus.active = 0;
                if (w->stl.open && !w->stl.pending && w->modal==BALL_WB_NO_MODAL && inside(l->scene,x,y))
                    w->captured = BALL_WB_STL_PICK_CAPTURE;
                focus_text(w);
            }
            return;
        }
        uint32_t captured = w->captured;
        w->captured = 0;
        if (c && c->enabled && !c->field && captured == c->key) {
            ball_workbench_command(w, (BallWorkbenchCommand)c->key);
            focus_text(w);
        } else if (!c && captured==BALL_WB_STL_PICK_CAPTURE && w->modal==BALL_WB_NO_MODAL) {
            ball_stl_view_pick(w,&l->scene,x,y);
        }
        return;
    }
    if (event->type == SDL_KEYDOWN && event->key.keysym.sym == SDLK_TAB) {
        if (!event->key.repeat) {
            kit_ui_text_cancel_composition(&w->text);
            kit_ui_focus_order_step(&w->focus, (uint32_t)w->modal + 1, items,
                                    l->count,
                                    (event->key.keysym.mod & KMOD_SHIFT) != 0);
            focus_text(w);
        }
        return;
    }
    if (w->focus.active && w->focus.kind == KIT_UI_FOCUS_FIELD) {
        KitUiTextEventResult r = kit_ui_text_event_sdl(&w->text, event);
        if (r.status.code != CORE_OK)
            ball_workbench_message(w, true, r.status.message);
        if (r.changed) {
            w->error_field = -1;
            const uint64_t key = w->focus.key.value;
            if (key==BALL_WB_STL_RADIUS || key==BALL_WB_STL_CLEARANCE)
                ball_stl_inspection_clear_result(&w->stl);
            if (key < BALL_WB_STL_PATH)
                ball_workbench_message(w,false,"Draft changed; active input is unchanged until Apply");
        }
        if ((r.cancel || r.submit) && w->stl.open && w->modal==BALL_WB_NO_MODAL) {
            w->focus.active = 0;
        } else if (r.cancel) {
            ball_workbench_command(w,BALL_WB_CANCEL);
        } else if (r.submit) {
            ball_workbench_command(w,BALL_WB_APPLY);
        }
        focus_text(w);
        if (event->type == SDL_KEYDOWN || r.consumed)
            return;
    }
    if (event->type != SDL_KEYDOWN || event->key.repeat)
        return;
    SDL_Keycode k = event->key.keysym.sym;
    Uint16 mods = event->key.keysym.mod;
    if (w->focus.active && w->focus.kind == KIT_UI_FOCUS_BUTTON &&
        (k == SDLK_RETURN || k == SDLK_KP_ENTER || k == SDLK_SPACE)) {
        const BallWorkbenchControl *c = key(l, w->focus.key.value);
        if (c && c->enabled)
            ball_workbench_command(w, (BallWorkbenchCommand)c->key);
        focus_text(w);
        return;
    }
    if (k == SDLK_ESCAPE) {
        ball_workbench_command(w, BALL_WB_BACK);
        focus_text(w);
        return;
    }
    if (w->modal != BALL_WB_NO_MODAL)
        return;
    if (kit_ui_window_fullscreen_key_sdl(window, event))
        return;
    BallWorkbenchCommand command = 0;
    if (w->stl.open && (k==SDLK_f || k==SDLK_BACKSPACE)) {
        ball_workbench_command(w,k==SDLK_f?BALL_WB_STL_LAYER:BALL_WB_STL_UNDO);
        return;
    }
    if (mods & (KMOD_GUI | KMOD_CTRL)) {
        if (k == SDLK_s)
            command = BALL_WB_SAVE;
        else if (k == SDLK_o)
            command = w->stl.open ? BALL_WB_STL_OPEN : BALL_WB_OPEN;
        else if (k == SDLK_q)
            command = BALL_WB_QUIT;
    } else
        switch (k) {
        case SDLK_SPACE:
            command = BALL_WB_PLAY;
            break;
        case SDLK_RIGHT:
            command = BALL_WB_STEP;
            break;
        case SDLK_r:
            command = BALL_WB_REPLAY;
            break;
        case SDLK_n:
            command = BALL_WB_NEXT_SEED;
            break;
        case SDLK_e:
            command = BALL_WB_EDIT;
            break;
        case SDLK_c:
            command = BALL_WB_CANCEL_JOB;
            break;
        case SDLK_f:
            command = BALL_WB_WIRE;
            break;
        default:
            break;
        }
    if (command) {
        ball_workbench_command(w, command);
        focus_text(w);
    }
}
