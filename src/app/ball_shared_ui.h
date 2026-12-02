#ifndef BALL_SHARED_UI_H
#define BALL_SHARED_UI_H
#include "app/app_simulation_menu_layout.h"
#include "kit_ui_sdl.h"
#include "kit_ui_surface.h"
#include "kit_ui_text_presentation.h"
#include <SDL2/SDL_ttf.h>

typedef struct BallMenuControls {
    KitUiSurface surface;
    KitUiTextEdit search;
    uint64_t row_keys[KIT_UI_INTERACTION_CONTROL_MAX];
    size_t row_indices[KIT_UI_INTERACTION_CONTROL_MAX];
    size_t row_count;
    int scroll_dragging, scroll_grab;
} BallMenuControls;
/* Modes: keys 1..3; secondary: 4; Run: 5; search: 6. Rows use domain 2
 * stable semantic keys. Application policy remains outside shared interaction. */
int ball_ui_menu_sync(BallMenuControls *, const SimulationMenuLayout *, int enabled);
int ball_ui_menu_scroll(BallMenuControls *, SimulationMenuState *, SDL_Rect, int content_height,
                        const SDL_Event *);
int ball_ui_menu_event(BallMenuControls *, const SDL_Event *, int *claimed);
KitUiButtonState ball_ui_menu_state(const BallMenuControls *, uint64_t key);
int ball_ui_draw_button(SDL_Renderer *, SDL_Rect, TTF_Font *, float backing_scale,
                        const CoreThemePreset *, KitUiButtonState, const char *, int primary,
                        int pill);
KitUiTextPresentationColors ball_ui_text_colors(const CoreThemePreset *);
int ball_ui_draw_text_view(SDL_Renderer *, const KitUiTextPresentation *,
                           const KitUiTextPresentationColors *,
                           CoreResult (*)(void *, KitRenderVec2, const char *), void *);
#endif
