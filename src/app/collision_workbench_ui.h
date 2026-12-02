#ifndef BALL_COLLISION_WORKBENCH_UI_H
#define BALL_COLLISION_WORKBENCH_UI_H
#include "app/app_simulation_menu_style.h"
#include "app/collision_workbench.h"
#include "kit_ui_text_presentation.h"
#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>
enum {
    BALL_WB_CONTROL_MAX = 40,
    BALL_WB_MIN_WIDTH = 1040,
    BALL_WB_MIN_HEIGHT = 740
};
typedef struct BallWorkbenchControl {
    uint64_t key;
    SDL_Rect rect;
    const char *label;
    bool field, enabled;
} BallWorkbenchControl;
typedef struct BallWorkbenchLayout {
    int width, height;
    SDL_Rect scene, panel, dialog;
    BallWorkbenchControl controls[BALL_WB_CONTROL_MAX];
    uint32_t count;
} BallWorkbenchLayout;
typedef struct BallWorkbenchUi {
    SimulationMenuStyle style;
    TTF_Font *body, *small, *heading;
    float scale;
    uint64_t hovered;
    KitUiTextPresentation text_view;
} BallWorkbenchUi;
void ball_workbench_layout(const BallWorkbench *, int width, int height,
                           BallWorkbenchLayout *);
bool ball_workbench_ui_init(BallWorkbenchUi *, float scale);
void ball_workbench_ui_destroy(BallWorkbenchUi *);
bool ball_workbench_ui_draw(BallWorkbenchUi *, BallWorkbench *, SDL_Renderer *,
                            SDL_Window *, const BallWorkbenchLayout *);
CoreResult ball_workbench_ui_measure(void *, const char *, float *);
void ball_workbench_ui_focus_field(BallWorkbenchUi *, BallWorkbench *,
                                   const BallWorkbenchControl *, int, int,
                                   bool);
void ball_workbench_ui_event(BallWorkbenchUi *, BallWorkbench *, SDL_Window *,
                             const BallWorkbenchLayout *, const SDL_Event *);
extern const SDL_Color ball_stl_source_color, ball_stl_collider_color, ball_stl_witness_color;
bool ball_stl_view_pick(BallWorkbench *, const SDL_Rect *, int, int);
void ball_stl_view_draw(SDL_Renderer *, SDL_Rect, const BallStlInspection *);
#endif
