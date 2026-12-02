#ifndef BALL_CONTROL_STRIP_H
#define BALL_CONTROL_STRIP_H
#include "app/ball_shared_ui.h"
#include "app/app_simulation_menu_style.h"
typedef struct BallControlStrip {
    BallMenuControls controls;
    SimulationMenuStyle style;
    TTF_Font *font;
    float scale;
} BallControlStrip;
int ball_control_strip_init(BallControlStrip *);
void ball_control_strip_destroy(BallControlStrip *);
int ball_control_strip_sync(BallControlStrip *, float scale, int enabled);
/* Returns zero or the 1-based command index, once on matching release. */
int ball_control_strip_event(BallControlStrip *, const SDL_Event *, int *claimed);
void ball_control_strip_text(BallControlStrip *, SDL_Renderer *, int x, int y, const char *);
int ball_control_strip_draw(BallControlStrip *, SDL_Renderer *, const char *const labels[5]);
#endif
