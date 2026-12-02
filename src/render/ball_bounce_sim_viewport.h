#ifndef BALL_BOUNCE_SIM_VIEWPORT_H
#define BALL_BOUNCE_SIM_VIEWPORT_H

#include <stdbool.h>
#include <SDL2/SDL.h>

typedef struct BallBounceSimViewportFit {
    SDL_Rect room;
    double pixels_per_meter;
} BallBounceSimViewportFit;

bool ball_bounce_sim_viewport_fit(
    int viewport_width_px,
    int viewport_height_px,
    int preferred_margin_px,
    double world_width_m,
    double world_height_m,
    BallBounceSimViewportFit* out_fit);

#endif
