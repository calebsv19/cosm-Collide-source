#ifndef BALL_BOUNCE_SIM_RENDER3D_CCD_COMPARE_H
#define BALL_BOUNCE_SIM_RENDER3D_CCD_COMPARE_H

#include <SDL2/SDL.h>

#include "physics/rigid3d/rigid_convex_ccd_visual_compare_3d.h"

enum {
    BALL_RENDER3D_CCD_COMPARE_WINDOW_WIDTH = 1080,
    BALL_RENDER3D_CCD_COMPARE_WINDOW_HEIGHT = 720
};

void ball_bounce_sim_render3d_submit_ccd_compare(
    SDL_Renderer* renderer,
    const BallRigid3DCcdVisualCompareState* state);
void ball_bounce_sim_render3d_draw_ccd_compare(
    SDL_Renderer* renderer,
    const BallRigid3DCcdVisualCompareState* state);

#endif
