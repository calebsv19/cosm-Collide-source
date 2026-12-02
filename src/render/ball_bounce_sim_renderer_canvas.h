#ifndef BALL_BOUNCE_SIM_RENDERER_CANVAS_H
#define BALL_BOUNCE_SIM_RENDERER_CANVAS_H

#include <SDL2/SDL.h>

typedef struct BallBounceSimRendererCanvas BallBounceSimRendererCanvas;

BallBounceSimRendererCanvas *ball_bounce_sim_renderer_canvas_create(int width, int height);
void ball_bounce_sim_renderer_canvas_destroy(BallBounceSimRendererCanvas *canvas);
int ball_bounce_sim_renderer_canvas_resize(BallBounceSimRendererCanvas *canvas,
                                           int width,
                                           int height);
SDL_Renderer *ball_bounce_sim_renderer_canvas_renderer(
    BallBounceSimRendererCanvas *canvas);
SDL_Surface *ball_bounce_sim_renderer_canvas_surface(
    BallBounceSimRendererCanvas *canvas);
int ball_bounce_sim_renderer_canvas_dimensions(
    const BallBounceSimRendererCanvas *canvas,
    int *out_width,
    int *out_height);

#endif
