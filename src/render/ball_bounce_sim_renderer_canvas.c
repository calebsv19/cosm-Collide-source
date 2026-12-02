#include "render/ball_bounce_sim_renderer_canvas.h"

#include <stdlib.h>

struct BallBounceSimRendererCanvas {
    SDL_Surface *surface;
    SDL_Renderer *renderer;
};

static int ball_bounce_sim_renderer_canvas_allocate(
    int width,
    int height,
    SDL_Surface **out_surface,
    SDL_Renderer **out_renderer) {
    SDL_Surface *surface;
    SDL_Renderer *renderer;
    if (width < 1 || height < 1 || !out_surface || !out_renderer) return 0;
    surface = SDL_CreateRGBSurfaceWithFormat(
        0, width, height, 32, SDL_PIXELFORMAT_ABGR8888);
    if (!surface) return 0;
    renderer = SDL_CreateSoftwareRenderer(surface);
    if (!renderer) {
        SDL_FreeSurface(surface);
        return 0;
    }
    if (SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND) != 0) {
        SDL_DestroyRenderer(renderer);
        SDL_FreeSurface(surface);
        return 0;
    }
    *out_surface = surface;
    *out_renderer = renderer;
    return 1;
}

BallBounceSimRendererCanvas *ball_bounce_sim_renderer_canvas_create(
    int width,
    int height) {
    BallBounceSimRendererCanvas *canvas = calloc(1u, sizeof(*canvas));
    if (!canvas) return NULL;
    if (!ball_bounce_sim_renderer_canvas_allocate(
            width, height, &canvas->surface, &canvas->renderer)) {
        free(canvas);
        return NULL;
    }
    return canvas;
}

void ball_bounce_sim_renderer_canvas_destroy(
    BallBounceSimRendererCanvas *canvas) {
    if (!canvas) return;
    if (canvas->renderer) SDL_DestroyRenderer(canvas->renderer);
    if (canvas->surface) SDL_FreeSurface(canvas->surface);
    free(canvas);
}

int ball_bounce_sim_renderer_canvas_resize(
    BallBounceSimRendererCanvas *canvas,
    int width,
    int height) {
    SDL_Surface *surface = NULL;
    SDL_Renderer *renderer = NULL;
    if (!canvas) return 0;
    if (canvas->surface && canvas->surface->w == width &&
        canvas->surface->h == height) return 1;
    if (!ball_bounce_sim_renderer_canvas_allocate(
            width, height, &surface, &renderer)) return 0;
    if (canvas->renderer) SDL_DestroyRenderer(canvas->renderer);
    if (canvas->surface) SDL_FreeSurface(canvas->surface);
    canvas->surface = surface;
    canvas->renderer = renderer;
    return 1;
}

SDL_Renderer *ball_bounce_sim_renderer_canvas_renderer(
    BallBounceSimRendererCanvas *canvas) {
    return canvas ? canvas->renderer : NULL;
}

SDL_Surface *ball_bounce_sim_renderer_canvas_surface(
    BallBounceSimRendererCanvas *canvas) {
    return canvas ? canvas->surface : NULL;
}

int ball_bounce_sim_renderer_canvas_dimensions(
    const BallBounceSimRendererCanvas *canvas,
    int *out_width,
    int *out_height) {
    if (!canvas || !canvas->surface || !out_width || !out_height) return 0;
    *out_width = canvas->surface->w;
    *out_height = canvas->surface->h;
    return 1;
}
