#ifndef BALL_BOUNCE_SIM_RENDERER_BACKEND_H
#define BALL_BOUNCE_SIM_RENDERER_BACKEND_H

#include <SDL2/SDL.h>
#include <stdint.h>

typedef enum BallBounceSimRendererBackendKind {
    BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL = 0,
    BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN = 1
} BallBounceSimRendererBackendKind;

typedef enum BallBounceSimRendererBackendPreference {
    BALL_BOUNCE_SIM_RENDERER_PREFER_SDL = 0,
    BALL_BOUNCE_SIM_RENDERER_PREFER_VULKAN = 1
} BallBounceSimRendererBackendPreference;

typedef struct BallBounceSimRendererBackend BallBounceSimRendererBackend;

uint32_t ball_bounce_sim_renderer_backend_window_flags(void);
uint32_t ball_bounce_sim_renderer_backend_window_flags_for_preference(
    BallBounceSimRendererBackendPreference preference);
BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create(
    SDL_Window *window);
BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create_with_preference(
    SDL_Window *window,
    BallBounceSimRendererBackendPreference preference);
BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create_sdl_fallback(
    SDL_Window *window);
void ball_bounce_sim_renderer_backend_destroy(
    BallBounceSimRendererBackend *backend);
BallBounceSimRendererBackendKind ball_bounce_sim_renderer_backend_kind(
    const BallBounceSimRendererBackend *backend);
SDL_Renderer *ball_bounce_sim_renderer_backend_canvas(
    BallBounceSimRendererBackend *backend);
int ball_bounce_sim_renderer_backend_canvas_resize_needed(
    const BallBounceSimRendererBackend *backend);
int ball_bounce_sim_renderer_backend_resize_canvas(
    BallBounceSimRendererBackend *backend);
int ball_bounce_sim_renderer_backend_present(
    BallBounceSimRendererBackend *backend);
int ball_bounce_sim_renderer_backend_request_capture(
    BallBounceSimRendererBackend *backend,
    const char *output_path);
int ball_bounce_sim_renderer_backend_drawable_metrics(
    const BallBounceSimRendererBackend *backend,
    int *out_logical_width,
    int *out_logical_height,
    int *out_drawable_width,
    int *out_drawable_height,
    double *out_scale);
int ball_bounce_sim_renderer_backend_verify_runtime(
    const BallBounceSimRendererBackend *backend,
    const char *stage,
    int require_validation);

/* Successful compatibility uploads; native-only scene/UI frames leave this unchanged. */
unsigned long ball_bounce_sim_renderer_backend_canvas_upload_count(
    const BallBounceSimRendererBackend *backend);

#endif
