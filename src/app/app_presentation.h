#ifndef BALL_BOUNCE_SIM_APP_PRESENTATION_H
#define BALL_BOUNCE_SIM_APP_PRESENTATION_H

#include <SDL2/SDL.h>

#include "render/ball_bounce_sim_renderer_backend.h"

typedef enum BallBounceSimPresentationCoordinates {
    BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES = 0,
    BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES = 1
} BallBounceSimPresentationCoordinates;

typedef struct BallBounceSimAppPresentation {
    SDL_Window *window;
    BallBounceSimRendererBackend *backend;
    SDL_Renderer *canvas;
    BallBounceSimPresentationCoordinates coordinates;
    int logical_width;
    int logical_height;
    int drawable_width;
    int drawable_height;
    float backing_scale;
} BallBounceSimAppPresentation;

typedef enum BallBounceSimPresentationProofResult {
    BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED = 0,
    BALL_BOUNCE_SIM_PRESENTATION_PROOF_CONTINUE = 1,
    BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE = 2
} BallBounceSimPresentationProofResult;

uint32_t ball_bounce_sim_app_presentation_window_flags(void);
uint32_t ball_bounce_sim_app_presentation_sdl_fallback_window_flags(void);
int ball_bounce_sim_app_presentation_init(
    BallBounceSimAppPresentation *presentation,
    SDL_Window *window,
    BallBounceSimPresentationCoordinates coordinates);
int ball_bounce_sim_app_presentation_init_sdl_fallback(
    BallBounceSimAppPresentation *presentation,
    SDL_Window *window,
    BallBounceSimPresentationCoordinates coordinates);
void ball_bounce_sim_app_presentation_destroy(
    BallBounceSimAppPresentation *presentation);
int ball_bounce_sim_app_presentation_canvas_resize_needed(
    const BallBounceSimAppPresentation *presentation);
int ball_bounce_sim_app_presentation_sync(
    BallBounceSimAppPresentation *presentation);
SDL_Renderer *ball_bounce_sim_app_presentation_canvas(
    BallBounceSimAppPresentation *presentation);
float ball_bounce_sim_app_presentation_backing_scale(
    const BallBounceSimAppPresentation *presentation);
int ball_bounce_sim_app_presentation_present(
    BallBounceSimAppPresentation *presentation);
int ball_bounce_sim_app_presentation_request_capture(
    BallBounceSimAppPresentation *presentation,
    const char *output_path);
int ball_bounce_sim_app_presentation_verify_vulkan(
    const BallBounceSimAppPresentation *presentation,
    const char *stage);
BallBounceSimRendererBackendKind ball_bounce_sim_app_presentation_backend_kind(
    const BallBounceSimAppPresentation *presentation);
int ball_bounce_sim_app_presentation_proof_enabled(void);
BallBounceSimPresentationProofResult
ball_bounce_sim_app_presentation_present_profile_proof(
    BallBounceSimAppPresentation *presentation,
    const char *family,
    const char *profile,
    unsigned *stage);

#endif
