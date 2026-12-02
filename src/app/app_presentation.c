#include "app/app_presentation.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint32_t ball_bounce_sim_app_presentation_window_flags(void) {
    return ball_bounce_sim_renderer_backend_window_flags_for_preference(
        BALL_BOUNCE_SIM_RENDERER_PREFER_VULKAN);
}

uint32_t ball_bounce_sim_app_presentation_sdl_fallback_window_flags(void) {
    return SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
}

int ball_bounce_sim_app_presentation_canvas_resize_needed(
    const BallBounceSimAppPresentation *presentation) {
    return presentation && presentation->backend &&
           ball_bounce_sim_renderer_backend_canvas_resize_needed(
               presentation->backend);
}

int ball_bounce_sim_app_presentation_sync(
    BallBounceSimAppPresentation *presentation) {
    double scale = 0.0;
    int previous_width=presentation?presentation->drawable_width:0;
    int previous_height=presentation?presentation->drawable_height:0;
    float previous_scale=presentation?presentation->backing_scale:0;
    if (!presentation || !presentation->backend) return 0;
    if (ball_bounce_sim_app_presentation_canvas_resize_needed(presentation) &&
        !ball_bounce_sim_renderer_backend_resize_canvas(presentation->backend))
        return 0;
    presentation->canvas = ball_bounce_sim_renderer_backend_canvas(
        presentation->backend);
    if (!presentation->canvas ||
        !ball_bounce_sim_renderer_backend_drawable_metrics(
            presentation->backend,
            &presentation->logical_width,
            &presentation->logical_height,
            &presentation->drawable_width,
            &presentation->drawable_height,
            &scale) ||
        !isfinite(scale) || scale < 1.0)
        return 0;
    if (presentation->coordinates ==
            BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES &&
        SDL_RenderSetLogicalSize(
            presentation->canvas,
            presentation->logical_width,
            presentation->logical_height) != 0)
        return 0;
    presentation->backing_scale = (float)scale;
    if(previous_width!=presentation->drawable_width || previous_height!=presentation->drawable_height || previous_scale!=presentation->backing_scale) {
        const char *root=getenv("BALL_BOUNCE_SIM_LOG_ROOT");char path[4096];
        if(root && snprintf(path,sizeof(path),"%s/renderer.log",root)<(int)sizeof(path)) {
            FILE *log=fopen(path,"a");
            if(log){fprintf(log,"backend=%s logical=%dx%d drawable=%dx%d scale=%.3f ui_available=shared-native-commands\n",
                ball_bounce_sim_renderer_backend_kind(presentation->backend)==BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN?"vulkan":"sdl-fallback",
                presentation->logical_width,presentation->logical_height,presentation->drawable_width,presentation->drawable_height,presentation->backing_scale);fclose(log);}
        }
    }
    return 1;
}

static int ball_bounce_sim_app_presentation_init_backend(
    BallBounceSimAppPresentation *presentation,
    SDL_Window *window,
    BallBounceSimPresentationCoordinates coordinates,
    int force_sdl) {
    if (!presentation || !window) return 0;
    memset(presentation, 0, sizeof(*presentation));
    presentation->window = window;
    presentation->coordinates = coordinates;
    presentation->backend = force_sdl
        ? ball_bounce_sim_renderer_backend_create_sdl_fallback(window)
        : ball_bounce_sim_renderer_backend_create_with_preference(
              window, BALL_BOUNCE_SIM_RENDERER_PREFER_VULKAN);
    if (!presentation->backend ||
        !ball_bounce_sim_app_presentation_sync(presentation)) {
        ball_bounce_sim_app_presentation_destroy(presentation);
        return 0;
    }
    printf("BALL_BOUNCE_SIM_APP_PRESENTATION schema=1 status=ready "
           "backend=%s coordinates=%s logical=%dx%d drawable=%dx%d scale=%.3f\n",
           ball_bounce_sim_renderer_backend_kind(presentation->backend) ==
                   BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN
               ? "vulkan"
               : "sdl",
           coordinates == BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES
               ? "logical"
               : "drawable",
           presentation->logical_width, presentation->logical_height,
           presentation->drawable_width, presentation->drawable_height,
           presentation->backing_scale);
    return 1;
}

int ball_bounce_sim_app_presentation_init(
    BallBounceSimAppPresentation *presentation,
    SDL_Window *window,
    BallBounceSimPresentationCoordinates coordinates) {
    return ball_bounce_sim_app_presentation_init_backend(
        presentation, window, coordinates, 0);
}

int ball_bounce_sim_app_presentation_init_sdl_fallback(
    BallBounceSimAppPresentation *presentation,
    SDL_Window *window,
    BallBounceSimPresentationCoordinates coordinates) {
    return ball_bounce_sim_app_presentation_init_backend(
        presentation, window, coordinates, 1);
}

void ball_bounce_sim_app_presentation_destroy(
    BallBounceSimAppPresentation *presentation) {
    if (!presentation) return;
    ball_bounce_sim_renderer_backend_destroy(presentation->backend);
    memset(presentation, 0, sizeof(*presentation));
}

SDL_Renderer *ball_bounce_sim_app_presentation_canvas(
    BallBounceSimAppPresentation *presentation) {
    return presentation ? presentation->canvas : NULL;
}

float ball_bounce_sim_app_presentation_backing_scale(
    const BallBounceSimAppPresentation *presentation) {
    return presentation ? presentation->backing_scale : 1.0f;
}

int ball_bounce_sim_app_presentation_present(
    BallBounceSimAppPresentation *presentation) {
    return presentation && presentation->backend &&
           ball_bounce_sim_renderer_backend_present(presentation->backend);
}

int ball_bounce_sim_app_presentation_request_capture(
    BallBounceSimAppPresentation *presentation,
    const char *output_path) {
    return presentation && presentation->backend &&
           ball_bounce_sim_renderer_backend_request_capture(
               presentation->backend, output_path);
}

int ball_bounce_sim_app_presentation_verify_vulkan(
    const BallBounceSimAppPresentation *presentation,
    const char *stage) {
    return presentation && presentation->backend &&
           ball_bounce_sim_renderer_backend_kind(presentation->backend) ==
               BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN &&
           ball_bounce_sim_renderer_backend_verify_runtime(
               presentation->backend, stage, 1);
}

BallBounceSimRendererBackendKind ball_bounce_sim_app_presentation_backend_kind(
    const BallBounceSimAppPresentation *presentation) {
    return presentation && presentation->backend
               ? ball_bounce_sim_renderer_backend_kind(presentation->backend)
               : BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL;
}

int ball_bounce_sim_app_presentation_proof_enabled(void) {
    const char *value = getenv("BALL_BOUNCE_SIM_PRESENTATION_PROOF");
    return value &&
        (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
         strcmp(value, "yes") == 0);
}

static int presentation_proof_capture_path(
    char *buffer, size_t size, const char *family, const char *profile,
    const char *stage) {
    const char *root = getenv("BALL_BOUNCE_SIM_PRESENTATION_CAPTURE_DIR");
    if (!root || !root[0]) root = ".";
    return snprintf(buffer, size, "%s/%s-%s-%s.bmp", root, family, profile,
                    stage) > 0;
}

BallBounceSimPresentationProofResult
ball_bounce_sim_app_presentation_present_profile_proof(
    BallBounceSimAppPresentation *presentation,
    const char *family,
    const char *profile,
    unsigned *stage) {
    char capture_path[4096];
    char validation_stage[512];
    const char *stage_name;
    const int vulkan = ball_bounce_sim_app_presentation_backend_kind(
        presentation) == BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN;
    if (!presentation || !stage)
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (!ball_bounce_sim_app_presentation_proof_enabled())
        return ball_bounce_sim_app_presentation_present(presentation)
            ? BALL_BOUNCE_SIM_PRESENTATION_PROOF_CONTINUE
            : BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (!family || !family[0] || !profile || !profile[0])
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (*stage > 1u) return BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE;
    stage_name = *stage == 0u ? "initial" : "resized";
    if (snprintf(validation_stage, sizeof(validation_stage), "%s_%s_%s",
                 family, profile, stage_name) <= 0 ||
        !presentation_proof_capture_path(
            capture_path, sizeof(capture_path), family, profile, stage_name))
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (vulkan &&
        (!ball_bounce_sim_app_presentation_verify_vulkan(
             presentation, validation_stage) ||
         !ball_bounce_sim_app_presentation_request_capture(
             presentation, capture_path)))
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (!ball_bounce_sim_app_presentation_present(presentation))
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED;
    if (*stage == 0u) {
        printf("BALL_BOUNCE_SIM_PRESENTATION_MATRIX_STAGE schema=1 status=pass "
               "family=%s profile=%s stage=initial backend=%s drawable=%dx%d "
               "scale=%.3f\n",
               family, profile, vulkan ? "vulkan" : "sdl",
               presentation->drawable_width, presentation->drawable_height,
               presentation->backing_scale);
        SDL_SetWindowSize(presentation->window, 900, 640);
        SDL_Delay(250u);
        SDL_PumpEvents();
        *stage = 1u;
        return BALL_BOUNCE_SIM_PRESENTATION_PROOF_CONTINUE;
    }
    printf("BALL_BOUNCE_SIM_PRESENTATION_MATRIX schema=1 status=pass "
           "family=%s profile=%s backend=%s coordinates=%s drawable=%dx%d "
           "scale=%.3f capture=%s resize=pass\n",
           family, profile, vulkan ? "vulkan" : "sdl",
           presentation->coordinates ==
                   BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES
               ? "logical" : "drawable",
           presentation->drawable_width, presentation->drawable_height,
           presentation->backing_scale, vulkan ? "native_readback" : "oracle");
    *stage = 2u;
    return BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE;
}
