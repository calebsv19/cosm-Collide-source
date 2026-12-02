#include "runtime/ball_bounce_sim_vulkan_rollout.h"

#include "render/ball_bounce_sim_renderer_backend.h"

#include <SDL2/SDL.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static const char *ball_bounce_sim_rollout_path(
    const char *name,
    const char *fallback) {
    const char *value = getenv(name);
    return value && value[0] ? value : fallback;
}

static double ball_bounce_sim_rollout_minimum_scale(void) {
    const char *value = getenv("BALL_BOUNCE_SIM_VULKAN_ROLLOUT_MIN_SCALE");
    char *end = NULL;
    double parsed;
    if (!value || !value[0]) return 1.0;
    parsed = strtod(value, &end);
    if (!end || end == value || *end || !isfinite(parsed) ||
        parsed < 1.0 || parsed > 4.0)
        return 1.0;
    return parsed;
}

static int ball_bounce_sim_rollout_metrics(
    BallBounceSimRendererBackend *backend,
    int *out_width,
    int *out_height,
    double *out_scale) {
    int logical_width;
    int logical_height;
    if (!ball_bounce_sim_renderer_backend_drawable_metrics(
            backend, &logical_width, &logical_height,
            out_width, out_height, out_scale))
        return 0;
    return *out_scale >= ball_bounce_sim_rollout_minimum_scale();
}

static int ball_bounce_sim_rollout_render(
    BallBounceSimRendererBackend *backend,
    const char *capture_path) {
    SDL_Renderer *canvas = ball_bounce_sim_renderer_backend_canvas(backend);
    SDL_Rect left;
    SDL_Rect right;
    SDL_Rect center;
    int width;
    int height;
    if (!canvas || SDL_GetRendererOutputSize(canvas, &width, &height) != 0 ||
        width < 64 || height < 64)
        return 0;
    if (capture_path &&
        !ball_bounce_sim_renderer_backend_request_capture(backend, capture_path))
        return 0;
    left = (SDL_Rect){width / 16, height / 8, width * 5 / 12, height * 3 / 4};
    right = (SDL_Rect){width * 13 / 24, height / 8,
                       width * 19 / 48, height * 3 / 4};
    center = (SDL_Rect){width * 3 / 8, height * 5 / 16,
                        width / 4, height * 3 / 8};
    if (SDL_SetRenderDrawColor(canvas, 10u, 15u, 27u, 255u) != 0 ||
        SDL_RenderClear(canvas) != 0 ||
        SDL_SetRenderDrawColor(canvas, 29u, 86u, 107u, 255u) != 0 ||
        SDL_RenderFillRect(canvas, &left) != 0 ||
        SDL_SetRenderDrawColor(canvas, 103u, 48u, 96u, 255u) != 0 ||
        SDL_RenderFillRect(canvas, &right) != 0 ||
        SDL_SetRenderDrawColor(canvas, 224u, 181u, 63u, 255u) != 0 ||
        SDL_RenderFillRect(canvas, &center) != 0 ||
        SDL_SetRenderDrawColor(canvas, 238u, 239u, 244u, 255u) != 0 ||
        SDL_RenderDrawRect(canvas, &left) != 0 ||
        SDL_RenderDrawRect(canvas, &right) != 0 ||
        SDL_RenderDrawLine(canvas, left.x, left.y + left.h,
                           right.x + right.w, right.y) != 0)
        return 0;
    return ball_bounce_sim_renderer_backend_present(backend);
}

int ball_bounce_sim_vulkan_rollout_self_test(void) {
    const char *initial_capture = ball_bounce_sim_rollout_path(
        "BALL_BOUNCE_SIM_VULKAN_ROLLOUT_INITIAL_CAPTURE",
        "ball-bounce-initial.bmp");
    const char *resized_capture = ball_bounce_sim_rollout_path(
        "BALL_BOUNCE_SIM_VULKAN_ROLLOUT_RESIZED_CAPTURE",
        "ball-bounce-resized.bmp");
    SDL_Window *window = NULL;
    BallBounceSimRendererBackend *backend = NULL;
    int initial_width = 0;
    int initial_height = 0;
    int resized_width = 0;
    int resized_height = 0;
    int restart_width = 0;
    int restart_height = 0;
    double initial_scale = 0.0;
    double resized_scale = 0.0;
    double restart_scale = 0.0;
    const char *failure_stage = "sdl_init";
    int result = 1;

    SDL_SetMainReady();
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        fprintf(stderr, "ball_bounce_sim: Vulkan rollout SDL init failed: %s\n",
                SDL_GetError());
        return 1;
    }
    failure_stage = "window";
    window = SDL_CreateWindow(
        "Ball Bounce Vulkan Rollout Proof", SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED, 800, 500,
        ball_bounce_sim_renderer_backend_window_flags() | SDL_WINDOW_SHOWN);
    if (!window) goto cleanup;
    failure_stage = "startup";
    backend = ball_bounce_sim_renderer_backend_create(window);
    if (!backend ||
        ball_bounce_sim_renderer_backend_kind(backend) !=
            BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN ||
        !ball_bounce_sim_renderer_backend_verify_runtime(
            backend, "startup", 1) ||
        !ball_bounce_sim_rollout_metrics(
            backend, &initial_width, &initial_height, &initial_scale) ||
        !ball_bounce_sim_rollout_render(backend, initial_capture))
        goto cleanup;

    failure_stage = "resize";
    SDL_SetWindowSize(window, 1000, 650);
    SDL_Delay(250u);
    SDL_PumpEvents();
    if (!ball_bounce_sim_renderer_backend_canvas_resize_needed(backend) ||
        !ball_bounce_sim_renderer_backend_resize_canvas(backend) ||
        !ball_bounce_sim_rollout_metrics(
            backend, &resized_width, &resized_height, &resized_scale) ||
        (initial_width == resized_width && initial_height == resized_height) ||
        !ball_bounce_sim_rollout_render(backend, resized_capture) ||
        !ball_bounce_sim_renderer_backend_verify_runtime(
            backend, "resized", 1))
        goto cleanup;

    failure_stage = "restart";
    ball_bounce_sim_renderer_backend_destroy(backend);
    backend = NULL;
    SDL_DestroyWindow(window);
    window = SDL_CreateWindow(
        "Ball Bounce Vulkan Restart Proof", SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED, 800, 500,
        ball_bounce_sim_renderer_backend_window_flags() | SDL_WINDOW_SHOWN);
    if (!window) goto cleanup;
    backend = ball_bounce_sim_renderer_backend_create(window);
    if (!backend ||
        ball_bounce_sim_renderer_backend_kind(backend) !=
            BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN ||
        !ball_bounce_sim_rollout_metrics(
            backend, &restart_width, &restart_height, &restart_scale) ||
        !ball_bounce_sim_rollout_render(backend, NULL) ||
        !ball_bounce_sim_renderer_backend_verify_runtime(
            backend, "restart", 1))
        goto cleanup;

    failure_stage = "sdl_oracle";
    ball_bounce_sim_renderer_backend_destroy(backend);
    backend = NULL;
    SDL_DestroyWindow(window);
    window = NULL;
    unsetenv("BALL_BOUNCE_SIM_REQUIRE_VULKAN");
    unsetenv("BALL_BOUNCE_SIM_REQUIRE_VK_VALIDATION");
    if (setenv("BALL_BOUNCE_SIM_RENDER_BACKEND", "sdl", 1) != 0)
        goto cleanup;
    window = SDL_CreateWindow(
        "Ball Bounce SDL Oracle Proof", SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED, 400, 260,
        ball_bounce_sim_renderer_backend_window_flags() | SDL_WINDOW_HIDDEN);
    if (!window) goto cleanup;
    backend = ball_bounce_sim_renderer_backend_create(window);
    if (!backend ||
        ball_bounce_sim_renderer_backend_kind(backend) !=
            BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL ||
        !ball_bounce_sim_rollout_render(backend, NULL))
        goto cleanup;

    printf("BALL_BOUNCE_SIM_VULKAN_ROLLOUT schema=1 status=pass "
           "compatibility_canvas=sdl filter=nearest runtime=shared "
           "resize=recreated capture=native restart=pass sdl_oracle=pass "
           "initial=%dx%d resized=%dx%d restart=%dx%d "
           "initial_scale=%.3f resized_scale=%.3f restart_scale=%.3f "
           "initial_capture=%s resized_capture=%s\n",
           initial_width, initial_height, resized_width, resized_height,
           restart_width, restart_height, initial_scale, resized_scale,
           restart_scale, initial_capture, resized_capture);
    result = 0;

cleanup:
    if (result != 0)
        fprintf(stderr,
                "BALL_BOUNCE_SIM_VULKAN_ROLLOUT schema=1 status=fail "
                "stage=%s sdl_error=%s\n",
                failure_stage, SDL_GetError());
    ball_bounce_sim_renderer_backend_destroy(backend);
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    return result;
}
