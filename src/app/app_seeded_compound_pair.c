#include "app/app_seeded_compound_pair.h"

#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "physics/rigid3d/rigid_seeded_compound_pair_3d.h"
#include "render/ball_bounce_sim_render3d_seeded_compound_pair.h"

#include <SDL2/SDL.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static const char* asset_root(void) {
    const char* root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    return root && root[0] ? root : "assets";
}

static uint64_t launch_seed(void) {
    const char* configured = getenv("BALL_BOUNCE_SIM_SEEDED_PAIR_SEED");
    if (configured && configured[0]) {
        char* end = NULL;
        errno = 0;
        const uint64_t value = strtoull(configured, &end, 0);
        if (!errno && end && *end == '\0') return value;
    }
    return (uint64_t)time(NULL) ^
        ((uint64_t)(unsigned)getpid() << 32) ^
        ((uint64_t)clock() << 1);
}

static int vulkan_required(void) {
    const char* value = getenv("BALL_BOUNCE_SIM_REQUIRE_VULKAN");
    return value &&
        (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
         strcmp(value, "yes") == 0);
}

static int profile_body_count(
    const BallRigidSeededCompoundPairState3D* state) {
    return state && state->room_enabled
        ? BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_BODY_COUNT_3D
        : 2;
}

int run_seeded_compound_pair_app(const char* profile_name) {
    if (!ball_rigid_seeded_compound_pair_3d_profile(profile_name)) return 1;

    BallRigidSeededCompoundPairState3D* state = calloc(1u, sizeof(*state));
    if (!state || !ball_rigid_seeded_compound_pair_3d_init_for_profile(
            asset_root(), profile_name, launch_seed(), state)) {
        free(state);
        return 1;
    }
    const char* display_name = state->room_enabled
        ? "Seeded Compound Pair Room"
        : "Seeded Compound Pair";
    BallRender3DViewSummary view;
    if (!ball_bounce_sim_render3d_seeded_compound_pair_view_init(&view) ||
        SDL_Init(SDL_INIT_VIDEO) != 0) {
        ball_rigid_seeded_compound_pair_3d_free(state);
        free(state);
        return 1;
    }

    BallBounceSimAppPresentation presentation = {0};
    SDL_Window* window = SDL_CreateWindow(
        display_name,
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        view.window_width_px,
        view.window_height_px,
        SDL_WINDOW_SHOWN |
            ball_bounce_sim_app_presentation_window_flags());
    SDL_Renderer* renderer = NULL;
    if (window && ball_bounce_sim_app_presentation_init(
            &presentation,
            window,
            BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    } else if (!vulkan_required()) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        window = SDL_CreateWindow(
            display_name,
            SDL_WINDOWPOS_CENTERED,
            SDL_WINDOWPOS_CENTERED,
            view.window_width_px,
            view.window_height_px,
            SDL_WINDOW_SHOWN |
                ball_bounce_sim_app_presentation_sdl_fallback_window_flags());
        if (window && ball_bounce_sim_app_presentation_init_sdl_fallback(
                &presentation,
                window,
                BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
            renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
        }
    }
    if (!renderer || !ball_render3d_view_summary_resize(
            &view,
            presentation.drawable_width,
            presentation.drawable_height)) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_seeded_compound_pair_3d_free(state);
        free(state);
        return 1;
    }

    BallRender3DDepthSurface depth_surface = {0};
    if (!ball_render3d_depth_surface_init(
            &depth_surface,
            renderer,
            presentation.drawable_width,
            presentation.drawable_height)) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_seeded_compound_pair_3d_free(state);
        free(state);
        return 1;
    }

    bool running = true;
    bool playing = true;
    uint64_t previous_counter = SDL_GetPerformanceCounter();
    double accumulator_s = 0.0;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                switch (event.key.keysym.sym) {
                    case SDLK_ESCAPE:
                        ball_bounce_sim_app_session_record_escape();
                        running = false;
                        break;
                    case SDLK_SPACE:
                        playing = !playing;
                        break;
                    case SDLK_RIGHT:
                        playing = false;
                        if (!ball_rigid_seeded_compound_pair_3d_step(state))
                            running = false;
                        break;
                    case SDLK_r:
                        playing = false;
                        if (!ball_rigid_seeded_compound_pair_3d_reset(
                                state, state->seed))
                            running = false;
                        break;
                    case SDLK_n: {
                        const uint64_t next_seed = state->next_seed;
                        playing = true;
                        accumulator_s = 0.0;
                        if (!ball_rigid_seeded_compound_pair_3d_reset(
                                state, next_seed))
                            running = false;
                        break;
                    }
                    case SDLK_f:
                        view.wireframe_only = !view.wireframe_only;
                        break;
                    default:
                        break;
                }
            }
        }

        const uint64_t now = SDL_GetPerformanceCounter();
        const double frequency = (double)SDL_GetPerformanceFrequency();
        double elapsed = frequency > 0.0
            ? (double)(now - previous_counter) / frequency
            : 0.0;
        previous_counter = now;
        if (elapsed > 0.1) elapsed = 0.1;
        if (playing) accumulator_s += elapsed;
        int steps = 0;
        while (playing && accumulator_s >= state->fixed_dt_s && steps < 24) {
            if (!ball_rigid_seeded_compound_pair_3d_step(state)) {
                running = false;
                break;
            }
            accumulator_s -= state->fixed_dt_s;
            ++steps;
        }

        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            ball_render3d_depth_surface_free(&depth_surface);
            if (!ball_bounce_sim_app_presentation_sync(&presentation)) {
                running = false;
            } else {
                renderer = ball_bounce_sim_app_presentation_canvas(
                    &presentation);
                if (!renderer || !ball_render3d_view_summary_resize(
                        &view,
                        presentation.drawable_width,
                        presentation.drawable_height) ||
                    !ball_render3d_depth_surface_init(
                        &depth_surface,
                        renderer,
                        presentation.drawable_width,
                        presentation.drawable_height))
                    running = false;
            }
        }

        char title[1024];
        snprintf(
            title,
            sizeof(title),
            "%s | seed 0x%016" PRIx64
            " | attempt %u | tick %lu | %s | contacts %lu responses %lu "
            "| initial separation verified | bounds %s | max penetration %.4fm "
            "| view %s | SPACE pause | RIGHT step | R replay seed | "
            "N next seed | F solid/wire",
            display_name,
            state->seed,
            state->admission_attempts,
            state->frame,
            playing ? "running" : "paused",
            state->contact_frames,
            state->response_frames,
            state->room_enabled
                ? (state->room_contained ? "contained" : "escaped")
                : "none",
            state->maximum_penetration_m,
            view.wireframe_only ? "wireframe" : "solid depth");
        SDL_SetWindowTitle(window, title);
        if (!running ||
            !ball_bounce_sim_render3d_draw_seeded_compound_pair(
                renderer, &view, state, &depth_surface) ||
            !ball_bounce_sim_app_presentation_present(&presentation))
            running = false;
    }

    ball_render3d_depth_surface_free(&depth_surface);
    ball_bounce_sim_app_presentation_destroy(&presentation);
    SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid_seeded_compound_pair_3d_free(state);
    free(state);
    return 0;
}

static int seeded_compound_pair_presentation_profile_self_test(
    const char* profile_name,
    int force_sdl) {
    static const uint64_t proof_seed = UINT64_C(0x2026080900430001);
    const char* capture_dir = getenv(
        "BALL_BOUNCE_SIM_SEEDED_PAIR_CAPTURE_DIR");
    BallRigidSeededCompoundPairState3D* state = NULL;
    BallRender3DViewSummary view;
    BallBounceSimAppPresentation presentation = {0};
    BallRender3DDepthSurface depth_surface = {0};
    SDL_Window* window = NULL;
    SDL_Renderer* renderer = NULL;
    char initial_capture[4096];
    char resized_capture[4096];
    char initial_stage[160];
    char resized_stage[160];
    int initial_width = 0;
    int initial_height = 0;
    int result = 1;

    if (!capture_dir || !capture_dir[0]) capture_dir = ".";
    if (snprintf(
            initial_capture,
            sizeof(initial_capture),
            "%s/%s-initial.bmp",
            capture_dir,
            profile_name) <= 0 ||
        snprintf(
            resized_capture,
            sizeof(resized_capture),
            "%s/%s-resized.bmp",
            capture_dir,
            profile_name) <= 0 ||
        snprintf(
            initial_stage,
            sizeof(initial_stage),
            "%s_initial",
            profile_name) <= 0 ||
        snprintf(
            resized_stage,
            sizeof(resized_stage),
            "%s_resized",
            profile_name) <= 0)
        return 1;

    state = calloc(1u, sizeof(*state));
    if (!state || !ball_rigid_seeded_compound_pair_3d_init_for_profile(
            asset_root(), profile_name, proof_seed, state) ||
        !ball_bounce_sim_render3d_seeded_compound_pair_view_init(&view) ||
        SDL_Init(SDL_INIT_VIDEO) != 0)
        goto cleanup;

    window = SDL_CreateWindow(
        "Ball Bounce Seeded Pair Presentation Proof",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        view.window_width_px,
        view.window_height_px,
        SDL_WINDOW_HIDDEN |
            (force_sdl
                ? ball_bounce_sim_app_presentation_sdl_fallback_window_flags()
                : ball_bounce_sim_app_presentation_window_flags()));
    if (!window) goto cleanup;
    if (force_sdl) {
        if (!ball_bounce_sim_app_presentation_init_sdl_fallback(
                &presentation,
                window,
                BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
            goto cleanup;
    } else if (!ball_bounce_sim_app_presentation_init(
                   &presentation,
                   window,
                   BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
        goto cleanup;
    }
    renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!renderer || !ball_render3d_view_summary_resize(
            &view,
            presentation.drawable_width,
            presentation.drawable_height) ||
        !ball_render3d_depth_surface_init(
            &depth_surface,
            renderer,
            presentation.drawable_width,
            presentation.drawable_height))
        goto cleanup;
    initial_width = presentation.drawable_width;
    initial_height = presentation.drawable_height;

    if (force_sdl) {
        if (ball_bounce_sim_app_presentation_backend_kind(&presentation) !=
                BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL ||
            !ball_bounce_sim_render3d_draw_seeded_compound_pair(
                renderer, &view, state, &depth_surface) ||
            !ball_bounce_sim_app_presentation_present(&presentation))
            goto cleanup;
        printf(
            "BALL_BOUNCE_SIM_SEEDED_PAIR_SDL_FALLBACK schema=1 status=pass "
            "profile=%s room_enabled=%d dynamic_bodies=2 total_bodies=%d "
            "backend=sdl canvas=direct coordinates=drawable "
            "lifecycle=seeded_compound_pair_family\n",
            profile_name,
            state->room_enabled ? 1 : 0,
            profile_body_count(state));
        result = 0;
        goto cleanup;
    }

    if (!ball_bounce_sim_app_presentation_verify_vulkan(
            &presentation, initial_stage) ||
        !ball_bounce_sim_app_presentation_request_capture(
            &presentation, initial_capture) ||
        !ball_bounce_sim_render3d_draw_seeded_compound_pair(
            renderer, &view, state, &depth_surface) ||
        !ball_bounce_sim_app_presentation_present(&presentation))
        goto cleanup;

    SDL_SetWindowSize(window, 900, 640);
    SDL_Delay(250u);
    SDL_PumpEvents();
    if (!ball_bounce_sim_app_presentation_canvas_resize_needed(&presentation))
        goto cleanup;
    ball_render3d_depth_surface_free(&depth_surface);
    if (!ball_bounce_sim_app_presentation_sync(&presentation)) goto cleanup;
    renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!renderer ||
        (initial_width == presentation.drawable_width &&
         initial_height == presentation.drawable_height) ||
        !ball_render3d_view_summary_resize(
            &view,
            presentation.drawable_width,
            presentation.drawable_height) ||
        !ball_render3d_depth_surface_init(
            &depth_surface,
            renderer,
            presentation.drawable_width,
            presentation.drawable_height) ||
        !ball_bounce_sim_app_presentation_request_capture(
            &presentation, resized_capture) ||
        !ball_bounce_sim_render3d_draw_seeded_compound_pair(
            renderer, &view, state, &depth_surface) ||
        !ball_bounce_sim_app_presentation_present(&presentation) ||
        !ball_bounce_sim_app_presentation_verify_vulkan(
            &presentation, resized_stage))
        goto cleanup;

    printf(
        "BALL_BOUNCE_SIM_SEEDED_PAIR_VULKAN schema=1 status=pass "
        "profile=%s room_enabled=%d dynamic_bodies=2 total_bodies=%d "
        "backend=vulkan canvas=drawable depth=software resize=recreated "
        "lifecycle=seeded_compound_pair_family initial=%dx%d resized=%dx%d "
        "scale=%.3f initial_capture=%s resized_capture=%s\n",
        profile_name,
        state->room_enabled ? 1 : 0,
        profile_body_count(state),
        initial_width,
        initial_height,
        presentation.drawable_width,
        presentation.drawable_height,
        presentation.backing_scale,
        initial_capture,
        resized_capture);
    result = 0;

cleanup:
    ball_render3d_depth_surface_free(&depth_surface);
    ball_bounce_sim_app_presentation_destroy(&presentation);
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    if (state) {
        ball_rigid_seeded_compound_pair_3d_free(state);
        free(state);
    }
    return result;
}

int run_seeded_compound_pair_vulkan_self_test(void) {
    return seeded_compound_pair_presentation_profile_self_test(
               BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D, 0) ||
           seeded_compound_pair_presentation_profile_self_test(
               BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D, 0);
}

int run_seeded_compound_pair_sdl_fallback_self_test(void) {
    return seeded_compound_pair_presentation_profile_self_test(
               BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D, 1) ||
           seeded_compound_pair_presentation_profile_self_test(
               BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D, 1);
}
