#include "app/app_imported_compound_pair_lab.h"

#include "app/app_imported_compound_pair_capture.h"
#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"
#include "render/ball_bounce_sim_render3d_imported_compound_pair.h"

#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int env_enabled(const char* name) {
    const char* value = getenv(name);
    return value &&
        (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
         strcmp(value, "yes") == 0);
}

static int backend_requests_vulkan(void) {
    const char* value = getenv("BALL_BOUNCE_SIM_RENDER_BACKEND");
    return env_enabled("BALL_BOUNCE_SIM_REQUIRE_VULKAN") ||
        (value && strcmp(value, "vulkan") == 0);
}

int run_imported_compound_pair_lab_app(const char* profile_name) {
    BallRigid3DImportedCompoundPairLabState* state =
        calloc(1, sizeof(BallRigid3DImportedCompoundPairLabState));
    BallRender3DViewSummary view;
    BallRender3DImportedCompoundPairContract framing;
    BallImportedCompoundPairCapture capture;
    BallBounceSimAppPresentation presentation = {0};
    ball_imported_compound_pair_capture_init(&capture);
    if (state == NULL ||
        !ball_rigid3d_imported_compound_pair_lab_init(profile_name, state) ||
        !ball_bounce_sim_render3d_imported_compound_pair_view_init(
            state, &view, &framing)) {
        free(state);
        return 1;
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ball_rigid3d_imported_compound_pair_lab_free(state);
        free(state);
        return 1;
    }
    SDL_Surface* capture_surface = NULL;
    const bool legacy_capture = capture.enabled && !backend_requests_vulkan();
    SDL_Window* window = SDL_CreateWindow(
        capture.enabled ? "" : state->title,
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        view.window_width_px, view.window_height_px,
        (capture.enabled ? SDL_WINDOW_HIDDEN : SDL_WINDOW_SHOWN) |
            ball_bounce_sim_app_presentation_window_flags());
    SDL_Renderer* renderer = NULL;
    if (legacy_capture) {
        capture_surface = SDL_CreateRGBSurfaceWithFormat(
            0, view.window_width_px, view.window_height_px, 32,
            SDL_PIXELFORMAT_RGBA32);
        renderer = capture_surface
            ? SDL_CreateSoftwareRenderer(capture_surface) : NULL;
    } else if (window && ball_bounce_sim_app_presentation_init(
                   &presentation, window,
                   BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    } else if (!env_enabled("BALL_BOUNCE_SIM_REQUIRE_VULKAN")) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        window = SDL_CreateWindow(
            capture.enabled ? "" : state->title,
            SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            view.window_width_px, view.window_height_px,
            (capture.enabled ? SDL_WINDOW_HIDDEN : SDL_WINDOW_SHOWN) |
                ball_bounce_sim_app_presentation_sdl_fallback_window_flags());
        if (window && ball_bounce_sim_app_presentation_init_sdl_fallback(
                &presentation, window,
                BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
            renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    }
    if (renderer && !legacy_capture && !ball_render3d_view_summary_resize(
            &view, presentation.drawable_width, presentation.drawable_height))
        renderer = NULL;
    if (window == NULL || renderer == NULL) {
        if (legacy_capture && renderer) SDL_DestroyRenderer(renderer);
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (capture_surface) SDL_FreeSurface(capture_surface);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid3d_imported_compound_pair_lab_free(state);
        free(state);
        return 1;
    }
    printf("imported_compound_pair profile=%s bodies=%zu children=%zu/%zu "
           "camera=aabb-derived initial_contained=%d zero_initial_spin=1\n",
           profile_name, state->active_wrench_count,
           state->bodies[0].compound->child_count,
           state->bodies[1].compound->child_count, framing.initial_contained ? 1 : 0);
    bool running = true, paused = false;
    bool capture_failed = false;
    Uint64 last = SDL_GetPerformanceCounter();
    double accumulator = 0.0;
    if (capture.enabled) {
        if (!ball_imported_compound_pair_capture_prepare_spawn(
                &capture, legacy_capture ? NULL : &presentation, state) ||
            !ball_bounce_sim_render3d_draw_imported_compound_pair(
                renderer, &view, state) ||
            !(legacy_capture
                  ? (SDL_RenderPresent(renderer), 1)
                  : ball_bounce_sim_app_presentation_present(&presentation)) ||
            !ball_imported_compound_pair_capture_finish(
                &capture, capture_surface, state)) {
            capture_failed = true;
            running = false;
        }
    }
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) running = false;
            else if (event.type == SDL_KEYDOWN) {
                if (event.key.keysym.sym == SDLK_ESCAPE || event.key.keysym.sym == SDLK_q) {
                    if (event.key.keysym.sym == SDLK_ESCAPE)
                        ball_bounce_sim_app_session_record_escape();
                    running = false;
                } else if (event.key.keysym.sym == SDLK_SPACE) {
                    paused = !paused;
                    accumulator = 0.0;
                } else if (event.key.keysym.sym == SDLK_r) {
                    ball_rigid3d_imported_compound_pair_lab_free(state);
                    if (!ball_rigid3d_imported_compound_pair_lab_init(profile_name, state))
                        running = false;
                    accumulator = 0.0;
                }
            }
        }
        if (!legacy_capture &&
            ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            if (!ball_bounce_sim_app_presentation_sync(&presentation)) {
                running = false;
            } else {
                renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
                if (!renderer || !ball_render3d_view_summary_resize(
                        &view, presentation.drawable_width,
                        presentation.drawable_height))
                    running = false;
            }
        }
        const Uint64 now = SDL_GetPerformanceCounter();
        double elapsed = (double)(now-last)/(double)SDL_GetPerformanceFrequency();
        last = now;
        if (elapsed > 0.1) elapsed = 0.1;
        const bool first_contact_slowmo = state->first_wrench_contact_frame < 0 ||
            state->frame <= (unsigned long)state->first_wrench_contact_frame + 240u;
        if (capture.enabled && !paused) {
            if (!ball_rigid3d_imported_compound_pair_lab_step(state)) {
                running = false;
                break;
            }
        } else {
            if (!paused) accumulator += elapsed * (first_contact_slowmo ? 0.25 : 1.0);
            while (!paused && accumulator >= state->dt_s) {
                if (!ball_rigid3d_imported_compound_pair_lab_step(state)) {
                    running = false;
                    break;
                }
                accumulator -= state->dt_s;
            }
        }
        char title[512];
        snprintf(title, sizeof(title),
            "%s | frame %lu | pair contacts %zu | constraints %zu | %s | SPACE pause | R reset",
            state->title, state->frame, state->body_body_contact_frames,
            state->latest_world_result.constraints_solved,
            paused ? "paused" : (state->both_sleeping ? "sleeping hold"
                : (state->collision_complete ? "postcondition active"
                : (first_contact_slowmo ? "0.25x first-contact proof" : "active"))));
        if (!capture.enabled) SDL_SetWindowTitle(window, title);
        if (capture.enabled &&
            !ball_imported_compound_pair_capture_prepare_update(
                &capture, legacy_capture ? NULL : &presentation, state)) {
            capture_failed = true;
            running = false;
        }
        if (running &&
            (!ball_bounce_sim_render3d_draw_imported_compound_pair(
                 renderer, &view, state) ||
             !(legacy_capture
                   ? (SDL_RenderPresent(renderer), 1)
                   : ball_bounce_sim_app_presentation_present(&presentation)) ||
             (capture.enabled &&
              !ball_imported_compound_pair_capture_finish(
                  &capture, capture_surface, state)))) {
            capture_failed = capture.enabled;
            running = false;
        } else if (capture.enabled &&
                   ball_imported_compound_pair_capture_complete(&capture)) {
            running = false;
        } else if (capture.enabled && state->frame >= 3000u) {
            fprintf(stderr,
                "installed_capture incomplete frame=%lu spawn=%d contact=%d "
                "floor=%d overlap=%d postcondition=%d settled=%d\n",
                state->frame, capture.spawn_written ? 1 : 0,
                capture.first_contact_written ? 1 : 0,
                capture.floor_transition_written ? 1 : 0,
                capture.floor_overlap_onset_written ? 1 : 0,
                capture.postcondition_written ? 1 : 0,
                capture.settled_written ? 1 : 0);
            capture_failed = true;
            running = false;
        }
    }
    char diagnostics[4096];
    if (ball_rigid3d_imported_compound_pair_lab_diagnostics_write(
            state, diagnostics, sizeof(diagnostics))) puts(diagnostics);
    if (legacy_capture) SDL_DestroyRenderer(renderer);
    ball_bounce_sim_app_presentation_destroy(&presentation);
    if (capture_surface) SDL_FreeSurface(capture_surface);
    SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid3d_imported_compound_pair_lab_free(state);
    free(state);
    return capture_failed ? 1 : 0;
}

static int imported_compound_pair_presentation_profile_self_test(
    const char* profile_name, int force_sdl) {
    const char* capture_dir = getenv(
        "BALL_BOUNCE_SIM_IMPORTED_COMPOUND_PAIR_CAPTURE_DIR");
    BallRigid3DImportedCompoundPairLabState* state = NULL;
    BallRender3DViewSummary view;
    BallRender3DImportedCompoundPairContract contract;
    BallBounceSimAppPresentation presentation = {0};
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
    if (snprintf(initial_capture, sizeof(initial_capture), "%s/%s-initial.bmp",
                 capture_dir, profile_name) <= 0 ||
        snprintf(resized_capture, sizeof(resized_capture), "%s/%s-resized.bmp",
                 capture_dir, profile_name) <= 0 ||
        snprintf(initial_stage, sizeof(initial_stage), "%s_initial",
                 profile_name) <= 0 ||
        snprintf(resized_stage, sizeof(resized_stage), "%s_resized",
                 profile_name) <= 0)
        return 1;
    state = calloc(1u, sizeof(*state));
    if (!state || !ball_rigid3d_imported_compound_pair_lab_init(
            profile_name, state) ||
        !ball_bounce_sim_render3d_imported_compound_pair_view_init(
            state, &view, &contract) ||
        SDL_Init(SDL_INIT_VIDEO) != 0)
        goto cleanup;
    window = SDL_CreateWindow(
        "Imported Compound Pair Presentation Proof", SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED, view.window_width_px, view.window_height_px,
        SDL_WINDOW_HIDDEN |
            (force_sdl
                ? ball_bounce_sim_app_presentation_sdl_fallback_window_flags()
                : ball_bounce_sim_app_presentation_window_flags()));
    if (!window) goto cleanup;
    if (force_sdl) {
        if (!ball_bounce_sim_app_presentation_init_sdl_fallback(
                &presentation, window,
                BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
            goto cleanup;
    } else if (!ball_bounce_sim_app_presentation_init(
                   &presentation, window,
                   BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
        goto cleanup;
    }
    renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!renderer || !ball_render3d_view_summary_resize(
            &view, presentation.drawable_width, presentation.drawable_height))
        goto cleanup;
    initial_width = presentation.drawable_width;
    initial_height = presentation.drawable_height;
    if (!force_sdl &&
        (!ball_bounce_sim_app_presentation_verify_vulkan(
             &presentation, initial_stage) ||
         !ball_bounce_sim_app_presentation_request_capture(
             &presentation, initial_capture)))
        goto cleanup;
    if (!ball_bounce_sim_render3d_draw_imported_compound_pair(
            renderer, &view, state) ||
        !ball_bounce_sim_app_presentation_present(&presentation))
        goto cleanup;

    SDL_SetWindowSize(window, 900, 640);
    SDL_Delay(250u);
    SDL_PumpEvents();
    if (!ball_bounce_sim_app_presentation_sync(&presentation)) goto cleanup;
    renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!renderer ||
        (initial_width == presentation.drawable_width &&
         initial_height == presentation.drawable_height) ||
        !ball_render3d_view_summary_resize(
            &view, presentation.drawable_width, presentation.drawable_height))
        goto cleanup;
    if (!force_sdl &&
        (!ball_bounce_sim_app_presentation_request_capture(
             &presentation, resized_capture) ||
         !ball_bounce_sim_app_presentation_verify_vulkan(
             &presentation, resized_stage)))
        goto cleanup;
    if (!ball_bounce_sim_render3d_draw_imported_compound_pair(
            renderer, &view, state) ||
        !ball_bounce_sim_app_presentation_present(&presentation))
        goto cleanup;
    printf(
        "BALL_BOUNCE_SIM_IMPORTED_COMPOUND_PAIR_%s schema=1 status=pass "
        "profile=%s bodies=%zu backend=%s coordinates=drawable initial=%dx%d "
        "resized=%dx%d scale=%.3f lifecycle=imported_compound_pair_family\n",
        force_sdl ? "SDL_FALLBACK" : "VULKAN", profile_name,
        state->active_wrench_count, force_sdl ? "sdl" : "vulkan",
        initial_width, initial_height, presentation.drawable_width,
        presentation.drawable_height, presentation.backing_scale);
    result = 0;

cleanup:
    ball_bounce_sim_app_presentation_destroy(&presentation);
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    if (state) {
        ball_rigid3d_imported_compound_pair_lab_free(state);
        free(state);
    }
    return result;
}

static int imported_compound_pair_family_self_test(int force_sdl) {
    static const char* profiles[] = {
        "stl_twin_wrench_centered_control_v1",
        "stl_twin_wrench_oblique_control_v1",
        "stl_single_wrench_floor_drop_v1",
        "stl_twin_wrench_collision_v1",
        "stl_twin_wrench_room_stress_v1"};
    for (size_t index = 0; index < sizeof(profiles) / sizeof(profiles[0]); ++index)
        if (imported_compound_pair_presentation_profile_self_test(
                profiles[index], force_sdl) != 0)
            return 1;
    if (!getenv("BALL_P38_INSTALLED_CAPTURE_DIR")) return 1;
    if (run_imported_compound_pair_lab_app(
            "stl_twin_wrench_collision_v1") != 0)
        return 1;
    printf(
        "BALL_BOUNCE_SIM_IMPORTED_COMPOUND_PAIR_MILESTONES schema=1 "
        "status=pass backend=%s milestones=6 legacy_sdl_oracle=%d\n",
        force_sdl ? "sdl_oracle" : "vulkan", force_sdl ? 1 : 0);
    return 0;
}

int run_imported_compound_pair_lab_vulkan_self_test(void) {
    return imported_compound_pair_family_self_test(0);
}

int run_imported_compound_pair_lab_sdl_fallback_self_test(void) {
    return imported_compound_pair_family_self_test(1);
}
