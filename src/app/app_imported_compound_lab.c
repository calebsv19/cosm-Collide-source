#include "app/app_imported_compound_lab.h"

#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "physics/rigid3d/rigid_imported_compound_lab_3d.h"
#include "render/ball_bounce_sim_render3d_imported_compound.h"
#include "render/ball_bounce_sim_render3d_imported_compound_view.h"

#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int vulkan_required(void) {
    const char* value = getenv("BALL_BOUNCE_SIM_REQUIRE_VULKAN");
    return value &&
        (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
         strcmp(value, "yes") == 0);
}

int run_imported_compound_lab_app(const char* name) {
    BallRigid3DImportedCompoundLabState state;
    BallRender3DViewSummary view;
    BallRender3DImportedCompoundViewContract view_contract;
    if (!ball_rigid3d_imported_compound_lab_init(name, &state)) return 1;
    if (!ball_bounce_sim_render3d_imported_compound_view_init(
            &state, &view, &view_contract)) {
        ball_rigid3d_imported_compound_lab_free(&state);
        return 1;
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ball_rigid3d_imported_compound_lab_free(&state);
        return 1;
    }
    BallBounceSimAppPresentation presentation = {0};
    SDL_Window* window = SDL_CreateWindow(
        state.title, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        view.window_width_px, view.window_height_px,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    SDL_Renderer* renderer = NULL;
    if (window && ball_bounce_sim_app_presentation_init(
            &presentation, window,
            BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES)) {
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    } else if (!vulkan_required()) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        window = SDL_CreateWindow(
            state.title, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            view.window_width_px, view.window_height_px,
            SDL_WINDOW_SHOWN |
                ball_bounce_sim_app_presentation_sdl_fallback_window_flags());
        if (window && ball_bounce_sim_app_presentation_init_sdl_fallback(
                &presentation, window,
                BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
            renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    }
    if (renderer && !ball_render3d_view_summary_resize(
            &view, presentation.drawable_width, presentation.drawable_height))
        renderer = NULL;
    if (window == NULL || renderer == NULL) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window != NULL) SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid3d_imported_compound_lab_free(&state);
        return 1;
    }

    printf("imported_compound_lab profile=%s dynamic_parts=%zu static_parts=%zu "
           "camera=aabb-derived motion_plane=%s initial_contained=%d target_contained=%d "
           "deterministic_baked_assets=1 normal_3d_alias=unchanged\n",
           name, state.dynamic_asset.part_count, state.static_asset.part_count,
           state.profile->motion_plane == BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY
               ? "xy" : "yz",
           view_contract.initial_contained ? 1 : 0,
           view_contract.target_contained ? 1 : 0);
    bool running = true;
    bool paused = false;
    Uint64 last = SDL_GetPerformanceCounter();
    double accumulator = 0.0;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                if (event.key.keysym.sym == SDLK_ESCAPE ||
                    event.key.keysym.sym == SDLK_q) {
                    if (event.key.keysym.sym == SDLK_ESCAPE)
                        ball_bounce_sim_app_session_record_escape();
                    running = false;
                } else if (event.key.keysym.sym == SDLK_r) {
                    if (!ball_rigid3d_imported_compound_lab_reset(&state))
                        running = false;
                    accumulator = 0.0;
                } else if (event.key.keysym.sym == SDLK_SPACE) {
                    paused = !paused;
                    accumulator = 0.0;
                }
            }
        }
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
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
        double elapsed = (double)(now - last) / (double)SDL_GetPerformanceFrequency();
        last = now;
        if (elapsed > 0.1) elapsed = 0.1;
        if (!paused) accumulator += elapsed;
        while (!paused && accumulator >= state.dt_s) {
            if (!ball_rigid3d_imported_compound_lab_step(&state)) {
                running = false;
                break;
            }
            accumulator -= state.dt_s;
        }
        if (ball_rigid3d_imported_compound_lab_should_loop_reset(&state)) {
            char diagnostics[4096];
            if (ball_rigid3d_imported_compound_lab_diagnostics_write(
                    &state, diagnostics, sizeof(diagnostics)))
                printf("%s\n", diagnostics);
            if (!ball_rigid3d_imported_compound_lab_reset(&state)) running = false;
        }
        char title[512];
        snprintf(
            title, sizeof(title),
            "%s | frame %d | contacts %zu | COM (%.2f, %.2f, %.2f) | "
            "w %.3f rad/s | E %.4f J | %s | SPACE pause | R reset",
            state.title, state.frame, state.contacts_last,
            state.dynamic_body.body.position_m.x,
            state.dynamic_body.body.position_m.y,
            state.dynamic_body.body.position_m.z,
            state.diagnostics.current_angular_speed_radps,
            state.diagnostics.current_mechanical_energy_j,
            paused ? "paused" : (state.sleeping ? "sleeping hold" : "active"));
        SDL_SetWindowTitle(window, title);
        if (!running ||
            !ball_bounce_sim_render3d_draw_imported_compound_lab(
                renderer, &view, &state) ||
            !ball_bounce_sim_app_presentation_present(&presentation))
            running = false;
    }
    ball_bounce_sim_app_presentation_destroy(&presentation);
    SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid3d_imported_compound_lab_free(&state);
    return 0;
}

static int imported_compound_presentation_profile_self_test(
    const char* profile_name, int force_sdl) {
    const char* capture_dir = getenv(
        "BALL_BOUNCE_SIM_IMPORTED_COMPOUND_CAPTURE_DIR");
    BallRigid3DImportedCompoundLabState state;
    BallRender3DViewSummary view;
    BallRender3DImportedCompoundViewContract contract;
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

    memset(&state, 0, sizeof(state));
    if (!capture_dir || !capture_dir[0]) capture_dir = ".";
    if (snprintf(initial_capture, sizeof(initial_capture), "%s/%s-initial.bmp",
                 capture_dir, profile_name) <= 0 ||
        snprintf(resized_capture, sizeof(resized_capture), "%s/%s-resized.bmp",
                 capture_dir, profile_name) <= 0 ||
        snprintf(initial_stage, sizeof(initial_stage), "%s_initial",
                 profile_name) <= 0 ||
        snprintf(resized_stage, sizeof(resized_stage), "%s_resized",
                 profile_name) <= 0 ||
        !ball_rigid3d_imported_compound_lab_init(profile_name, &state) ||
        !ball_bounce_sim_render3d_imported_compound_view_init(
            &state, &view, &contract) ||
        SDL_Init(SDL_INIT_VIDEO) != 0)
        goto cleanup;
    window = SDL_CreateWindow(
        "Imported Compound Presentation Proof", SDL_WINDOWPOS_CENTERED,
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
    if (!ball_bounce_sim_render3d_draw_imported_compound_lab(
            renderer, &view, &state) ||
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
    if (!ball_bounce_sim_render3d_draw_imported_compound_lab(
            renderer, &view, &state) ||
        !ball_bounce_sim_app_presentation_present(&presentation))
        goto cleanup;
    printf(
        "BALL_BOUNCE_SIM_IMPORTED_COMPOUND_%s schema=1 status=pass "
        "profile=%s backend=%s coordinates=drawable initial=%dx%d "
        "resized=%dx%d scale=%.3f lifecycle=imported_compound_family\n",
        force_sdl ? "SDL_FALLBACK" : "VULKAN", profile_name,
        force_sdl ? "sdl" : "vulkan", initial_width, initial_height,
        presentation.drawable_width, presentation.drawable_height,
        presentation.backing_scale);
    result = 0;

cleanup:
    ball_bounce_sim_app_presentation_destroy(&presentation);
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid3d_imported_compound_lab_free(&state);
    return result;
}

static int imported_compound_family_self_test(int force_sdl) {
    static const char* profiles[] = {
        "stl_convex_drop_v1", "stl_u_bracket_drop_v1",
        "stl_arch_passage_v1", "stl_faceted_boulder_roll_v1",
        "stl_offset_hammer_drop_v1", "stl_crescent_rocker_v1",
        "stl_stair_tumble_v1", "stl_key_slot_passage_v1"};
    for (size_t index = 0; index < sizeof(profiles) / sizeof(profiles[0]); ++index)
        if (imported_compound_presentation_profile_self_test(
                profiles[index], force_sdl) != 0)
            return 1;
    return 0;
}

int run_imported_compound_lab_vulkan_self_test(void) {
    return imported_compound_family_self_test(0);
}

int run_imported_compound_lab_sdl_fallback_self_test(void) {
    return imported_compound_family_self_test(1);
}
