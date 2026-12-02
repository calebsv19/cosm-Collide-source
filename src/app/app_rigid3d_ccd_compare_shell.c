// SPDX-License-Identifier: Apache-2.0

#include "app/app_rigid3d_ccd_compare_shell.h"
#include "app/app_presentation.h"
#include "app/app_session_control.h"

#include <SDL2/SDL.h>

#include <stdbool.h>
#include <stdio.h>

#include "physics/rigid3d/rigid_convex_ccd_visual_compare_3d.h"
#include "render/ball_bounce_sim_render3d_ccd_compare.h"

int run_rigid_3d_ccd_compare_app(const char* profile_name) {
    BallRigid3DCcdVisualCompareState state;
    if (!ball_rigid3d_ccd_visual_compare_state_init(profile_name, &state)) {
        fprintf(stderr, "Rigid 3D CCD comparison init failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }
    BallBounceSimAppPresentation presentation = {0};
    unsigned proof_stage = 0u;
    SDL_Window* window = SDL_CreateWindow(
        "Ball Bounce - 3D CCD Visual Comparison",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        BALL_RENDER3D_CCD_COMPARE_WINDOW_WIDTH,
        BALL_RENDER3D_CCD_COMPARE_WINDOW_HEIGHT,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    if (window == NULL) {
        fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    SDL_SetWindowMinimumSize(window, 540, 350);
    SDL_Renderer* renderer = NULL;
    if (ball_bounce_sim_app_presentation_init(
            &presentation, window,
            BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES))
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (renderer == NULL) {
        fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    printf("rigid3d_ccd_visual_compare_sdl profile=%s panels=4 wall=ccd/discrete "
        "wedge=ccd/discrete default_runtime=unchanged\n", state.profile_name);
    bool running = true;
    Uint64 previous = SDL_GetPerformanceCounter();
    double accumulator_s = 0.0;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) running = false;
            if (event.type == SDL_KEYDOWN &&
                (event.key.keysym.sym == SDLK_ESCAPE ||
                 event.key.keysym.sym == SDLK_q)) {
                if (event.key.keysym.sym == SDLK_ESCAPE)
                    ball_bounce_sim_app_session_record_escape();
                running = false;
            }
        }
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            if (!ball_bounce_sim_app_presentation_sync(&presentation)) {
                running = false;
            } else {
                renderer = ball_bounce_sim_app_presentation_canvas(
                    &presentation);
            }
        }
        const Uint64 current = SDL_GetPerformanceCounter();
        const double frequency = (double)SDL_GetPerformanceFrequency();
        double elapsed_s = frequency > 0.0
            ? (double)(current - previous) / frequency : 0.0;
        previous = current;
        if (elapsed_s > 0.1) elapsed_s = 0.1;
        accumulator_s += elapsed_s;
        while (accumulator_s >= 1.0 / 60.0) {
            if (!ball_rigid3d_ccd_visual_compare_state_step(&state)) {
                char diagnostics[1024];
                if (!ball_rigid3d_ccd_visual_compare_summary_write(
                        &state, diagnostics, sizeof(diagnostics)))
                    snprintf(diagnostics, sizeof(diagnostics),
                        "diagnostics_unavailable");
                fprintf(stderr, "Rigid 3D CCD comparison step failed: %s\n",
                    diagnostics);
                running = false;
                break;
            }
            accumulator_s -= 1.0 / 60.0;
        }
        if (running) {
            ball_bounce_sim_render3d_draw_ccd_compare(renderer, &state);
            const BallBounceSimPresentationProofResult proof =
                ball_bounce_sim_app_presentation_present_profile_proof(
                    &presentation, "generic_rigid3d", profile_name,
                    &proof_stage);
            if (proof != BALL_BOUNCE_SIM_PRESENTATION_PROOF_CONTINUE)
                running = false;
        }
    }
    ball_bounce_sim_app_presentation_destroy(&presentation);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
