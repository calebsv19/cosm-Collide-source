#include "app/app_collision_scenario_visual.h"

#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_3d.h"
#include "render/ball_bounce_sim_render3d_collision_scenario.h"

#include <SDL2/SDL.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

static const char* asset_root(void) {
    const char* root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    return root && root[0] ? root : "assets";
}

int run_collision_scenario_visual_app(const char* profile_name) {
    BallRigidCollisionScenarioVisualState3D state;
    BallRender3DViewSummary view;
    if (!ball_rigid_collision_scenario_visual_3d_init(
            profile_name, asset_root(), &state) ||
        !ball_bounce_sim_render3d_collision_scenario_view_init(&state, &view))
        return 1;
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ball_rigid_collision_scenario_visual_3d_free(&state);
        return 1;
    }
    BallBounceSimAppPresentation presentation = {0};
    unsigned proof_stage = 0u;
    SDL_Window* window = SDL_CreateWindow(
        state.title, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        view.window_width_px, view.window_height_px,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    SDL_Renderer* renderer = NULL;
    if (window && ball_bounce_sim_app_presentation_init(
            &presentation, window,
            BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!window || !renderer) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_collision_scenario_visual_3d_free(&state);
        return 1;
    }
    if (!ball_render3d_view_summary_resize(
            &view, presentation.drawable_width,
            presentation.drawable_height)) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_collision_scenario_visual_3d_free(&state);
        return 1;
    }
    printf("collision_scenario_visual profile=%s manifest=accepted "
           "roles=authored_reference/compiler_output milestones=%zu "
           "physics_acceptance=pass installed_operator_acceptance=pending\n",
           profile_name, state.milestone_count);
    bool running = true;
    bool playing = true;
    Uint64 last_frame = SDL_GetPerformanceCounter();
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) running = false;
            else if (event.type == SDL_KEYDOWN) {
                const SDL_Keycode key = event.key.keysym.sym;
                if (key == SDLK_ESCAPE || key == SDLK_q) {
                    if (key == SDLK_ESCAPE)
                        ball_bounce_sim_app_session_record_escape();
                    running = false;
                } else if (key == SDLK_SPACE) {
                    playing = !playing;
                    last_frame = SDL_GetPerformanceCounter();
                } else if (key == SDLK_r) {
                    ball_rigid_collision_scenario_visual_3d_set_playback_tick(
                        &state, (double)state.first_tick);
                    playing = true;
                    last_frame = SDL_GetPerformanceCounter();
                } else if (key == SDLK_RIGHT) {
                    ball_rigid_collision_scenario_visual_3d_set_playback_tick(
                        &state, state.playback_tick + 1.0);
                    playing = false;
                } else if (key == SDLK_LEFT) {
                    ball_rigid_collision_scenario_visual_3d_set_playback_tick(
                        &state, state.playback_tick - 1.0);
                    playing = false;
                } else if (key == SDLK_DOWN &&
                           state.milestone_index + 1 < state.milestone_count) {
                    ball_rigid_collision_scenario_visual_3d_set_milestone(
                        &state, state.milestone_index + 1);
                    playing = false;
                } else if (key == SDLK_UP && state.milestone_index > 0) {
                    ball_rigid_collision_scenario_visual_3d_set_milestone(
                        &state, state.milestone_index - 1);
                    playing = false;
                }
            }
        }
        const Uint64 now = SDL_GetPerformanceCounter();
        const double elapsed = (double)(now - last_frame) /
            (double)SDL_GetPerformanceFrequency();
        last_frame = now;
        if (playing) {
            ball_rigid_collision_scenario_visual_3d_set_playback_tick(
                &state, state.playback_tick + elapsed * 60.0);
            if (state.playback_tick >= (double)state.last_tick)
                playing = false;
        }
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            if (!ball_bounce_sim_app_presentation_sync(&presentation)) {
                running = false;
            } else {
                renderer = ball_bounce_sim_app_presentation_canvas(
                    &presentation);
                if (!renderer || !ball_render3d_view_summary_resize(
                        &view, presentation.drawable_width,
                        presentation.drawable_height))
                    running = false;
            }
        }
        const BallRigidCollisionScenarioEvent3D* milestone =
            ball_rigid_collision_scenario_visual_3d_event(
                &state, BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE);
        char title[512];
        const BallRigidCollisionVisualFrame3D* reference_frame =
            ball_rigid_collision_scenario_visual_3d_frame(
                &state, BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE);
        const BallRigidCollisionVisualFrame3D* compiler_frame =
            ball_rigid_collision_scenario_visual_3d_frame(
                &state, BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT);
        snprintf(title, sizeof(title),
            "%s | exact ticks R:%llu C:%llu/%llu | checkpoint %zu/%zu %s | %s | %s | contact R:%s C:%s | support R:%s C:%s | sleep R:%s C:%s | provenance R:%016" PRIx64 " C:%016" PRIx64 " | reference LEFT / compiler RIGHT | arrows tick | up/down checkpoint | R replay | SPACE pause%s%s",
            state.title,
            (unsigned long long)(reference_frame ? reference_frame->tick : 0),
            (unsigned long long)(compiler_frame ? compiler_frame->tick : 0),
            (unsigned long long)state.last_tick,
            state.milestone_index + 1, state.milestone_count,
            milestone ? ball_rigid_collision_scenario_visual_3d_milestone_name(
                milestone->kind) : "milestone",
            playing ? "RUNNING" : "PAUSED",
            reference_frame ? ball_rigid_collision_scenario_visual_3d_semantic_name(
                reference_frame->semantic_phase) : "no semantic region",
            reference_frame && reference_frame->contact_active ? "on" : "off",
            compiler_frame && compiler_frame->contact_active ? "on" : "off",
            reference_frame && reference_frame->bodies[0].supported ? "on" : "off",
            compiler_frame && compiler_frame->bodies[0].supported ? "on" : "off",
            reference_frame && reference_frame->bodies[0].sleeping ? "on" : "off",
            compiler_frame && compiler_frame->bodies[0].sleeping ? "on" : "off",
            reference_frame ? reference_frame->target_children_mask : 0,
            compiler_frame ? compiler_frame->target_children_mask : 0,
            state.headless_control_note ? " | " : "",
            state.headless_control_note ? state.headless_control_note : "");
        SDL_SetWindowTitle(window, title);
        if (!running ||
            !ball_bounce_sim_render3d_draw_collision_scenario_traced(
                renderer, &view, &state, NULL)) {
            running = false;
        } else {
            const BallBounceSimPresentationProofResult proof =
                ball_bounce_sim_app_presentation_present_profile_proof(
                    &presentation, "collision_scenario", profile_name,
                    &proof_stage);
            if (proof == BALL_BOUNCE_SIM_PRESENTATION_PROOF_FAILED)
                running = false;
            else if (proof == BALL_BOUNCE_SIM_PRESENTATION_PROOF_COMPLETE)
                running = false;
        }
    }
    ball_bounce_sim_app_presentation_destroy(&presentation);
    SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid_collision_scenario_visual_3d_free(&state);
    return 0;
}
