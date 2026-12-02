#include "app/app_generated_scene_preset_visual.h"

#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "physics/rigid3d/rigid_generated_scene_preset_visual_3d.h"
#include "render/ball_bounce_sim_render3d_collision_scenario.h"

#include <SDL2/SDL.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

static const char* asset_root(void) {
    const char* root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    return root && root[0] ? root : "assets";
}

static BallRender3DCollisionPairInput3D render_input(
    const BallRigidGeneratedScenePresetVisualState3D* state) {
    return (BallRender3DCollisionPairInput3D){
        .profile_name = state->candidate->profile_id,
        .streams = {
            &state->roles[0].execution.stream,
            &state->roles[1].execution.stream},
        .artifacts = {
            {
                ball_rigid_generated_scene_preset_visual_3d_body_artifact(
                    state, 0, 0),
                ball_rigid_generated_scene_preset_visual_3d_body_artifact(
                    state, 0, 1)},
            {
                ball_rigid_generated_scene_preset_visual_3d_body_artifact(
                    state, 1, 0),
                ball_rigid_generated_scene_preset_visual_3d_body_artifact(
                    state, 1, 1)}},
        .playback_ticks = {
            state->role_playback_ticks[0],
            state->role_playback_ticks[1]},
        .checkpoint_index = state->checkpoint_index,
        .checkpoint_kind =
            ball_rigid_generated_scene_preset_visual_3d_checkpoint_event_kind(
                state)};
}

int run_generated_scene_preset_visual_app(const char* profile_id) {
    BallRigidGeneratedScenePresetVisualState3D state;
    if (!ball_rigid_generated_scene_preset_visual_3d_init(
            profile_id, asset_root(), &state))
        return 1;
    BallRender3DCollisionPairInput3D input = render_input(&state);
    BallRender3DViewSummary view;
    if (!ball_bounce_sim_render3d_collision_pair_view_init(&input, &view)) {
        ball_rigid_generated_scene_preset_visual_3d_free(&state);
        return 1;
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ball_rigid_generated_scene_preset_visual_3d_free(&state);
        return 1;
    }
    BallBounceSimAppPresentation presentation = {0};
    unsigned proof_stage = 0u;
    SDL_Window* window = SDL_CreateWindow(
        state.candidate->title,
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        view.window_width_px, view.window_height_px,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    SDL_Renderer* renderer = NULL;
    if (window && ball_bounce_sim_app_presentation_init(
            &presentation, window,
            BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (!renderer) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_generated_scene_preset_visual_3d_free(&state);
        return 1;
    }
    if (!ball_render3d_view_summary_resize(
            &view, presentation.drawable_width,
            presentation.drawable_height)) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        ball_rigid_generated_scene_preset_visual_3d_free(&state);
        return 1;
    }
    printf("generated_scene_preset_visual profile=%s set_digest=%016" PRIx64
           " source=exact_recorded_stream catalog_route=installed "
           "operator_review=active\n",
           state.candidate->profile_id,
           ball_rigid_generated_scene_preset_candidate_set_3d_digest());
    bool running = true;
    bool playing = false;
    uint64_t previous_counter = SDL_GetPerformanceCounter();
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT)
                running = false;
            else if (event.type == SDL_KEYDOWN) {
                switch (event.key.keysym.sym) {
                    case SDLK_ESCAPE:
                        ball_bounce_sim_app_session_record_escape();
                        running = false;
                        break;
                    case SDLK_SPACE:
                        playing = !playing;
                        break;
                    case SDLK_LEFT:
                        playing = false;
                        ball_rigid_generated_scene_preset_visual_3d_set_playback_tick(
                            &state, state.playback_tick - 1.0);
                        break;
                    case SDLK_RIGHT:
                        playing = false;
                        ball_rigid_generated_scene_preset_visual_3d_set_playback_tick(
                            &state, state.playback_tick + 1.0);
                        break;
                    case SDLK_UP:
                        playing = false;
                        if (state.checkpoint_index + 1 <
                            state.checkpoint_count)
                            ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
                                &state, state.checkpoint_index + 1);
                        break;
                    case SDLK_DOWN:
                        playing = false;
                        if (state.checkpoint_index > 0)
                            ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
                                &state, state.checkpoint_index - 1);
                        break;
                    case SDLK_r:
                        ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
                            &state, 0);
                        playing = false;
                        break;
                    default:
                        break;
                }
            }
        }
        const uint64_t now = SDL_GetPerformanceCounter();
        const double elapsed =
            (double)(now - previous_counter) /
            (double)SDL_GetPerformanceFrequency();
        previous_counter = now;
        if (playing) {
            double tick = state.playback_tick +
                elapsed / state.roles[0].execution.stream.fixed_dt_s;
            if (tick >= (double)state.last_tick) {
                tick = (double)state.last_tick;
                playing = false;
            }
            ball_rigid_generated_scene_preset_visual_3d_set_playback_tick(
                &state, tick);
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
        const BallRigidCollisionVisualFrame3D* reference =
            ball_rigid_generated_scene_preset_visual_3d_frame(&state, 0);
        const BallRigidCollisionVisualFrame3D* compiler =
            ball_rigid_generated_scene_preset_visual_3d_frame(&state, 1);
        char title[1024];
        snprintf(title, sizeof(title),
            "%s | %s | exact ticks R:%llu C:%llu/%llu | checkpoint %zu/%zu "
            "%s | contact R:%s C:%s | behavior R:%s C:%s | "
            "authored reference LEFT / compiler output RIGHT | "
            "up/down checkpoint | arrows tick | SPACE run | R reset",
            state.candidate->title,
            state.candidate->purpose_note,
            (unsigned long long)(reference ? reference->tick : 0),
            (unsigned long long)(compiler ? compiler->tick : 0),
            (unsigned long long)state.last_tick,
            state.checkpoint_index + 1, state.checkpoint_count,
            ball_rigid_generated_scene_preset_visual_3d_checkpoint_label(
                &state),
            reference && reference->contact_active ? "on" : "off",
            compiler && compiler->contact_active ? "on" : "off",
            ball_rigid_generated_scene_behavior_class_3d_name(
                state.roles[0].execution.behavior),
            ball_rigid_generated_scene_behavior_class_3d_name(
                state.roles[1].execution.behavior));
        SDL_SetWindowTitle(window, title);
        input = render_input(&state);
        if (!running ||
            !ball_bounce_sim_render3d_draw_collision_pair_traced(
                renderer, &view, &input, NULL)) {
            running = false;
        } else {
            const BallBounceSimPresentationProofResult proof =
                ball_bounce_sim_app_presentation_present_profile_proof(
                    &presentation, "generated_scene", profile_id,
                    &proof_stage);
            if (proof != BALL_BOUNCE_SIM_PRESENTATION_PROOF_CONTINUE)
                running = false;
        }
    }
    ball_bounce_sim_app_presentation_destroy(&presentation);
    SDL_DestroyWindow(window);
    SDL_Quit();
    ball_rigid_generated_scene_preset_visual_3d_free(&state);
    return 0;
}
