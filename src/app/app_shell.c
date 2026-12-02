// SPDX-License-Identifier: Apache-2.0

#include <SDL2/SDL.h>
#include <stdbool.h>

#include "app/app_shell_state.h"
#include "app/app_session_control.h"
#include "app/app_shell.h"
#include "app/ball_bounce_sim_types.h"
#include "input/ball_bounce_sim_input_routing.h"
#include "render/ball_bounce_sim_render.h"
#include "scenario/scenario_catalog.h"
#include "sim/simulation_core.h"

#include "core_sim.h"

#include <stdio.h>

enum {
    BALL_BOUNCE_SIM_CORE_SIM_PASS_WORLD_STEP = 1
};

static bool app_shell_core_sim_tick(void* user_context,
                                    const CoreSimTickContext* tick,
                                    CoreSimPassOutcome* outcome) {
    WorldState* world = (WorldState*)user_context;

    (void)tick;
    if (!world) {
        if (outcome) {
            outcome->status = CORE_SIM_STATUS_INVALID_ARGUMENT;
            outcome->message = "missing world";
        }
        return false;
    }

    world_run_fixed_tick(world);
    return true;
}

static bool app_shell_init(AppShell* app) {
    CoreSimStepPolicy policy;

    app->running = true;
    app->requested_reset = false;
    app->scenario_index = 0;
    app->frame_index = 0;
    app->rigid_runtime_render_mode = BALL_RIGID_RUNTIME_RENDER_OFF;
    app->accumulator_seconds = 0.0;
    app->last_counter = SDL_GetPerformanceCounter();
    app->input_diagnostics = (BallBounceSimInputDiagnostics){0};

    core_sim_step_policy_defaults(&policy);
    policy.fixed_dt_seconds = 1.0 / (double)FIXED_TICK_HZ;
    policy.max_ticks_per_frame = 1024u;
    policy.drop_excess_accumulator_on_clamp = false;
    if (!core_sim_loop_init(&app->sim_loop, &policy)) {
        return false;
    }
    core_sim_loop_set_paused(&app->sim_loop, false);
    return true;
}

static void app_shell_poll(AppShell* app) {
    SDL_Event ev;

    while (SDL_PollEvent(&ev)) {
        BallBounceSimInputEventRaw raw;
        BallBounceSimInputEventNormalized normalized;
        BallBounceSimInputRouteResult route;
        BallBounceSimInputInvalidationResult invalidation;

        if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_ESCAPE)
            ball_bounce_sim_app_session_record_escape();
        ball_bounce_sim_input_intake(&ev, (uint64_t)app->frame_index, &raw);
        ball_bounce_sim_input_normalize(&raw, &normalized);
        ball_bounce_sim_input_route(app, &normalized, &route);
        ball_bounce_sim_input_invalidate(&normalized, &route, &invalidation);
        ball_bounce_sim_input_diagnostics_record(
            &app->input_diagnostics,
            &raw,
            &normalized,
            &route,
            &invalidation);
    }
}

static void app_shell_tick(AppShell* app, WorldState* world) {
    const Uint64 current_counter = SDL_GetPerformanceCounter();
    const Uint64 delta_counter = current_counter - app->last_counter;
    const double frequency = (double)SDL_GetPerformanceFrequency();
    const double frame_seconds = frequency > 0.0 ? (double)delta_counter / frequency : 0.0;
    CoreSimPassDescriptor step_pass = {
        .pass_id = BALL_BOUNCE_SIM_CORE_SIM_PASS_WORLD_STEP,
        .name = "world_run_fixed_tick",
        .run = app_shell_core_sim_tick,
    };
    CoreSimPassOrder pass_order = {
        .passes = &step_pass,
        .pass_count = 1u,
    };
    CoreSimFrameRequest frame_request;
    CoreSimFrameOutcome frame_outcome;

    app->last_counter = current_counter;

    if (ball_bounce_sim_app_shell_consume_reset(app)) {
        world_reset(world, app->scenario_index);
        world_set_wall_solver_mode(world, app->wall_solver_mode);
    }

    frame_request.frame_dt_seconds = frame_seconds;
    frame_request.user_context = world;
    frame_request.pass_order = &pass_order;
    frame_outcome = core_sim_loop_advance(&app->sim_loop, &frame_request);
    if (frame_outcome.status != CORE_SIM_STATUS_OK) {
        fprintf(stderr,
                "core_sim frame step failed: %s\n",
                frame_outcome.message ? frame_outcome.message : core_sim_status_name(frame_outcome.status));
        app->running = false;
        return;
    }

    app->frame_index += (int)frame_outcome.ticks_executed;
    app->accumulator_seconds = app->sim_loop.accumulator_seconds;
}

static void app_shell_draw(SDL_Renderer* renderer,
                           const AppShell* app,
                           const WorldState* world,
                           BallBounceSimRenderDiagnostics* diagnostics) {
    BallBounceSimRenderFrame frame;
    int viewport_width = WINDOW_WIDTH;
    int viewport_height = WINDOW_HEIGHT;

    SDL_GetRendererOutputSize(renderer, &viewport_width, &viewport_height);
    ball_bounce_sim_render_derive_phase_for_viewport(
        app, world, viewport_width, viewport_height, &frame);
    if (diagnostics) {
        diagnostics->frames_derived++;
    }
    ball_bounce_sim_render_submit_phase(renderer, world, &frame, diagnostics);
}

int run_sdl_app(int scenario_index, int wall_solver_mode, int rigid_runtime_render_mode) {
    SDL_Window* window = NULL;
    SDL_Renderer* renderer = NULL;
    AppShell app;
    BallBounceSimRenderDiagnostics render_diagnostics = {0};
    const ScenarioSeed* scenario = scenario_seed_at(scenario_index);
    WorldState world;
    char window_title[160];

    if (!scenario) {
        fprintf(stderr, "Scenario lookup failed for index %d\n", scenario_index);
        return 1;
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    snprintf(window_title, sizeof(window_title), "ball_bounce_sim - %s", scenario->name);

    window = SDL_CreateWindow(window_title,
                              SDL_WINDOWPOS_CENTERED,
                              SDL_WINDOWPOS_CENTERED,
                              WINDOW_WIDTH,
                              WINDOW_HEIGHT,
                              SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    if (!window) {
        fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    SDL_SetWindowMinimumSize(window, 480, 320);

    renderer = SDL_CreateRenderer(window,
                                  -1,
                                  SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!renderer) {
        fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    if (!app_shell_init(&app)) {
        fprintf(stderr, "core_sim loop init failed\n");
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    app.scenario_index = scenario_index;
    app.wall_solver_mode = wall_solver_mode;
    app.rigid_runtime_render_mode = rigid_runtime_render_mode;
    world_reset(&world, scenario_index);
    world_set_wall_solver_mode(&world, wall_solver_mode);

    while (app.running) {
        app_shell_poll(&app);
        app_shell_tick(&app, &world);
        app_shell_draw(renderer, &app, &world, &render_diagnostics);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
