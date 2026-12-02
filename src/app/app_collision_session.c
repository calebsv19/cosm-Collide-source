#include "render/ball_ui_painter.h"
#include "control/collision_control_endpoint.h"
#include "app/app_collision_session.h"
#include "app/app_presentation.h"
#include "app/app_session_control.h"
#include "app/collision_workbench_ui.h"
#include "render/ball_bounce_sim_render3d_seeded_compound_room.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef BALL_WORKBENCH_NATIVE_TEST
void ball_workbench_native_before(BallWorkbench *, SDL_Window *,
                                  const BallWorkbenchLayout *);
void ball_workbench_native_after(BallWorkbench *, SDL_Renderer *,
                                 const BallWorkbenchLayout *, BallBounceSimAppPresentation *);
#endif
static int run_owned_session(BallCollisionSession *session,
                             BallSessionError error, bool start_playing,
                             const char *path) {
    BallControl *control = NULL;
    BallControlEndpoint *endpoint = NULL;
    BallWorkbench workbench = {0};
    BallWorkbenchUi ui = {0};
    BallWorkbenchLayout layout = {0};
    BallRender3DViewSummary view = {0};
    BallBounceSimAppPresentation presentation = {0};
    BallRender3DDepthSurface depth = {0};
    SDL_Window *window = NULL;
    SDL_Renderer *renderer = NULL;
    bool depth_ready = false, ui_ready = false, ttf_ready = false;
    int result = 1;
    if (error || !ball_workbench_init(&workbench, session, path) ||
        !ball_bounce_sim_render3d_seeded_compound_room_view_init_for_profile(
            BALL_COLLISION_SESSION_PROFILE, &view) ||
        SDL_Init(SDL_INIT_VIDEO) != 0)
        goto cleanup;
    if (TTF_Init() != 0)
        goto cleanup;
    ttf_ready = true;
    window = SDL_CreateWindow(
        "Ball Bounce Workbench", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        1180, 820,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    if (window && ball_bounce_sim_app_presentation_init(
                      &presentation, window,
                      BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    const char *required = getenv("BALL_BOUNCE_SIM_REQUIRE_VULKAN");
    bool must_vulkan =
        required && (!strcmp(required, "1") || !strcmp(required, "true") ||
                     !strcmp(required, "yes"));
    if (!renderer && !must_vulkan) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        if (window)
            SDL_DestroyWindow(window);
        window = SDL_CreateWindow(
            "Ball Bounce Workbench", SDL_WINDOWPOS_CENTERED,
            SDL_WINDOWPOS_CENTERED, 1180, 820,
            SDL_WINDOW_SHOWN |
                ball_bounce_sim_app_presentation_sdl_fallback_window_flags());
        if (window && ball_bounce_sim_app_presentation_init_sdl_fallback(
                          &presentation, window,
                          BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
            renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    }
    if (!renderer)
        goto cleanup;
    SDL_SetWindowMinimumSize(window, BALL_WB_MIN_WIDTH, BALL_WB_MIN_HEIGHT);
    if (!ball_workbench_ui_init(&ui, presentation.backing_scale))
        goto cleanup;
    ui_ready = true;
    if (start_playing)
        ball_workbench_command(&workbench, BALL_WB_PLAY);
    const char *descriptor = getenv("BALL_BOUNCE_SIM_CONTROL_ENDPOINT");
    if (descriptor && descriptor[0]) {
        control = ball_control_create(session, true, true);
        workbench.cancel_job = ball_control_cancel_active;
        workbench.job_context = control;
        endpoint = ball_control_endpoint_open(control, descriptor);
        if (!endpoint) { fprintf(stderr, "collision_control endpoint admission failed\n"); goto cleanup; }
    }
    uint64_t previous = SDL_GetPerformanceCounter();
    printf("collision_workbench profile=%s seed=%" PRIu64
           " source=owner controls=visible\n",
           workbench.snapshot->profile, workbench.snapshot->seed);
    while (!workbench.leave_requested) {
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            if (depth_ready) {
                ball_render3d_depth_surface_free(&depth);
                depth_ready = false;
            }
        }
        /* SDL resizes its renderer without replacing the canvas. Refresh
         * window metrics for both backends before layout and hit testing. */
        if (!ball_bounce_sim_app_presentation_sync(&presentation))
            goto cleanup;
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
        if (ui.scale != presentation.backing_scale) {
            ball_workbench_ui_destroy(&ui);
            ui_ready = false;
            if (!ball_workbench_ui_init(&ui, presentation.backing_scale))
                goto cleanup;
            ui_ready = true;
        }
        workbench.automation_active = ball_control_active_job(control);
        ball_control_job_message(control, workbench.job_message, sizeof(workbench.job_message));
        ball_workbench_refresh(&workbench);
        ball_workbench_layout(&workbench, presentation.logical_width,
                              presentation.logical_height, &layout);
#ifdef BALL_WORKBENCH_NATIVE_TEST
        ball_workbench_native_before(&workbench, window, &layout);
#endif
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT ||
                (event.type == SDL_WINDOWEVENT &&
                 event.window.event == SDL_WINDOWEVENT_CLOSE))
                ball_workbench_command(&workbench, BALL_WB_QUIT);
            else
                ball_workbench_ui_event(&ui, &workbench, window, &layout,
                                        &event);
            ball_workbench_layout(&workbench, presentation.logical_width,
                                  presentation.logical_height, &layout);
        }
        if (workbench.leave_requested)
            break;
        if (control) {
            ball_control_set_modal(control,workbench.modal != BALL_WB_NO_MODAL || workbench.stl.open || workbench.stl.pending);
            ball_control_endpoint_poll(endpoint);
            ball_control_service(control);
            workbench.automation_active = ball_control_active_job(control);
            ball_control_job_message(control, workbench.job_message, sizeof(workbench.job_message));
        }
        /* A resize may arrive during event handling. Re-enter the lifecycle
         * above before drawing: depth textures belong to the old canvas and
         * must be released before the backend replaces that renderer. */
        int logical_width, logical_height;
        SDL_GetWindowSize(window, &logical_width, &logical_height);
        if (logical_width != presentation.logical_width ||
            logical_height != presentation.logical_height ||
            ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation))
            continue;
        uint64_t now = SDL_GetPerformanceCounter();
        double frequency = (double)SDL_GetPerformanceFrequency();
        double elapsed =
            frequency > 0 ? (double)(now - previous) / frequency : 0;
        previous = now;
        if (!ball_control_active_job(control) && !workbench.status.faulted &&
            !workbench.stl.open && !workbench.stl.pending && workbench.modal == BALL_WB_NO_MODAL) {
            BallSessionError advanced =
                ball_collision_session_advance(session, elapsed);
            if (advanced) {
                error = advanced;
                ball_workbench_message(
                    &workbench, true,
                    ball_collision_session_error_name(advanced));
            }
        }
        ball_workbench_refresh(&workbench);
        ball_workbench_layout(&workbench, presentation.logical_width,
                              presentation.logical_height, &layout);
        const float scale = presentation.backing_scale;
        ball_ui_painter_begin(renderer,layout.width,layout.height);
        if (!workbench.stl.open) {
            SDL_Rect scene = {(int)lround(layout.scene.x * scale),
                              (int)lround(layout.scene.y * scale),
                              (int)lround(layout.scene.w * scale),
                              (int)lround(layout.scene.h * scale)};
            if (scene.w <= 0 || scene.h <= 0)
                goto cleanup;
            if (!depth_ready) {
                if (!ball_render3d_depth_surface_init(&depth, renderer, scene.w,
                                                      scene.h))
                    goto cleanup;
                depth_ready = true;
            } else if (!ball_render3d_depth_surface_resize(&depth, renderer,
                                                           scene.w, scene.h))
                goto cleanup;
            if (!ball_render3d_view_summary_resize(&view, scene.w, scene.h))
                goto cleanup;
            view.wireframe_only = workbench.wireframe;
            SDL_RenderSetScale(renderer, 1, 1);
            SDL_RenderSetViewport(renderer, &scene);
            if (!ball_bounce_sim_render3d_draw_session_snapshot(
                    renderer, &view, workbench.snapshot, &depth, NULL))
                goto cleanup;
            SDL_RenderSetViewport(renderer, NULL);
        }
        SDL_RenderSetScale(renderer, scale, scale);
        if (!ball_workbench_ui_draw(&ui, &workbench, renderer, window, &layout))
            goto cleanup;
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation))
            continue;
#ifdef BALL_WORKBENCH_NATIVE_TEST
        /* Capture the drawn backbuffer before SDL swaps/discards it. */
        ball_workbench_native_after(&workbench, renderer, &layout, &presentation);
#endif
        if (!ball_bounce_sim_app_presentation_present(&presentation))
            goto cleanup;
        char title[256];
        snprintf(title, sizeof(title),
                 "Ball Bounce Workbench | %s | tick %" PRIu64 " | %s",
                 workbench.status.faulted  ? "FAULTED"
                 : workbench.status.paused ? "paused"
                                           : "running",
                 workbench.snapshot->tick,
                 workbench.snapshot->document_dirty ? "unsaved input"
                                                    : "saved input");
        if (workbench.stl.open)
            snprintf(title,sizeof(title),"Ball Bounce Workbench | STL inspection | %s",workbench.stl.name);
        SDL_SetWindowTitle(window, title);
        SDL_Delay(8);
    }
    if (workbench.return_to_picker)
        ball_bounce_sim_app_session_record_escape();
    result = 0;
cleanup:
    ball_control_endpoint_close(endpoint);
    ball_control_destroy(control);
    if (result)
        fprintf(stderr, "collision_workbench failed: %s SDL=%s\n",
                ball_collision_session_error_name(error), SDL_GetError());
    SDL_StopTextInput();
    if (ui_ready)
        ball_workbench_ui_destroy(&ui);
    if (depth_ready)
        ball_render3d_depth_surface_free(&depth);
    ball_bounce_sim_app_presentation_destroy(&presentation);
    if (window)
        SDL_DestroyWindow(window);
    if (ttf_ready)
        TTF_Quit();
    SDL_Quit();
    ball_workbench_destroy(&workbench);
    ball_collision_session_destroy(session);
    return result;
}
int run_collision_session_app(const char *root, uint64_t seed) {
    const BallSessionConfig config = {root, BALL_COLLISION_SESSION_PROFILE,
                                      seed};
    BallCollisionSession *s = NULL;
    BallSessionError e = ball_collision_session_create(&config, &s);
    return run_owned_session(s, e, true, NULL);
}
int run_collision_document_app(const char *root, const char *path) {
    BallCollisionSession *s = NULL;
    BallSessionError e = ball_collision_document_load(root, path, &s);
    return run_owned_session(s, e, false, path);
}
