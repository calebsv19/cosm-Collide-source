// SPDX-License-Identifier: Apache-2.0

#include "app/app_rigid3d_shell.h"
#include "app/app_collision_family.h"
#include "app/app_presentation.h"
#include "app/app_rigid3d_ccd_compare_shell.h"
#include "app/app_collision_scenario_visual.h"
#include "app/app_generated_scene_preset_visual.h"
#include "app/app_imported_compound_lab.h"
#include "app/app_imported_compound_pair_lab.h"
#include "app/app_seeded_compound_room.h"
#include "app/app_seeded_compound_pair.h"
#include "app/app_session_control.h"

#include <SDL2/SDL.h>

#include <stdio.h>
#include <string.h>

#include "physics/rigid3d/rigid_box_box_dynamic_runtime_3d.h"
#include "physics/rigid3d/rigid_box_static_convex_runtime_3d.h"
#include "physics/rigid3d/rigid_convex_pair_runtime_3d.h"
#include "physics/rigid3d/rigid_convex_world_runtime_3d.h"
#include "physics/rigid3d/rigid_obb_body_set_3d.h"
#include "physics/rigid3d/rigid_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_runtime_3d.h"
#include "physics/rigid3d/rigid_mixed_shape_runtime_3d.h"
#include "physics/rigid3d/rigid_multi_sphere_runtime_3d.h"
#include "physics/rigid3d/rigid_imported_compound_lab_3d.h"
#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_3d.h"
#include "physics/rigid3d/rigid_generated_scene_preset_visual_3d.h"
#include "physics/rigid3d/rigid_seeded_compound_room_3d.h"
#include "physics/rigid3d/rigid_seeded_compound_pair_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_rotating_box_runtime_3d.h"
#include "render/ball_bounce_sim_render3d.h"

int run_rigid_3d_view_app(const char* profile_name) {
    if(profile_name&&(!strcmp(profile_name,"multi_sphere_gravity_box_z_up_v2")||!strcmp(profile_name,"box_box_dynamic_bounded_z_up_v2")))
        return ball_collision_family_app(profile_name);
    if (ball_rigid_seeded_compound_pair_3d_profile(profile_name))
        return run_seeded_compound_pair_app(profile_name);
    if (ball_rigid_seeded_compound_room_3d_profile(profile_name))
        return run_seeded_compound_room_app(profile_name);
    if (ball_rigid_generated_scene_preset_visual_3d_profile(profile_name))
        return run_generated_scene_preset_visual_app(profile_name);
    if (ball_rigid_collision_scenario_visual_3d_profile(profile_name))
        return run_collision_scenario_visual_app(profile_name);
    if (ball_rigid3d_imported_compound_pair_lab_profile(profile_name))
        return run_imported_compound_pair_lab_app(profile_name);
    if (ball_rigid3d_imported_compound_lab_profile(profile_name))
        return run_imported_compound_lab_app(profile_name);
    if (profile_name != NULL &&
        strcmp(profile_name, "convex_ccd_visual_compare_v1") == 0)
        return run_rigid_3d_ccd_compare_app(profile_name);
    BallRender3DViewSummary summary;
    BallRender3DFixtureSummary fixture_summary;
    BallRender3DRuntimeBoxSummary runtime_view_summary;
    BallRender3DTwoSphereViewSummary two_sphere_summary;
    BallRigid3DBoundedBoxRuntimeState runtime_state;
    BallRigid3DTwoSphereRuntimeState two_sphere_runtime_state;
    BallRigid3DMultiSphereRuntimeState multi_sphere_runtime_state;
    BallRigid3DMixedShapeRuntimeState mixed_shape_runtime_state;
    BallRigid3DDynamicBoxRuntimeState dynamic_box_runtime_state;
    BallRigid3DSphereDynamicBoxRuntimeState sphere_dynamic_box_runtime_state;
    BallRigid3DRotatingDynamicBoxRuntimeState rotating_dynamic_box_runtime_state;
    BallRigid3DSphereRotatingBoxRuntimeState sphere_rotating_box_runtime_state;
    BallRigid3DBoxBoxDynamicRuntimeState box_box_dynamic_runtime_state;
    BallRigid3DBoxStaticConvexRuntimeState box_static_convex_runtime_state;
    BallRigid3DConvexPairRuntimeState convex_pair_runtime_state;
    BallRigid3DConvexWorldRuntimeState convex_world_runtime_state;
    BallRigid3DObbBodySet3D multi_box_oriented_runtime_state;
    SDL_Window* window = NULL;
    SDL_Renderer* renderer = NULL;
    BallBounceSimAppPresentation presentation = {0};
    unsigned proof_stage = 0u;
    bool running = true;
    const bool show_solver_fixture =
        profile_name != NULL && strcmp(profile_name, "solver_fixture_v1") == 0;
    const bool show_runtime_box =
        profile_name != NULL && strcmp(profile_name, "bounded_box_v1") == 0;
    const bool show_two_sphere =
        profile_name != NULL && strcmp(profile_name, "sphere_sphere_v1") == 0;
    const bool show_two_sphere_runtime =
        profile_name != NULL &&
        (strcmp(profile_name, "two_sphere_box_v1") == 0 ||
            strcmp(profile_name, "two_sphere_glance_box_v1") == 0 ||
            strcmp(profile_name, "two_sphere_gravity_box_v1") == 0);
    const bool show_multi_sphere_runtime =
        profile_name != NULL && strcmp(profile_name, "multi_sphere_gravity_box_v1") == 0;
    const bool show_mixed_shape_runtime =
        profile_name != NULL && strcmp(profile_name, "sphere_box_obstacle_v1") == 0;
    const bool show_dynamic_box_runtime =
        profile_name != NULL && strcmp(profile_name, "dynamic_box_bounded_v1") == 0;
    const bool show_sphere_dynamic_box_runtime =
        profile_name != NULL && strcmp(profile_name, "sphere_dynamic_box_bounded_v1") == 0;
    const bool show_rotating_dynamic_box_runtime =
        profile_name != NULL && strcmp(profile_name, "rotating_dynamic_box_bounded_v1") == 0;
    const bool show_sphere_rotating_box_runtime =
        profile_name != NULL && strcmp(profile_name, "sphere_rotating_box_bounded_v1") == 0;
    const bool show_box_box_dynamic_runtime =
        profile_name != NULL && strcmp(profile_name, "box_box_dynamic_bounded_v1") == 0;
    const bool show_box_static_convex_runtime =
        profile_name != NULL && strcmp(profile_name, "box_static_wedge_bounded_v1") == 0;
    const bool show_convex_pair_runtime = profile_name != NULL && strcmp(profile_name, "convex_pair_bounded_v1") == 0;
    const bool show_convex_world_runtime =
        profile_name != NULL && strcmp(profile_name, "convex_world_mixed_bounded_v1") == 0;
    const bool show_multi_box_oriented_runtime =
        profile_name != NULL && strcmp(profile_name, "multi_box_oriented_bounded_v1") == 0;

    if (show_convex_world_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_convex_world_runtime_state_init(
                profile_name, &convex_world_runtime_state)) return 1;
    } else if (show_convex_pair_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) || !ball_rigid3d_convex_pair_runtime_state_init(profile_name, &convex_pair_runtime_state)) return 1;
    } else if (show_box_static_convex_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) || !ball_rigid3d_box_static_convex_runtime_state_init(profile_name, &box_static_convex_runtime_state)) return 1;
    } else if (show_multi_box_oriented_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_obb_body_set_init_three_box(&multi_box_oriented_runtime_state)) {
            fprintf(stderr, "Rigid 3D multi-box runtime view init failed\n");
            return 1;
        }
    } else if (show_box_box_dynamic_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_box_box_dynamic_runtime_state_init(profile_name, &box_box_dynamic_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D box-box dynamic runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_sphere_rotating_box_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_sphere_rotating_box_runtime_state_init(profile_name, &sphere_rotating_box_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D sphere-rotating-box runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_rotating_dynamic_box_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_rotating_dynamic_box_runtime_state_init(profile_name, &rotating_dynamic_box_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D rotating-dynamic-box runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_sphere_dynamic_box_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_sphere_dynamic_box_runtime_state_init(profile_name, &sphere_dynamic_box_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D sphere-dynamic-box runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_dynamic_box_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_dynamic_box_runtime_state_init(profile_name, &dynamic_box_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D dynamic-box runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_mixed_shape_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_mixed_shape_runtime_state_init(profile_name, &mixed_shape_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D mixed-shape runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_multi_sphere_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_multi_sphere_runtime_state_init(profile_name, &multi_sphere_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D multi-sphere runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_two_sphere_runtime) {
        if (!ball_render3d_view_summary_init("basic_box_v1", &summary) ||
            !ball_rigid3d_two_sphere_runtime_state_init(profile_name, &two_sphere_runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D two-sphere runtime view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
    } else if (show_two_sphere) {
        if (!ball_render3d_two_sphere_view_summary_init(profile_name, &two_sphere_summary)) {
            fprintf(
                stderr,
                "Rigid 3D two-sphere view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
        summary = two_sphere_summary.view;
    } else if (show_runtime_box) {
        if (!ball_render3d_runtime_box_summary_init(profile_name, &runtime_view_summary) ||
            !ball_rigid3d_bounded_box_runtime_state_init(profile_name, &runtime_state)) {
            fprintf(
                stderr,
                "Rigid 3D runtime box view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
        summary = runtime_view_summary.view;
    } else if (show_solver_fixture) {
        if (!ball_render3d_fixture_summary_init(profile_name, &fixture_summary)) {
            fprintf(
                stderr,
                "Rigid 3D fixture view init failed for profile %s\n",
                profile_name != NULL ? profile_name : "(null)");
            return 1;
        }
        summary = fixture_summary.view;
    } else if (!ball_render3d_view_summary_init(profile_name, &summary)) {
        fprintf(stderr, "Rigid 3D view init failed for profile %s\n", profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    window = SDL_CreateWindow(
        "ball_bounce_sim - rigid 3D basic box",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        summary.window_width_px,
        summary.window_height_px,
        SDL_WINDOW_SHOWN | ball_bounce_sim_app_presentation_window_flags());
    if (window == NULL) {
        fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    SDL_SetWindowMinimumSize(window, 560, 380);

    if (ball_bounce_sim_app_presentation_init(
            &presentation, window,
            BALL_BOUNCE_SIM_PRESENTATION_DRAWABLE_COORDINATES))
        renderer = ball_bounce_sim_app_presentation_canvas(&presentation);
    if (renderer == NULL) {
        fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    if (!ball_render3d_view_summary_resize(
            &summary, presentation.drawable_width,
            presentation.drawable_height)) {
        ball_bounce_sim_app_presentation_destroy(&presentation);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    printf(
        "rigid3d_view_sdl profile=%s projection=orthographic_parallel window=%dx%d room=(%.3f,%.3f,%.3f)m fixture=%d runtime_box=%d two_sphere=%d two_sphere_runtime=%d multi_sphere_runtime=%d mixed_shape_runtime=%d dynamic_box_runtime=%d sphere_dynamic_box_runtime=%d rotating_dynamic_box_runtime=%d sphere_rotating_box_runtime=%d box_box_dynamic_runtime=%d convex_world_runtime=%d default_runtime=unchanged\n",
        show_convex_world_runtime ? convex_world_runtime_state.profile_name :
        (show_box_box_dynamic_runtime ? box_box_dynamic_runtime_state.profile_name :
        (show_sphere_rotating_box_runtime ? sphere_rotating_box_runtime_state.profile_name :
        (show_rotating_dynamic_box_runtime ? rotating_dynamic_box_runtime_state.profile_name :
            (show_sphere_dynamic_box_runtime ? sphere_dynamic_box_runtime_state.profile_name :
            (show_dynamic_box_runtime ? dynamic_box_runtime_state.profile_name :
            (show_mixed_shape_runtime ? mixed_shape_runtime_state.profile_name :
            (show_multi_sphere_runtime ? multi_sphere_runtime_state.profile_name :
            (show_two_sphere_runtime ? two_sphere_runtime_state.profile_name :
            (show_two_sphere ? two_sphere_summary.profile_name :
                (show_runtime_box ? runtime_view_summary.profile_name :
                    (show_solver_fixture ? fixture_summary.profile_name : summary.profile_name))))))))))),
        summary.window_width_px,
        summary.window_height_px,
        summary.room_width_m,
        summary.room_height_m,
        summary.room_depth_m,
        show_solver_fixture ? 1 : 0,
        show_runtime_box ? 1 : 0,
        show_two_sphere ? 1 : 0,
        show_two_sphere_runtime ? 1 : 0,
        show_multi_sphere_runtime ? 1 : 0,
        show_mixed_shape_runtime ? 1 : 0,
        show_dynamic_box_runtime ? 1 : 0,
        show_sphere_dynamic_box_runtime ? 1 : 0,
        show_rotating_dynamic_box_runtime ? 1 : 0,
        show_sphere_rotating_box_runtime ? 1 : 0,
        show_box_box_dynamic_runtime ? 1 : 0,
        show_convex_world_runtime ? 1 : 0);

    Uint64 last_counter = SDL_GetPerformanceCounter();
    double accumulator_s = 0.0;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                const SDL_Keycode key = event.key.keysym.sym;
                if (key == SDLK_ESCAPE || key == SDLK_q) {
                    if (key == SDLK_ESCAPE) ball_bounce_sim_app_session_record_escape();
                    running = false;
                }
            }
        }
        if (ball_bounce_sim_app_presentation_canvas_resize_needed(
                &presentation)) {
            if (!ball_bounce_sim_app_presentation_sync(&presentation)) {
                running = false;
            } else {
                renderer = ball_bounce_sim_app_presentation_canvas(
                    &presentation);
                if (!renderer || !ball_render3d_view_summary_resize(
                        &summary, presentation.drawable_width,
                        presentation.drawable_height)) {
                    fprintf(stderr, "Rigid 3D viewport resize failed for %dx%d\n",
                        presentation.drawable_width,
                        presentation.drawable_height);
                    running = false;
                }
            }
        }

        if (show_runtime_box ||
            show_two_sphere_runtime ||
            show_multi_sphere_runtime ||
            show_mixed_shape_runtime ||
            show_dynamic_box_runtime ||
            show_sphere_dynamic_box_runtime ||
            show_rotating_dynamic_box_runtime ||
            show_sphere_rotating_box_runtime ||
        show_box_box_dynamic_runtime || show_box_static_convex_runtime || show_convex_pair_runtime ||
            show_convex_world_runtime || show_multi_box_oriented_runtime) {
            const Uint64 current_counter = SDL_GetPerformanceCounter();
            const double frequency = (double)SDL_GetPerformanceFrequency();
            double elapsed_s = frequency > 0.0 ? (double)(current_counter - last_counter) / frequency : 0.0;
            last_counter = current_counter;
            if (elapsed_s > 0.100) {
                elapsed_s = 0.100;
            }
            accumulator_s += elapsed_s;
            if (show_convex_world_runtime) {
                while (accumulator_s >= convex_world_runtime_state.dt_s) {
                    if (!ball_rigid3d_convex_world_runtime_state_step(
                            &convex_world_runtime_state)) { running = false; break; }
                    accumulator_s -= convex_world_runtime_state.dt_s;
                }
                if (convex_world_runtime_state.frame >= 480 &&
                    !ball_rigid3d_convex_world_runtime_state_init(
                        profile_name, &convex_world_runtime_state)) running = false;
                ball_bounce_sim_render3d_draw_convex_world_runtime(
                    renderer, &summary, &convex_world_runtime_state);
            } else if (show_convex_pair_runtime) {
                while (accumulator_s >= convex_pair_runtime_state.dt_s) { if (!ball_rigid3d_convex_pair_runtime_state_step(&convex_pair_runtime_state)) { running=false; break; } accumulator_s -= convex_pair_runtime_state.dt_s; }
                /* This profile is an operator proof, not a one-shot level:
                 * replay the same bounded 180-frame collision deterministically. */
                if (convex_pair_runtime_state.frame >= 180 &&
                    !ball_rigid3d_convex_pair_runtime_state_init(profile_name, &convex_pair_runtime_state)) {
                    running = false;
                }
                ball_bounce_sim_render3d_draw_convex_pair_runtime(renderer, &summary, &convex_pair_runtime_state);
            } else if (show_box_static_convex_runtime) {
                while (accumulator_s >= box_static_convex_runtime_state.dt_s) { if (!ball_rigid3d_box_static_convex_runtime_state_step(&box_static_convex_runtime_state)) { running=false; break; } accumulator_s -= box_static_convex_runtime_state.dt_s; }
                ball_bounce_sim_render3d_draw_box_static_convex_runtime(renderer, &summary, &box_static_convex_runtime_state);
            } else if (show_multi_box_oriented_runtime) {
                while (accumulator_s >= multi_box_oriented_runtime_state.bodies[0].dt_s) {
                    if (!ball_rigid3d_obb_body_set_step(&multi_box_oriented_runtime_state)) { running = false; break; }
                    accumulator_s -= multi_box_oriented_runtime_state.bodies[0].dt_s;
                }
                ball_bounce_sim_render3d_draw_multi_box_oriented_runtime(renderer, &summary, &multi_box_oriented_runtime_state);
            } else if (show_box_box_dynamic_runtime) {
                while (accumulator_s >= box_box_dynamic_runtime_state.dt_s) {
                    if (!ball_rigid3d_box_box_dynamic_runtime_state_step(&box_box_dynamic_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D box-box dynamic runtime step failed at frame %d\n",
                            box_box_dynamic_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= box_box_dynamic_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_box_box_dynamic_runtime(
                    renderer,
                    &summary,
                    &box_box_dynamic_runtime_state);
            } else if (show_sphere_rotating_box_runtime) {
                while (accumulator_s >= sphere_rotating_box_runtime_state.dt_s) {
                    if (!ball_rigid3d_sphere_rotating_box_runtime_state_step(&sphere_rotating_box_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D sphere-rotating-box runtime step failed at frame %d\n",
                            sphere_rotating_box_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= sphere_rotating_box_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_sphere_rotating_box_runtime(
                    renderer,
                    &summary,
                    &sphere_rotating_box_runtime_state);
            } else if (show_rotating_dynamic_box_runtime) {
                while (accumulator_s >= rotating_dynamic_box_runtime_state.dt_s) {
                    if (!ball_rigid3d_rotating_dynamic_box_runtime_state_step(&rotating_dynamic_box_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D rotating-dynamic-box runtime step failed at frame %d\n",
                            rotating_dynamic_box_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= rotating_dynamic_box_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_rotating_dynamic_box_runtime(
                    renderer,
                    &summary,
                    &rotating_dynamic_box_runtime_state);
            } else if (show_sphere_dynamic_box_runtime) {
                while (accumulator_s >= sphere_dynamic_box_runtime_state.dt_s) {
                    if (!ball_rigid3d_sphere_dynamic_box_runtime_state_step(&sphere_dynamic_box_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D sphere-dynamic-box runtime step failed at frame %d\n",
                            sphere_dynamic_box_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= sphere_dynamic_box_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_sphere_dynamic_box_runtime(
                    renderer,
                    &summary,
                    &sphere_dynamic_box_runtime_state);
            } else if (show_dynamic_box_runtime) {
                while (accumulator_s >= dynamic_box_runtime_state.dt_s) {
                    if (!ball_rigid3d_dynamic_box_runtime_state_step(&dynamic_box_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D dynamic-box runtime step failed at frame %d\n",
                            dynamic_box_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= dynamic_box_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_dynamic_box_runtime(renderer, &summary, &dynamic_box_runtime_state);
            } else if (show_runtime_box) {
                while (accumulator_s >= runtime_state.dt_s) {
                    if (!ball_rigid3d_bounded_box_runtime_state_step(&runtime_state)) {
                        fprintf(stderr, "Rigid 3D runtime box step failed at frame %d\n", runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_runtime_box(renderer, &summary, &runtime_state);
            } else if (show_two_sphere_runtime) {
                while (accumulator_s >= two_sphere_runtime_state.dt_s) {
                    if (!ball_rigid3d_two_sphere_runtime_state_step(&two_sphere_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D two-sphere runtime step failed at frame %d\n",
                            two_sphere_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= two_sphere_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_two_sphere_runtime(renderer, &summary, &two_sphere_runtime_state);
            } else if (show_multi_sphere_runtime) {
                while (accumulator_s >= multi_sphere_runtime_state.dt_s) {
                    if (!ball_rigid3d_multi_sphere_runtime_state_step(&multi_sphere_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D multi-sphere runtime step failed at frame %d\n",
                            multi_sphere_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= multi_sphere_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_multi_sphere_runtime(renderer, &summary, &multi_sphere_runtime_state);
            } else {
                while (accumulator_s >= mixed_shape_runtime_state.dt_s) {
                    if (!ball_rigid3d_mixed_shape_runtime_state_step(&mixed_shape_runtime_state)) {
                        fprintf(
                            stderr,
                            "Rigid 3D mixed-shape runtime step failed at frame %d\n",
                            mixed_shape_runtime_state.frame);
                        running = false;
                        break;
                    }
                    accumulator_s -= mixed_shape_runtime_state.dt_s;
                }
                ball_bounce_sim_render3d_draw_mixed_shape_runtime(renderer, &summary, &mixed_shape_runtime_state);
            }
        } else if (show_two_sphere) {
            ball_bounce_sim_render3d_draw_two_sphere(renderer, &two_sphere_summary);
        } else if (show_solver_fixture) {
            ball_bounce_sim_render3d_draw_solver_fixture(renderer, &fixture_summary);
        } else {
            ball_bounce_sim_render3d_draw_basic_box(renderer, &summary);
        }
        if (running) {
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
