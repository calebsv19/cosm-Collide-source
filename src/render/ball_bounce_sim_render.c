// SPDX-License-Identifier: Apache-2.0

#include "render/ball_bounce_sim_render.h"
#include "render/ball_bounce_sim_viewport.h"
#include "render/ball_ui_painter.h"

#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <string.h>

static void draw_filled_circle(SDL_Renderer* renderer, int center_x, int center_y, int radius_px) {
    ball_ui_painter_circle(renderer, center_x, center_y, radius_px);
}

static void world_to_screen(
    const SDL_Rect* room,
    double pixels_per_meter,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = room->x + (int)(point_m.x * pixels_per_meter + 0.5);
    *out_y = room->y + room->h - (int)(point_m.y * pixels_per_meter + 0.5);
}

static void draw_rigid_box(
    SDL_Renderer* renderer,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidBody2D* body) {
    if (renderer == NULL ||
        room == NULL ||
        body == NULL ||
        body->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return;
    }

    const double half_width = body->id == BALL_RIGID_RUNTIME_BODY_BOX
        ? BALL_RIGID_RUNTIME_BOX_HALF_WIDTH_M
        : body->shape.data.box.half_width_m;
    const double half_height = body->id == BALL_RIGID_RUNTIME_BODY_BOX
        ? BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M
        : body->shape.data.box.half_height_m;
    const double c = cos(body->angle_rad);
    const double s = sin(body->angle_rad);
    const BallCollisionVec2 local_corners[4] = {
        ball_collision_vec2(-half_width, -half_height),
        ball_collision_vec2(half_width, -half_height),
        ball_collision_vec2(half_width, half_height),
        ball_collision_vec2(-half_width, half_height),
    };
    int screen_x[4];
    int screen_y[4];

    for (int i = 0; i < 4; ++i) {
        const BallCollisionVec2 local = local_corners[i];
        const BallCollisionVec2 world = ball_collision_vec2(
            body->position_m.x + local.x * c - local.y * s,
            body->position_m.y + local.x * s + local.y * c);
        world_to_screen(room, pixels_per_meter, world, &screen_x[i], &screen_y[i]);
    }

    SDL_SetRenderDrawColor(renderer, 245, 226, 116, 255);
    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        ball_ui_painter_line(renderer, screen_x[i], screen_y[i], screen_x[next], screen_y[next]);
    }

    const BallCollisionVec2 facing = ball_collision_vec2(
        body->position_m.x + half_width * c,
        body->position_m.y + half_width * s);
    int center_x;
    int center_y;
    int facing_x;
    int facing_y;
    world_to_screen(room, pixels_per_meter, body->position_m, &center_x, &center_y);
    world_to_screen(room, pixels_per_meter, facing, &facing_x, &facing_y);
    ball_ui_painter_line(renderer, center_x, center_y, facing_x, facing_y);
}

static void draw_rigid_polygon(
    SDL_Renderer* renderer,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidBody2D* body) {
    if (renderer == NULL ||
        room == NULL ||
        body == NULL ||
        body->shape.kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON ||
        body->shape.data.polygon.vertex_count <= 0 ||
        body->shape.data.polygon.vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return;
    }

    int screen_x[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int screen_y[BALL_COLLISION_MAX_POLYGON_VERTICES];
    for (int i = 0; i < body->shape.data.polygon.vertex_count; ++i) {
        const BallCollisionVec2 local = body->shape.data.polygon.vertices[i];
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(
            local,
            body->position_m,
            body->angle_rad);
        world_to_screen(room, pixels_per_meter, world, &screen_x[i], &screen_y[i]);
    }

    SDL_SetRenderDrawColor(renderer, 118, 228, 204, 255);
    for (int i = 0; i < body->shape.data.polygon.vertex_count; ++i) {
        const int next = (i + 1) % body->shape.data.polygon.vertex_count;
        ball_ui_painter_line(renderer, screen_x[i], screen_y[i], screen_x[next], screen_y[next]);
    }

    BallCollisionVec2 local_centroid = {0};
    if (ball_collision_geometry_polygon_centroid(
            body->shape.data.polygon.vertices,
            body->shape.data.polygon.vertex_count,
            &local_centroid)) {
        const BallCollisionVec2 center = ball_collision_geometry_transform_point(
            local_centroid,
            body->position_m,
            body->angle_rad);
        const BallCollisionVec2 facing = ball_collision_geometry_transform_point(
            ball_collision_vec2(local_centroid.x + 0.65, local_centroid.y),
            body->position_m,
            body->angle_rad);
        int center_x;
        int center_y;
        int facing_x;
        int facing_y;
        world_to_screen(room, pixels_per_meter, center, &center_x, &center_y);
        world_to_screen(room, pixels_per_meter, facing, &facing_x, &facing_y);
        ball_ui_painter_line(renderer, center_x, center_y, facing_x, facing_y);
    }
}

static void draw_rigid_compound(
    SDL_Renderer* renderer,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidRuntime2D* runtime) {
    if (renderer == NULL ||
        room == NULL ||
        runtime == NULL ||
        !runtime->has_compound_body ||
        !ball_collision_compound_shape_validate(&runtime->compound_shape)) {
        return;
    }

    const double c = cos(runtime->compound_angle_rad);
    const double s = sin(runtime->compound_angle_rad);
    SDL_SetRenderDrawColor(renderer, 238, 142, 92, 255);
    for (int i = 0; i < runtime->compound_shape.part_count; ++i) {
        const BallCollisionShape2D* part = &runtime->compound_shape.parts[i].shape;
        const BallCollisionVec2 rotated_offset = ball_collision_vec2(
            part->offset_m.x * c - part->offset_m.y * s,
            part->offset_m.x * s + part->offset_m.y * c);
        const BallCollisionVec2 part_position = ball_collision_vec2(
            runtime->compound_position_m.x + rotated_offset.x,
            runtime->compound_position_m.y + rotated_offset.y);

        if (part->kind == BALL_COLLISION_SHAPE_CIRCLE) {
            int center_x;
            int center_y;
            int radius_px = (int)(part->data.circle.radius_m * pixels_per_meter + 0.5);
            if (radius_px < 3) {
                radius_px = 3;
            }
            world_to_screen(room, pixels_per_meter, part_position, &center_x, &center_y);
            draw_filled_circle(renderer, center_x, center_y, radius_px);
        } else {
            BallRigidBody2D body = {0};
            body.id = BALL_RIGID_RUNTIME_BODY_COMPOUND;
            body.shape = *part;
            body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
            body.position_m = part_position;
            body.angle_rad = runtime->compound_angle_rad;
            if (part->kind == BALL_COLLISION_SHAPE_BOX) {
                draw_rigid_box(renderer, room, pixels_per_meter, &body);
            } else if (part->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
                draw_rigid_polygon(renderer, room, pixels_per_meter, &body);
            }
            SDL_SetRenderDrawColor(renderer, 238, 142, 92, 255);
        }
    }
}

static void draw_random_scene_feedback_strip(
    SDL_Renderer* renderer,
    const SDL_Rect* room,
    const BallRigidRandomSceneRuntime2D* runtime) {
    if (renderer == NULL || room == NULL || runtime == NULL) {
        return;
    }

    SDL_Rect strip = {
        room->x,
        room->y >= 18 ? room->y - 18 : 2,
        room->w,
        10,
    };
    SDL_SetRenderDrawColor(renderer, 28, 33, 41, 255);
    ball_ui_painter_fill_current(renderer, &strip);

    int substeps = runtime->last_adaptive_substeps;
    if (substeps < 1) {
        substeps = 1;
    }
    if (substeps > BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS) {
        substeps = BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS;
    }

    SDL_Rect adaptive = strip;
    adaptive.w = (strip.w * substeps) / BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS;
    if (adaptive.w < 2) {
        adaptive.w = 2;
    }
    if (substeps >= BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS) {
        SDL_SetRenderDrawColor(renderer, 232, 86, 86, 255);
    } else if (substeps >= 4) {
        SDL_SetRenderDrawColor(renderer, 236, 181, 74, 255);
    } else {
        SDL_SetRenderDrawColor(renderer, 86, 196, 124, 255);
    }
    ball_ui_painter_fill_current(renderer, &adaptive);

    if (runtime->current_toi_frame.used_toi) {
        SDL_Rect toi = {strip.x, strip.y + 12, strip.w / 2, 4};
        SDL_SetRenderDrawColor(renderer, 78, 188, 238, 255);
        ball_ui_painter_fill_current(renderer, &toi);
    }
    if (runtime->current_toi_frame.fallback_used) {
        SDL_Rect fallback = {strip.x + strip.w / 2, strip.y + 12, strip.w / 2, 4};
        SDL_SetRenderDrawColor(renderer, 204, 112, 220, 255);
        ball_ui_painter_fill_current(renderer, &fallback);
    }
    if (runtime->exact_ccd_visual_policy_enabled) {
        const int exact_w = runtime->exact_ccd_attempt_frame_count > 0
            ? (strip.w * runtime->exact_ccd_solve_frame_count) / runtime->exact_ccd_attempt_frame_count
            : 0;
        SDL_Rect exact = {strip.x, strip.y + 18, exact_w > 2 ? exact_w : 2, 4};
        SDL_SetRenderDrawColor(renderer, 42, 220, 190, 255);
        ball_ui_painter_fill_current(renderer, &exact);

        if (runtime->exact_ccd_proxy_fallback_frame_count > 0) {
            SDL_Rect fallback = {strip.x + strip.w - 16, strip.y + 18, 8, 4};
            SDL_SetRenderDrawColor(renderer, 236, 181, 74, 255);
            ball_ui_painter_fill_current(renderer, &fallback);
        }
        if (runtime->exact_ccd_miss_frame_count > 0) {
            SDL_Rect miss = {strip.x + strip.w - 8, strip.y + 18, 8, 4};
            SDL_SetRenderDrawColor(renderer, 255, 66, 66, 255);
            ball_ui_painter_fill_current(renderer, &miss);
        }
    }
    if (runtime->feedback_slowdown_event_count > 0) {
        SDL_Rect slowdown = {strip.x + strip.w - 8, strip.y, 8, 16};
        SDL_SetRenderDrawColor(renderer, 255, 66, 66, 255);
        ball_ui_painter_fill_current(renderer, &slowdown);
    }
}

void ball_bounce_sim_render_derive_phase(const AppShell* app,
                                         const WorldState* world,
                                         BallBounceSimRenderFrame* out_frame) {
    ball_bounce_sim_render_derive_phase_for_viewport(
        app, world, WINDOW_WIDTH, WINDOW_HEIGHT, out_frame);
}

void ball_bounce_sim_render_derive_phase_for_viewport(const AppShell* app,
                                                      const WorldState* world,
                                                      int viewport_width_px,
                                                      int viewport_height_px,
                                                      BallBounceSimRenderFrame* out_frame) {
    BallBounceSimViewportFit fit;
    if (!out_frame) {
        return;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    if (!app || !world) {
        return;
    }

    if (!ball_bounce_sim_viewport_fit(viewport_width_px, viewport_height_px,
                                      ROOM_MARGIN_PX, world->room_width_m,
                                      world->room_height_m, &fit)) return;
    out_frame->room = fit.room;
    out_frame->pixels_per_meter = fit.pixels_per_meter;
    out_frame->frame_index = app->frame_index;
    out_frame->ball_count = world->ball_count;
    out_frame->rigid_runtime_render_mode = app->rigid_runtime_render_mode;

    if (app->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
        out_frame->rigid_runtime_ready = ball_rigid_runtime_init_compound_from_world_state(
            &out_frame->rigid_runtime,
            world);
    } else if (app->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON) {
        out_frame->rigid_runtime_ready = ball_rigid_runtime_init_polygon_from_world_state(
            &out_frame->rigid_runtime,
            world);
    } else if (app->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_BOX) {
        out_frame->rigid_runtime_ready = ball_rigid_runtime_init_from_world_state(
            &out_frame->rigid_runtime,
            world);
    }
}

void ball_bounce_sim_render_submit_phase(SDL_Renderer* renderer,
                                         const WorldState* world,
                                         const BallBounceSimRenderFrame* frame,
                                         BallBounceSimRenderDiagnostics* diagnostics) {
    if (!renderer || !world || !frame) {
        return;
    }

    const Uint8 shade = (Uint8)(24 + (frame->frame_index % 32));

    SDL_SetRenderDrawColor(renderer, 12, 16, 22, 255);
    ball_ui_painter_begin_canvas(renderer);
    ball_ui_painter_clear_current(renderer);

    SDL_SetRenderDrawColor(renderer, shade, (Uint8)(shade + 12), (Uint8)(shade + 20), 255);
    ball_ui_painter_border_current(renderer, &frame->room);

    for (int i = 0; i < world->ball_count; ++i) {
        const BallState* ball = &world->balls[i];
        const int center_x = frame->room.x + (int)(ball->position_x_m * frame->pixels_per_meter);
        const int center_y = frame->room.y + frame->room.h - (int)(ball->position_y_m * frame->pixels_per_meter);
        int radius_px = (int)(ball->radius_m * frame->pixels_per_meter);

        if (radius_px < 4) {
            radius_px = 4;
        }

        SDL_SetRenderDrawColor(renderer, ball->color_r, ball->color_g, ball->color_b, 255);
        draw_filled_circle(renderer, center_x, center_y, radius_px);
    }

    if (frame->rigid_runtime_ready) {
        if (frame->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
            draw_rigid_compound(renderer, &frame->room, frame->pixels_per_meter, &frame->rigid_runtime);
        }
        for (int i = 0; i < frame->rigid_runtime.world.body_count; ++i) {
            if (frame->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_BOX &&
                frame->rigid_runtime.world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_BOX) {
                draw_rigid_box(renderer, &frame->room, frame->pixels_per_meter, &frame->rigid_runtime.world.bodies[i]);
                break;
            }
            if (frame->rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON &&
                frame->rigid_runtime.world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_POLYGON) {
                draw_rigid_polygon(renderer, &frame->room, frame->pixels_per_meter, &frame->rigid_runtime.world.bodies[i]);
                break;
            }
        }
    }

    SDL_RenderPresent(renderer);

    if (diagnostics) {
        diagnostics->frames_submitted++;
        diagnostics->balls_submitted += (unsigned int)world->ball_count;
        if (frame->rigid_runtime_ready) {
            diagnostics->rigid_bodies_submitted += (unsigned int)frame->rigid_runtime.world.body_count;
        }
    }
}

void ball_bounce_sim_render_submit_random_scene(
    SDL_Renderer* renderer,
    const BallRigidRandomSceneRuntime2D* runtime,
    BallBounceSimRenderDiagnostics* diagnostics) {
    if (renderer == NULL || runtime == NULL || runtime->scene.body_count <= 0) {
        return;
    }

    int viewport_width = WINDOW_WIDTH;
    int viewport_height = WINDOW_HEIGHT;
    BallBounceSimViewportFit fit;
    SDL_GetRendererOutputSize(renderer, &viewport_width, &viewport_height);
    if (!ball_bounce_sim_viewport_fit(viewport_width, viewport_height,
                                      ROOM_MARGIN_PX,
                                      runtime->scene.config.room_width_m,
                                      runtime->scene.config.room_height_m,
                                      &fit)) return;
    const SDL_Rect room = fit.room;
    const double pixels_per_meter = fit.pixels_per_meter;
    const Uint8 shade = (Uint8)(36 + (runtime->frame_index % 24));

    SDL_SetRenderDrawColor(renderer, 10, 13, 18, 255);
    ball_ui_painter_begin_canvas(renderer);
    ball_ui_painter_clear_current(renderer);

    SDL_SetRenderDrawColor(renderer, shade, (Uint8)(shade + 18), (Uint8)(shade + 30), 255);
    ball_ui_painter_border_current(renderer, &room);

    for (int i = 0; i < runtime->scene.body_count; ++i) {
        const BallRigidBody2D* body = &runtime->bodies[i];
        if (runtime->scene.bodies[i].compound_part_count > 0) {
            SDL_SetRenderDrawColor(renderer, 238, 142, 92, 255);
        } else {
            SDL_SetRenderDrawColor(renderer, 118, 228, 204, 255);
        }
        draw_rigid_box(renderer, &room, pixels_per_meter, body);
    }

    draw_random_scene_feedback_strip(renderer, &room, runtime);

    SDL_RenderPresent(renderer);

    if (diagnostics) {
        diagnostics->frames_submitted++;
        diagnostics->rigid_bodies_submitted += (unsigned int)runtime->scene.body_count;
    }
}
