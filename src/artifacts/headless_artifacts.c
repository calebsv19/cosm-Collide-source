// SPDX-License-Identifier: Apache-2.0

#include "artifacts/headless_artifacts.h"

#include <SDL2/SDL.h>

#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_runtime_2d.h"
#include "sim/simulation_core.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>

static Uint32 make_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
    return SDL_MapRGB(format, r, g, b);
}

static void surface_fill_circle(SDL_Surface* surface,
                                int center_x,
                                int center_y,
                                int radius_px,
                                Uint32 color) {
    int dx;

    for (dx = -radius_px; dx <= radius_px; ++dx) {
        int span_sq = radius_px * radius_px - dx * dx;
        int dy = 0;

        while ((dy + 1) * (dy + 1) <= span_sq) {
            dy++;
        }

        {
            int py;
            int px = center_x + dx;

            if (px < 0 || px >= surface->w) {
                continue;
            }

            for (py = center_y - dy; py <= center_y + dy; ++py) {
                Uint32* row;
                if (py < 0 || py >= surface->h) {
                    continue;
                }
                row = (Uint32*)((Uint8*)surface->pixels + py * surface->pitch);
                row[px] = color;
            }
        }
    }
}

static void surface_put_pixel(SDL_Surface* surface, int x, int y, Uint32 color) {
    if (surface == NULL || x < 0 || y < 0 || x >= surface->w || y >= surface->h) {
        return;
    }

    Uint32* row = (Uint32*)((Uint8*)surface->pixels + y * surface->pitch);
    row[x] = color;
}

static void surface_draw_line(SDL_Surface* surface, int x0, int y0, int x1, int y1, Uint32 color) {
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        surface_put_pixel(surface, x0, y0, color);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void surface_world_to_screen(
    const SDL_Rect* room,
    double pixels_per_meter,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = room->x + (int)(point_m.x * pixels_per_meter + 0.5);
    *out_y = room->y + room->h - (int)(point_m.y * pixels_per_meter + 0.5);
}

static void surface_draw_rigid_box(
    SDL_Surface* surface,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidBody2D* body,
    Uint32 color) {
    if (surface == NULL ||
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
        surface_world_to_screen(room, pixels_per_meter, world, &screen_x[i], &screen_y[i]);
    }

    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        surface_draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
    }

    const BallCollisionVec2 facing = ball_collision_vec2(
        body->position_m.x + half_width * c,
        body->position_m.y + half_width * s);
    int center_x;
    int center_y;
    int facing_x;
    int facing_y;
    surface_world_to_screen(room, pixels_per_meter, body->position_m, &center_x, &center_y);
    surface_world_to_screen(room, pixels_per_meter, facing, &facing_x, &facing_y);
    surface_draw_line(surface, center_x, center_y, facing_x, facing_y, color);
}

static void surface_draw_rigid_polygon(
    SDL_Surface* surface,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidBody2D* body,
    Uint32 color) {
    if (surface == NULL ||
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
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(
            body->shape.data.polygon.vertices[i],
            body->position_m,
            body->angle_rad);
        surface_world_to_screen(room, pixels_per_meter, world, &screen_x[i], &screen_y[i]);
    }

    for (int i = 0; i < body->shape.data.polygon.vertex_count; ++i) {
        const int next = (i + 1) % body->shape.data.polygon.vertex_count;
        surface_draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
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
        surface_world_to_screen(room, pixels_per_meter, center, &center_x, &center_y);
        surface_world_to_screen(room, pixels_per_meter, facing, &facing_x, &facing_y);
        surface_draw_line(surface, center_x, center_y, facing_x, facing_y, color);
    }
}

static void surface_draw_rigid_compound(
    SDL_Surface* surface,
    const SDL_Rect* room,
    double pixels_per_meter,
    const BallRigidRuntime2D* runtime,
    Uint32 color) {
    if (surface == NULL ||
        room == NULL ||
        runtime == NULL ||
        !runtime->has_compound_body ||
        !ball_collision_compound_shape_validate(&runtime->compound_shape)) {
        return;
    }

    const double c = cos(runtime->compound_angle_rad);
    const double s = sin(runtime->compound_angle_rad);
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
            surface_world_to_screen(room, pixels_per_meter, part_position, &center_x, &center_y);
            surface_fill_circle(surface, center_x, center_y, radius_px, color);
        } else {
            BallRigidBody2D body = {0};
            body.id = BALL_RIGID_RUNTIME_BODY_COMPOUND;
            body.shape = *part;
            body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
            body.position_m = part_position;
            body.angle_rad = runtime->compound_angle_rad;
            if (part->kind == BALL_COLLISION_SHAPE_BOX) {
                surface_draw_rigid_box(surface, room, pixels_per_meter, &body, color);
            } else if (part->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
                surface_draw_rigid_polygon(surface, room, pixels_per_meter, &body, color);
            }
        }
    }
}

static int ensure_directory_exists(const char* path) {
    char buffer[PATH_MAX];
    size_t len;
    char* cursor;

    if (!path || path[0] == '\0') {
        errno = EINVAL;
        return -1;
    }

    len = strlen(path);
    if (len >= sizeof(buffer)) {
        errno = ENAMETOOLONG;
        return -1;
    }

    memcpy(buffer, path, len + 1);

    for (cursor = buffer + 1; *cursor; ++cursor) {
        if (*cursor == '/') {
            *cursor = '\0';
            if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
                return -1;
            }
            *cursor = '/';
        }
    }

    if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
        return -1;
    }

    return 0;
}

static void print_headless_artifact_errno_failure(const char* stage, const char* path) {
    fprintf(stderr,
            "headless artifact %s failed path=%s error=%s\n",
            stage ? stage : "operation",
            path ? path : "(null)",
            strerror(errno));
}

static int write_summary_json(
    const WorldState* world,
    int tick_count,
    const char* output_path,
    int rigid_runtime_render_mode) {
    FILE* stream = fopen(output_path, "w");
    int i;

    if (!stream) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"headless_artifact\",\n");
    fprintf(stream, "  \"scenario\": \"%s\",\n", world->scenario_name);
    fprintf(stream, "  \"fixed_tick_hz\": %d,\n", FIXED_TICK_HZ);
    fprintf(stream, "  \"ticks\": %d,\n", tick_count);
    if (world->wall_solver_mode == BALL_WALL_SOLVER_FIXTURE) {
        fprintf(stream, "  \"wall_solver\": \"%s\",\n", world_wall_solver_mode_name(world->wall_solver_mode));
    }
    if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_BOX ||
        rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON ||
        rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
        fprintf(stream, "  \"rigid_runtime\": \"%s\",\n", ball_rigid_runtime_render_mode_name(rigid_runtime_render_mode));
        fprintf(
            stream,
            "  \"rigid_runtime_render_source\": \"%s\",\n",
            rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND
                ? "rigid_compound_v1"
                : (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON ? "rigid_polygon_v1" : "rigid_box_v1"));
    }
    fprintf(stream, "  \"solver_substeps\": %d,\n", world->solver_substeps);
    fprintf(stream, "  \"ball_count\": %d,\n", world->ball_count);
    fprintf(stream, "  \"simulation_time_s\": %.6f,\n", world->simulation_time_s);
    fprintf(stream, "  \"total_kinetic_energy_j\": %.6f,\n", world_total_kinetic_energy(world));
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"preview_bmp\": \"preview.bmp\"\n");
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"balls\": [\n");

    for (i = 0; i < world->ball_count; ++i) {
        const BallState* ball = &world->balls[i];

        fprintf(stream, "    {\n");
        fprintf(stream, "      \"index\": %d,\n", i);
        fprintf(stream, "      \"position_x_m\": %.6f,\n", ball->position_x_m);
        fprintf(stream, "      \"position_y_m\": %.6f,\n", ball->position_y_m);
        fprintf(stream, "      \"velocity_x_mps\": %.6f,\n", ball->velocity_x_mps);
        fprintf(stream, "      \"velocity_y_mps\": %.6f,\n", ball->velocity_y_mps);
        fprintf(stream, "      \"kinetic_energy_j\": %.6f\n", ball->kinetic_energy_j);
        fprintf(stream, "    }%s\n", (i + 1) < world->ball_count ? "," : "");
    }

    fprintf(stream, "  ]\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }

    return 0;
}

static int write_preview_bmp(const WorldState* world, const char* output_path, int rigid_runtime_render_mode) {
    SDL_Surface* surface = NULL;
    SDL_Rect available_room = {ROOM_MARGIN_PX,
                               ROOM_MARGIN_PX,
                               WINDOW_WIDTH - (ROOM_MARGIN_PX * 2),
                               WINDOW_HEIGHT - (ROOM_MARGIN_PX * 2)};
    double pixels_per_meter_x = (double)available_room.w / world->room_width_m;
    double pixels_per_meter_y = (double)available_room.h / world->room_height_m;
    double pixels_per_meter = pixels_per_meter_x < pixels_per_meter_y ? pixels_per_meter_x : pixels_per_meter_y;
    int rendered_room_width = (int)(world->room_width_m * pixels_per_meter + 0.5);
    int rendered_room_height = (int)(world->room_height_m * pixels_per_meter + 0.5);
    SDL_Rect room = {
        available_room.x + (available_room.w - rendered_room_width) / 2,
        available_room.y + (available_room.h - rendered_room_height) / 2,
        rendered_room_width,
        rendered_room_height
    };
    int i;
    int save_result;

    surface = SDL_CreateRGBSurfaceWithFormat(0, WINDOW_WIDTH, WINDOW_HEIGHT, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    SDL_FillRect(surface, NULL, make_color(surface->format, 12, 16, 22));
    SDL_FillRect(surface, &room, make_color(surface->format, 24, 36, 44));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    for (i = 0; i < world->ball_count; ++i) {
        const BallState* ball = &world->balls[i];
        int center_x = room.x + (int)(ball->position_x_m * pixels_per_meter);
        int center_y = room.y + room.h - (int)(ball->position_y_m * pixels_per_meter);
        int radius_px = (int)(ball->radius_m * pixels_per_meter);

        if (radius_px < 4) {
            radius_px = 4;
        }

        surface_fill_circle(surface,
                            center_x,
                            center_y,
                            radius_px,
                            make_color(surface->format, ball->color_r, ball->color_g, ball->color_b));
    }

    if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_BOX ||
        rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON ||
        rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
        BallRigidRuntime2D runtime;
        bool runtime_ready = false;
        if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
            runtime_ready = ball_rigid_runtime_init_compound_from_world_state(&runtime, world);
        } else if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON) {
            runtime_ready = ball_rigid_runtime_init_polygon_from_world_state(&runtime, world);
        } else {
            runtime_ready = ball_rigid_runtime_init_from_world_state(&runtime, world);
        }
        if (!runtime_ready) {
            fprintf(stderr, "Rigid runtime preview initialization failed\n");
            if (SDL_MUSTLOCK(surface)) {
                SDL_UnlockSurface(surface);
            }
            SDL_FreeSurface(surface);
            return -1;
        }

        if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_COMPOUND) {
            surface_draw_rigid_compound(
                surface,
                &room,
                pixels_per_meter,
                &runtime,
                make_color(surface->format, 238, 142, 92));
        }

        for (i = 0; i < runtime.world.body_count; ++i) {
            if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_BOX &&
                runtime.world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_BOX) {
                surface_draw_rigid_box(
                    surface,
                    &room,
                    pixels_per_meter,
                    &runtime.world.bodies[i],
                    make_color(surface->format, 245, 226, 116));
                break;
            }
            if (rigid_runtime_render_mode == BALL_RIGID_RUNTIME_RENDER_POLYGON &&
                runtime.world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_POLYGON) {
                surface_draw_rigid_polygon(
                    surface,
                    &room,
                    pixels_per_meter,
                    &runtime.world.bodies[i],
                    make_color(surface->format, 118, 228, 204));
                break;
            }
        }
    }

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);

    if (save_result != 0) {
        fprintf(stderr, "headless artifact write_preview_bmp failed path=%s error=%s\n", output_path, SDL_GetError());
        return -1;
    }

    return 0;
}

int write_headless_artifacts(
    const WorldState* world,
    int tick_count,
    const char* output_dir,
    int rigid_runtime_render_mode) {
    char summary_path[PATH_MAX];
    char preview_path[PATH_MAX];

    if (ensure_directory_exists(output_dir) != 0) {
        print_headless_artifact_errno_failure("ensure_output_dir", output_dir);
        return 1;
    }

    if (snprintf(summary_path, sizeof(summary_path), "%s/summary.json", output_dir) >= (int)sizeof(summary_path)) {
        fprintf(stderr, "headless artifact summary path too long output_dir=%s file=summary.json\n", output_dir);
        return 1;
    }
    if (snprintf(preview_path, sizeof(preview_path), "%s/preview.bmp", output_dir) >= (int)sizeof(preview_path)) {
        fprintf(stderr, "headless artifact preview path too long output_dir=%s file=preview.bmp\n", output_dir);
        return 1;
    }

    if (write_summary_json(world, tick_count, summary_path, rigid_runtime_render_mode) != 0) {
        print_headless_artifact_errno_failure("write_summary_json", summary_path);
        return 1;
    }
    if (write_preview_bmp(world, preview_path, rigid_runtime_render_mode) != 0) {
        return 1;
    }

    return 0;
}
