// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid_pair_visual_scene_artifacts.h"

#include <SDL2/SDL.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_generated_pair_visual_scene_2d.h"
#include "physics/rigid2d/rigid_pair_visual_scene_2d.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

enum {
    BALL_RIGID_PAIR_VISUAL_MARGIN_PX = 48,
    BALL_RIGID_PAIR_VISUAL_PANEL_GAP_PX = 32
};

static const double BALL_RIGID_PAIR_VISUAL_PI = 3.14159265358979323846;

typedef struct BallRigidPairVisualViewport2D {
    SDL_Rect room;
    double min_x_m;
    double min_y_m;
    double pixels_per_meter;
} BallRigidPairVisualViewport2D;

static Uint32 make_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
    return SDL_MapRGB(format, r, g, b);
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

static void print_rigid_pair_visual_artifact_errno_failure(const char* stage, const char* path) {
    fprintf(stderr,
            "rigid pair visual scene artifact %s failed path=%s error=%s\n",
            stage ? stage : "operation",
            path ? path : "(null)",
            strerror(errno));
}

static void surface_put_pixel(SDL_Surface* surface, int x, int y, Uint32 color) {
    if (!surface || x < 0 || y < 0 || x >= surface->w || y >= surface->h) {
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

static void surface_draw_rect_outline(SDL_Surface* surface, SDL_Rect rect, Uint32 color) {
    surface_draw_line(surface, rect.x, rect.y, rect.x + rect.w - 1, rect.y, color);
    surface_draw_line(surface, rect.x + rect.w - 1, rect.y, rect.x + rect.w - 1, rect.y + rect.h - 1, color);
    surface_draw_line(surface, rect.x + rect.w - 1, rect.y + rect.h - 1, rect.x, rect.y + rect.h - 1, color);
    surface_draw_line(surface, rect.x, rect.y + rect.h - 1, rect.x, rect.y, color);
}

static void surface_draw_circle_outline(SDL_Surface* surface, int center_x, int center_y, int radius_px, Uint32 color) {
    int previous_x = center_x + radius_px;
    int previous_y = center_y;

    if (radius_px <= 0) {
        surface_put_pixel(surface, center_x, center_y, color);
        return;
    }

    for (int step = 1; step <= 96; ++step) {
        const double theta = (2.0 * BALL_RIGID_PAIR_VISUAL_PI * (double)step) / 96.0;
        const int x = center_x + (int)(cos(theta) * (double)radius_px + (cos(theta) >= 0.0 ? 0.5 : -0.5));
        const int y = center_y + (int)(sin(theta) * (double)radius_px + (sin(theta) >= 0.0 ? 0.5 : -0.5));
        surface_draw_line(surface, previous_x, previous_y, x, y, color);
        previous_x = x;
        previous_y = y;
    }
}

static void world_to_screen(
    const BallRigidPairVisualViewport2D* viewport,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = viewport->room.x + (int)((point_m.x - viewport->min_x_m) * viewport->pixels_per_meter + 0.5);
    *out_y = viewport->room.y + viewport->room.h -
        (int)((point_m.y - viewport->min_y_m) * viewport->pixels_per_meter + 0.5);
}

static void surface_draw_cross(
    SDL_Surface* surface,
    const BallRigidPairVisualViewport2D* viewport,
    BallCollisionVec2 point_m,
    int radius_px,
    Uint32 color) {
    int x;
    int y;
    world_to_screen(viewport, point_m, &x, &y);
    surface_draw_line(surface, x - radius_px, y, x + radius_px, y, color);
    surface_draw_line(surface, x, y - radius_px, x, y + radius_px, color);
}

static void surface_draw_box_shape(
    SDL_Surface* surface,
    const BallRigidPairVisualViewport2D* viewport,
    BallCollisionShape2D shape,
    BallCollisionVec2 body_position_m,
    double body_angle_rad,
    Uint32 color) {
    const BallCollisionVec2 local_corners[4] = {
        ball_collision_vec2(-shape.data.box.half_width_m, -shape.data.box.half_height_m),
        ball_collision_vec2(shape.data.box.half_width_m, -shape.data.box.half_height_m),
        ball_collision_vec2(shape.data.box.half_width_m, shape.data.box.half_height_m),
        ball_collision_vec2(-shape.data.box.half_width_m, shape.data.box.half_height_m),
    };
    const double c = cos(body_angle_rad);
    const double s = sin(body_angle_rad);
    int screen_x[4];
    int screen_y[4];

    for (int i = 0; i < 4; ++i) {
        const BallCollisionVec2 local = ball_collision_vec2(
            local_corners[i].x + shape.offset_m.x,
            local_corners[i].y + shape.offset_m.y);
        const BallCollisionVec2 world = ball_collision_vec2(
            body_position_m.x + local.x * c - local.y * s,
            body_position_m.y + local.x * s + local.y * c);
        world_to_screen(viewport, world, &screen_x[i], &screen_y[i]);
    }

    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        surface_draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
    }
}

static void surface_draw_polygon_shape(
    SDL_Surface* surface,
    const BallRigidPairVisualViewport2D* viewport,
    BallCollisionShape2D shape,
    BallCollisionVec2 body_position_m,
    double body_angle_rad,
    Uint32 color) {
    const int vertex_count = shape.data.polygon.vertex_count;
    BallCollisionVec2 local_vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int screen_x[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int screen_y[BALL_COLLISION_MAX_POLYGON_VERTICES];

    if (vertex_count < 3 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return;
    }

    for (int i = 0; i < vertex_count; ++i) {
        local_vertices[i] = ball_collision_geometry_vec2_add(
            shape.offset_m,
            shape.data.polygon.vertices[i]);
    }
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(
            local_vertices[i],
            body_position_m,
            body_angle_rad);
        world_to_screen(viewport, world, &screen_x[i], &screen_y[i]);
    }
    for (int i = 0; i < vertex_count; ++i) {
        const int next = (i + 1) % vertex_count;
        surface_draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
    }
}

static void surface_draw_compound_shape(
    SDL_Surface* surface,
    const BallRigidPairVisualViewport2D* viewport,
    const BallCollisionCompoundShape2D* compound,
    BallCollisionVec2 body_position_m,
    double body_angle_rad,
    Uint32 color) {
    if (!compound) {
        return;
    }

    for (int i = 0; i < compound->part_count; ++i) {
        BallCollisionShape2D shape = compound->parts[i].shape;
        if (shape.kind == BALL_COLLISION_SHAPE_BOX) {
            surface_draw_box_shape(surface, viewport, shape, body_position_m, body_angle_rad, color);
        } else if (shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
            surface_draw_polygon_shape(surface, viewport, shape, body_position_m, body_angle_rad, color);
        } else if (shape.kind == BALL_COLLISION_SHAPE_CIRCLE) {
            const BallCollisionVec2 world = ball_collision_geometry_transform_point(
                shape.offset_m,
                body_position_m,
                body_angle_rad);
            int x;
            int y;
            int radius_px = (int)(shape.data.circle.radius_m * viewport->pixels_per_meter + 0.5);
            if (radius_px < 3) {
                radius_px = 3;
            }
            world_to_screen(viewport, world, &x, &y);
            surface_draw_circle_outline(surface, x, y, radius_px, color);
        }
    }
}

static void surface_draw_collision_shape(
    SDL_Surface* surface,
    const BallRigidPairVisualViewport2D* viewport,
    BallCollisionShape2D shape,
    BallCollisionVec2 body_position_m,
    double body_angle_rad,
    Uint32 color) {
    if (shape.kind == BALL_COLLISION_SHAPE_BOX) {
        surface_draw_box_shape(surface, viewport, shape, body_position_m, body_angle_rad, color);
    } else if (shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        surface_draw_polygon_shape(surface, viewport, shape, body_position_m, body_angle_rad, color);
    } else if (shape.kind == BALL_COLLISION_SHAPE_CIRCLE) {
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(
            shape.offset_m,
            body_position_m,
            body_angle_rad);
        int x;
        int y;
        int radius_px = (int)(shape.data.circle.radius_m * viewport->pixels_per_meter + 0.5);
        if (radius_px < 3) {
            radius_px = 3;
        }
        world_to_screen(viewport, world, &x, &y);
        surface_draw_circle_outline(surface, x, y, radius_px, color);
    }
}

static int compound_polygon_part_count(const BallCollisionCompoundShape2D* compound) {
    int count = 0;

    if (!compound) {
        return 0;
    }
    for (int i = 0; i < compound->part_count; ++i) {
        if (compound->parts[i].shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
            count++;
        }
    }
    return count;
}

static int write_generated_visual_summary_json(
    const BallRigidGeneratedPairVisualScene2D* scene,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");

    if (!stream) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"rigid_generated_pair_visual_scene\",\n");
    fprintf(stream, "  \"scene\": \"%s\",\n", scene->scene_name);
    fprintf(stream, "  \"runtime_gate\": \"%s\",\n", scene->runtime_gate);
    fprintf(stream, "  \"artifact_profile\": \"%s\",\n", scene->artifact_profile);
    fprintf(stream, "  \"fixture\": \"%s\",\n", scene->fixture_name);
    fprintf(stream, "  \"source_fixture\": \"%s\",\n", scene->source_fixture_name);
    fprintf(stream, "  \"generated_fixture\": \"%s\",\n", scene->generated_fixture_name);
    fprintf(stream, "  \"response_gate\": \"%s\",\n", scene->response_gate);
    fprintf(stream, "  \"visible_body_count\": %d,\n", scene->visible_body_count);
    fprintf(stream, "  \"contact_marker_count\": %d,\n", scene->contact_marker_count);
    fprintf(stream, "  \"compound_part_count\": %d,\n", scene->compound_shape.part_count);
    fprintf(stream, "  \"compound_polygon_part_count\": %d,\n", compound_polygon_part_count(&scene->compound_shape));
    fprintf(stream, "  \"generated_body_id\": %d,\n", scene->response.body_a_pre.id);
    fprintf(stream, "  \"box_body_id\": %d,\n", scene->response.body_b_pre.id);
    fprintf(stream, "  \"selected_part_index\": %d,\n", scene->response.contact_summary.selected_part_index);
    fprintf(stream, "  \"contact_depth_m\": %.6f,\n", scene->response.contact_summary.contact.penetration_depth_m);
    fprintf(stream, "  \"normal_impulse_kg_mps\": %.6f,\n", scene->response.solver_result.normal_impulse_kg_mps);
    fprintf(stream, "  \"kinetic_energy_ratio\": %.6f,\n", scene->response.kinetic_energy_ratio);
    fprintf(stream, "  \"post_separation_m\": %.6f,\n", scene->response.post_separation_m);
    fprintf(stream, "  \"preview_layout\": \"two_panel_before_after_v1\",\n");
    fprintf(stream, "  \"preview_panels\": [\"before_contact\", \"after_response\"],\n");
    fprintf(stream, "  \"drawn_overlays\": [\"before_contact_left_panel\", \"after_response_right_panel\", \"generated_compound_outlines\", \"box_outline\", \"center_of_mass\", \"contact_markers\", \"contact_normal\"],\n");
    fprintf(stream, "  \"color_legend\": {\n");
    fprintf(stream, "    \"before_generated_compound\": \"muted_blue_gray\",\n");
    fprintf(stream, "    \"before_box\": \"muted_slate\",\n");
    fprintf(stream, "    \"after_generated_compound\": \"orange\",\n");
    fprintf(stream, "    \"after_box\": \"yellow\",\n");
    fprintf(stream, "    \"contact\": \"red\",\n");
    fprintf(stream, "    \"center_of_mass\": \"cyan\"\n");
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"preview_bmp\": \"preview.bmp\"\n");
    fprintf(stream, "  }\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_visual_summary_json(
    const BallRigidPairVisualScene2D* scene,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");

    if (!stream) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"rigid_pair_visual_scene\",\n");
    fprintf(stream, "  \"scene\": \"%s\",\n", scene->scene_name);
    fprintf(stream, "  \"runtime_gate\": \"%s\",\n", scene->runtime_gate);
    fprintf(stream, "  \"artifact_profile\": \"%s\",\n", scene->artifact_profile);
    fprintf(stream, "  \"fixture\": \"%s\",\n", scene->fixture_name);
    fprintf(stream, "  \"response_gates\": \"%s\",\n", scene->response_gate_set);
    fprintf(stream, "  \"visible_body_count\": %d,\n", scene->visible_body_count);
    fprintf(stream, "  \"contact_marker_count\": %d,\n", scene->contact_marker_count);
    fprintf(stream, "  \"compound_part_count\": %d,\n", scene->compound_shape.part_count);
    fprintf(stream, "  \"compound_polygon_part_count\": %d,\n", compound_polygon_part_count(&scene->compound_shape));
    fprintf(stream, "  \"compound_body_id\": %d,\n", scene->compound_response.compound_body_id);
    fprintf(stream, "  \"selected_part_index\": %d,\n", scene->compound_response.selected_part_index);
    fprintf(stream, "  \"contact_depth_m\": %.6f,\n", scene->compound_response.contact.penetration_depth_m);
    fprintf(stream, "  \"normal_impulse_kg_mps\": %.6f,\n", scene->compound_response.solver_result.normal_impulse_kg_mps);
    fprintf(stream, "  \"kinetic_energy_ratio\": %.6f,\n", scene->compound_response.kinetic_energy_ratio);
    fprintf(stream, "  \"post_separation_m\": %.6f,\n", scene->compound_response.post_separation_m);
    fprintf(stream, "  \"preview_layout\": \"two_panel_before_after_v1\",\n");
    fprintf(stream, "  \"preview_panels\": [\"before_contact\", \"after_response\"],\n");
    fprintf(stream, "  \"drawn_overlays\": [\"before_contact_left_panel\", \"after_response_right_panel\", \"compound_part_outlines\", \"center_of_mass\", \"contact_markers\", \"contact_normal\"],\n");
    fprintf(stream, "  \"color_legend\": {\n");
    fprintf(stream, "    \"before_compound\": \"muted_blue_gray\",\n");
    fprintf(stream, "    \"before_box\": \"muted_slate\",\n");
    fprintf(stream, "    \"after_compound\": \"orange\",\n");
    fprintf(stream, "    \"after_box\": \"yellow\",\n");
    fprintf(stream, "    \"contact\": \"red\",\n");
    fprintf(stream, "    \"center_of_mass\": \"cyan\"\n");
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"preview_bmp\": \"preview.bmp\"\n");
    fprintf(stream, "  }\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_generated_visual_preview_bmp(
    const BallRigidGeneratedPairVisualScene2D* scene,
    const char* output_path) {
    SDL_Surface* surface = NULL;
    int save_result;
    const BallRigidGeneratedPairResponseSummary2D* response = &scene->response;
    const int panel_width =
        (WINDOW_WIDTH - (BALL_RIGID_PAIR_VISUAL_MARGIN_PX * 2) - BALL_RIGID_PAIR_VISUAL_PANEL_GAP_PX) / 2;
    const int panel_height = WINDOW_HEIGHT - (BALL_RIGID_PAIR_VISUAL_MARGIN_PX * 2);
    const BallRigidPairVisualViewport2D before_viewport = {
        .room = {
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            panel_width,
            panel_height
        },
        .min_x_m = -0.84,
        .min_y_m = -0.80,
        .pixels_per_meter = 220.0
    };
    const BallRigidPairVisualViewport2D after_viewport = {
        .room = {
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX + panel_width + BALL_RIGID_PAIR_VISUAL_PANEL_GAP_PX,
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            panel_width,
            panel_height
        },
        .min_x_m = -0.84,
        .min_y_m = -0.80,
        .pixels_per_meter = 220.0
    };

    surface = SDL_CreateRGBSurfaceWithFormat(0, WINDOW_WIDTH, WINDOW_HEIGHT, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    SDL_FillRect(surface, NULL, make_color(surface->format, 12, 16, 22));
    SDL_FillRect(surface, &before_viewport.room, make_color(surface->format, 24, 36, 44));
    SDL_FillRect(surface, &after_viewport.room, make_color(surface->format, 24, 36, 44));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 ghost = make_color(surface->format, 86, 104, 118);
    const Uint32 ghost_box = make_color(surface->format, 112, 128, 134);
    const Uint32 compound = make_color(surface->format, 238, 142, 92);
    const Uint32 box = make_color(surface->format, 245, 226, 116);
    const Uint32 center = make_color(surface->format, 118, 228, 204);
    const Uint32 contact = make_color(surface->format, 255, 92, 92);
    const Uint32 panel_border = make_color(surface->format, 44, 60, 70);

    surface_draw_rect_outline(surface, before_viewport.room, panel_border);
    surface_draw_rect_outline(surface, after_viewport.room, panel_border);

    surface_draw_compound_shape(
        surface,
        &before_viewport,
        &scene->compound_shape,
        response->body_a_pre.position_m,
        response->body_a_pre.angle_rad,
        ghost);
    surface_draw_collision_shape(
        surface,
        &before_viewport,
        response->body_b_pre.shape,
        response->body_b_pre.position_m,
        response->body_b_pre.angle_rad,
        ghost_box);
    surface_draw_cross(
        surface,
        &before_viewport,
        ball_collision_vec2(
            response->body_a_pre.position_m.x + scene->compound_mass.center_of_mass_m.x,
            response->body_a_pre.position_m.y + scene->compound_mass.center_of_mass_m.y),
        5,
        center);
    surface_draw_cross(surface, &before_viewport, response->body_b_pre.position_m, 5, center);
    for (int i = 0; i < response->contact_summary.contact.contact_point_count; ++i) {
        surface_draw_cross(
            surface,
            &before_viewport,
            response->contact_summary.contact.contact_points_m[i],
            4,
            contact);
    }
    if (response->contact_summary.contact.contact_point_count > 0) {
        const BallCollisionVec2 p = response->contact_summary.contact.contact_points_m[0];
        const BallCollisionVec2 n = response->contact_summary.contact.normal_from_a_to_b;
        int x0;
        int y0;
        int x1;
        int y1;
        world_to_screen(&before_viewport, p, &x0, &y0);
        world_to_screen(&before_viewport, ball_collision_vec2(p.x + n.x * 0.16, p.y + n.y * 0.16), &x1, &y1);
        surface_draw_line(surface, x0, y0, x1, y1, contact);
    }

    surface_draw_compound_shape(
        surface,
        &after_viewport,
        &scene->compound_shape,
        response->body_a_post.position_m,
        response->body_a_post.angle_rad,
        compound);
    surface_draw_collision_shape(
        surface,
        &after_viewport,
        response->body_b_post.shape,
        response->body_b_post.position_m,
        response->body_b_post.angle_rad,
        box);
    surface_draw_cross(
        surface,
        &after_viewport,
        ball_collision_vec2(
            response->body_a_post.position_m.x + scene->compound_mass.center_of_mass_m.x,
            response->body_a_post.position_m.y + scene->compound_mass.center_of_mass_m.y),
        5,
        center);
    surface_draw_cross(surface, &after_viewport, response->body_b_post.position_m, 5, center);

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr,
                "rigid generated pair visual scene artifact write_preview_bmp failed path=%s error=%s\n",
                output_path,
                SDL_GetError());
        return -1;
    }

    return 0;
}

static int write_visual_preview_bmp(
    const BallRigidPairVisualScene2D* scene,
    const char* output_path) {
    SDL_Surface* surface = NULL;
    int save_result;
    const BallRigidPairCompoundResponseSummary2D* response = &scene->compound_response;
    const int panel_width =
        (WINDOW_WIDTH - (BALL_RIGID_PAIR_VISUAL_MARGIN_PX * 2) - BALL_RIGID_PAIR_VISUAL_PANEL_GAP_PX) / 2;
    const int panel_height = WINDOW_HEIGHT - (BALL_RIGID_PAIR_VISUAL_MARGIN_PX * 2);
    const BallRigidPairVisualViewport2D before_viewport = {
        .room = {
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            panel_width,
            panel_height
        },
        .min_x_m = -0.86,
        .min_y_m = -1.06,
        .pixels_per_meter = 240.0
    };
    const BallRigidPairVisualViewport2D after_viewport = {
        .room = {
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX + panel_width + BALL_RIGID_PAIR_VISUAL_PANEL_GAP_PX,
            BALL_RIGID_PAIR_VISUAL_MARGIN_PX,
            panel_width,
            panel_height
        },
        .min_x_m = -0.86,
        .min_y_m = -1.06,
        .pixels_per_meter = 240.0
    };

    surface = SDL_CreateRGBSurfaceWithFormat(0, WINDOW_WIDTH, WINDOW_HEIGHT, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    SDL_FillRect(surface, NULL, make_color(surface->format, 12, 16, 22));
    SDL_FillRect(surface, &before_viewport.room, make_color(surface->format, 24, 36, 44));
    SDL_FillRect(surface, &after_viewport.room, make_color(surface->format, 24, 36, 44));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 ghost = make_color(surface->format, 86, 104, 118);
    const Uint32 ghost_box = make_color(surface->format, 112, 128, 134);
    const Uint32 compound = make_color(surface->format, 238, 142, 92);
    const Uint32 box = make_color(surface->format, 245, 226, 116);
    const Uint32 center = make_color(surface->format, 118, 228, 204);
    const Uint32 contact = make_color(surface->format, 255, 92, 92);
    const Uint32 panel_border = make_color(surface->format, 44, 60, 70);

    surface_draw_rect_outline(surface, before_viewport.room, panel_border);
    surface_draw_rect_outline(surface, after_viewport.room, panel_border);

    surface_draw_compound_shape(
        surface,
        &before_viewport,
        &scene->compound_shape,
        response->body_a_pre.position_m,
        response->body_a_pre.angle_rad,
        ghost);
    surface_draw_box_shape(
        surface,
        &before_viewport,
        response->body_b_pre.shape,
        response->body_b_pre.position_m,
        response->body_b_pre.angle_rad,
        ghost_box);
    surface_draw_cross(
        surface,
        &before_viewport,
        ball_collision_vec2(
            response->body_a_pre.position_m.x + response->compound_center_of_mass_local_m.x,
            response->body_a_pre.position_m.y + response->compound_center_of_mass_local_m.y),
        5,
        center);
    surface_draw_cross(surface, &before_viewport, response->body_b_pre.position_m, 5, center);
    for (int i = 0; i < response->contact.contact_point_count; ++i) {
        surface_draw_cross(surface, &before_viewport, response->contact.contact_points_m[i], 4, contact);
    }
    if (response->contact.contact_point_count > 0) {
        const BallCollisionVec2 p = response->contact.contact_points_m[0];
        const BallCollisionVec2 n = response->contact.normal_from_a_to_b;
        int x0;
        int y0;
        int x1;
        int y1;
        world_to_screen(&before_viewport, p, &x0, &y0);
        world_to_screen(&before_viewport, ball_collision_vec2(p.x + n.x * 0.16, p.y + n.y * 0.16), &x1, &y1);
        surface_draw_line(surface, x0, y0, x1, y1, contact);
    }

    surface_draw_compound_shape(
        surface,
        &after_viewport,
        &scene->compound_shape,
        response->body_a_post.position_m,
        response->body_a_post.angle_rad,
        compound);
    surface_draw_box_shape(
        surface,
        &after_viewport,
        response->body_b_post.shape,
        response->body_b_post.position_m,
        response->body_b_post.angle_rad,
        box);
    surface_draw_cross(
        surface,
        &after_viewport,
        ball_collision_vec2(
            response->body_a_post.position_m.x + response->compound_center_of_mass_local_m.x,
            response->body_a_post.position_m.y + response->compound_center_of_mass_local_m.y),
        5,
        center);
    surface_draw_cross(surface, &after_viewport, response->body_b_post.position_m, 5, center);

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr,
                "rigid pair visual scene artifact write_preview_bmp failed path=%s error=%s\n",
                output_path,
                SDL_GetError());
        return -1;
    }

    return 0;
}

int write_rigid_pair_visual_scene_artifacts(
    const char* scene_name,
    const char* output_dir) {
    BallRigidPairVisualScene2D scene;
    char summary_path[PATH_MAX];
    char preview_path[PATH_MAX];

    if (!ball_rigid_pair_visual_scene_init(scene_name, &scene)) {
        fprintf(stderr, "Unknown rigid pair visual scene: %s\n", scene_name ? scene_name : "(null)");
        return 2;
    }
    if (ensure_directory_exists(output_dir) != 0) {
        print_rigid_pair_visual_artifact_errno_failure("ensure_output_dir", output_dir);
        return 1;
    }
    if (snprintf(summary_path, sizeof(summary_path), "%s/summary.json", output_dir) >= (int)sizeof(summary_path)) {
        fprintf(stderr,
                "rigid pair visual scene artifact summary path too long output_dir=%s file=summary.json\n",
                output_dir);
        return 1;
    }
    if (snprintf(preview_path, sizeof(preview_path), "%s/preview.bmp", output_dir) >= (int)sizeof(preview_path)) {
        fprintf(stderr,
                "rigid pair visual scene artifact preview path too long output_dir=%s file=preview.bmp\n",
                output_dir);
        return 1;
    }

    if (write_visual_summary_json(&scene, summary_path) != 0) {
        print_rigid_pair_visual_artifact_errno_failure("write_summary_json", summary_path);
        return 1;
    }
    if (write_visual_preview_bmp(&scene, preview_path) != 0) {
        return 1;
    }

    return 0;
}

int write_rigid_generated_pair_visual_scene_artifacts(
    const char* scene_name,
    const char* output_dir) {
    BallRigidGeneratedPairVisualScene2D scene;
    char summary_path[PATH_MAX];
    char preview_path[PATH_MAX];

    if (!ball_rigid_generated_pair_visual_scene_init(scene_name, &scene)) {
        fprintf(stderr, "Unknown rigid generated pair visual scene: %s\n", scene_name ? scene_name : "(null)");
        return 2;
    }
    if (ensure_directory_exists(output_dir) != 0) {
        print_rigid_pair_visual_artifact_errno_failure("ensure_output_dir", output_dir);
        return 1;
    }
    if (snprintf(summary_path, sizeof(summary_path), "%s/summary.json", output_dir) >= (int)sizeof(summary_path)) {
        fprintf(stderr,
                "rigid generated pair visual scene artifact summary path too long output_dir=%s file=summary.json\n",
                output_dir);
        return 1;
    }
    if (snprintf(preview_path, sizeof(preview_path), "%s/preview.bmp", output_dir) >= (int)sizeof(preview_path)) {
        fprintf(stderr,
                "rigid generated pair visual scene artifact preview path too long output_dir=%s file=preview.bmp\n",
                output_dir);
        return 1;
    }

    if (write_generated_visual_summary_json(&scene, summary_path) != 0) {
        print_rigid_pair_visual_artifact_errno_failure("write_summary_json", summary_path);
        return 1;
    }
    if (write_generated_visual_preview_bmp(&scene, preview_path) != 0) {
        return 1;
    }

    return 0;
}
