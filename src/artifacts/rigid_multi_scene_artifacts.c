// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid_multi_scene_artifacts.h"

#include <SDL2/SDL.h>

#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/rigid2d/rigid_multi_scene_2d.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

enum {
    BALL_MULTI_SCENE_FRAME_WIDTH = 960,
    BALL_MULTI_SCENE_FRAME_HEIGHT = 540,
    BALL_MULTI_SCENE_MARGIN_PX = 40
};

typedef struct BallMultiSceneArtifactViewport2D {
    SDL_Rect room;
    double min_x_m;
    double min_y_m;
    double pixels_per_meter;
} BallMultiSceneArtifactViewport2D;

static Uint32 multi_scene_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
    return SDL_MapRGB(format, r, g, b);
}

static int multi_scene_ensure_directory_exists(const char* path) {
    char buffer[PATH_MAX];
    size_t len;
    char* cursor;

    if (path == NULL || path[0] == '\0') {
        errno = EINVAL;
        return -1;
    }
    len = strlen(path);
    if (len >= sizeof(buffer)) {
        errno = ENAMETOOLONG;
        return -1;
    }

    memcpy(buffer, path, len + 1);
    for (cursor = buffer + 1; *cursor != '\0'; ++cursor) {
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

static void multi_scene_print_errno_failure(const char* stage, const char* path) {
    fprintf(stderr,
            "rigid multi scene artifact %s failed path=%s error=%s\n",
            stage ? stage : "operation",
            path ? path : "(null)",
            strerror(errno));
}

static void multi_scene_put_pixel(SDL_Surface* surface, int x, int y, Uint32 color) {
    if (surface == NULL || x < 0 || y < 0 || x >= surface->w || y >= surface->h) {
        return;
    }
    Uint32* row = (Uint32*)((Uint8*)surface->pixels + y * surface->pitch);
    row[x] = color;
}

static void multi_scene_draw_line(SDL_Surface* surface, int x0, int y0, int x1, int y1, Uint32 color) {
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        multi_scene_put_pixel(surface, x0, y0, color);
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

static void multi_scene_draw_rect_outline(SDL_Surface* surface, SDL_Rect rect, Uint32 color) {
    multi_scene_draw_line(surface, rect.x, rect.y, rect.x + rect.w - 1, rect.y, color);
    multi_scene_draw_line(surface, rect.x + rect.w - 1, rect.y, rect.x + rect.w - 1, rect.y + rect.h - 1, color);
    multi_scene_draw_line(surface, rect.x + rect.w - 1, rect.y + rect.h - 1, rect.x, rect.y + rect.h - 1, color);
    multi_scene_draw_line(surface, rect.x, rect.y + rect.h - 1, rect.x, rect.y, color);
}

static void multi_scene_world_to_screen(
    const BallMultiSceneArtifactViewport2D* viewport,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = viewport->room.x + (int)((point_m.x - viewport->min_x_m) * viewport->pixels_per_meter + 0.5);
    *out_y = viewport->room.y + viewport->room.h -
        (int)((point_m.y - viewport->min_y_m) * viewport->pixels_per_meter + 0.5);
}

static void multi_scene_draw_cross(
    SDL_Surface* surface,
    const BallMultiSceneArtifactViewport2D* viewport,
    BallCollisionVec2 point_m,
    int radius_px,
    Uint32 color) {
    int x;
    int y;
    multi_scene_world_to_screen(viewport, point_m, &x, &y);
    multi_scene_draw_line(surface, x - radius_px, y, x + radius_px, y, color);
    multi_scene_draw_line(surface, x, y - radius_px, x, y + radius_px, color);
}

static void multi_scene_draw_digit(SDL_Surface* surface, int x, int y, int digit, int scale, Uint32 color) {
    static const char* patterns[10][5] = {
        {"111", "101", "101", "101", "111"},
        {"010", "110", "010", "010", "111"},
        {"111", "001", "111", "100", "111"},
        {"111", "001", "111", "001", "111"},
        {"101", "101", "111", "001", "001"},
        {"111", "100", "111", "001", "111"},
        {"111", "100", "111", "101", "111"},
        {"111", "001", "010", "100", "100"},
        {"111", "101", "111", "101", "111"},
        {"111", "101", "111", "001", "111"},
    };
    if (digit < 0 || digit > 9 || scale <= 0) {
        return;
    }
    for (int row = 0; row < 5; ++row) {
        for (int col = 0; col < 3; ++col) {
            if (patterns[digit][row][col] != '1') {
                continue;
            }
            for (int yy = 0; yy < scale; ++yy) {
                for (int xx = 0; xx < scale; ++xx) {
                    multi_scene_put_pixel(surface, x + col * scale + xx, y + row * scale + yy, color);
                }
            }
        }
    }
}

static void multi_scene_draw_int(SDL_Surface* surface, int x, int y, int value, int scale, Uint32 color) {
    char digits[16];
    const int written = snprintf(digits, sizeof(digits), "%d", value);
    if (written <= 0 || written >= (int)sizeof(digits)) {
        return;
    }
    for (int i = 0; i < written; ++i) {
        if (digits[i] >= '0' && digits[i] <= '9') {
            multi_scene_draw_digit(surface, x + i * 4 * scale, y, digits[i] - '0', scale, color);
        }
    }
}

static bool multi_scene_box_shape(BallCollisionShape2D* out_shape) {
    if (out_shape == NULL) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_BOX;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.box.half_width_m = 0.3;
    out_shape->data.box.half_height_m = 0.5;
    return true;
}

static bool multi_scene_polygon_shape(BallCollisionShape2D* out_shape) {
    static const BallCollisionVec2 vertices[] = {
        {-0.35, -0.25},
        {0.25, -0.30},
        {0.45, 0.05},
        {0.10, 0.35},
        {-0.40, 0.20},
    };
    if (out_shape == NULL) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.polygon.vertex_count = 5;
    for (int i = 0; i < 5; ++i) {
        out_shape->data.polygon.vertices[i] = vertices[i];
    }
    return true;
}

static void multi_scene_draw_shape(
    SDL_Surface* surface,
    const BallMultiSceneArtifactViewport2D* viewport,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    Uint32 color) {
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count = 0;

    if (shape == NULL) {
        return;
    }
    if (shape->kind == BALL_COLLISION_SHAPE_BOX) {
        vertices[0] = ball_collision_vec2(-shape->data.box.half_width_m, -shape->data.box.half_height_m);
        vertices[1] = ball_collision_vec2(shape->data.box.half_width_m, -shape->data.box.half_height_m);
        vertices[2] = ball_collision_vec2(shape->data.box.half_width_m, shape->data.box.half_height_m);
        vertices[3] = ball_collision_vec2(-shape->data.box.half_width_m, shape->data.box.half_height_m);
        vertex_count = 4;
    } else if (shape->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        vertex_count = shape->data.polygon.vertex_count;
        if (vertex_count < 3 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
            return;
        }
        for (int i = 0; i < vertex_count; ++i) {
            vertices[i] = shape->data.polygon.vertices[i];
        }
    } else {
        return;
    }

    int screen_x[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int screen_y[BALL_COLLISION_MAX_POLYGON_VERTICES];
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 local = ball_collision_geometry_vec2_add(shape->offset_m, vertices[i]);
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(local, position_m, angle_rad);
        multi_scene_world_to_screen(viewport, world, &screen_x[i], &screen_y[i]);
    }
    for (int i = 0; i < vertex_count; ++i) {
        const int next = (i + 1) % vertex_count;
        multi_scene_draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
    }
}

static bool multi_scene_compound_shape(
    const char* fixture_ref,
    BallCollisionCompoundShape2D* out_shape) {
    BallCollisionMaskDecomposition2D decomposition;
    return fixture_ref != NULL &&
           out_shape != NULL &&
           ball_collision_mask_decompose_named(fixture_ref, &decomposition) &&
           ball_collision_mask_decomposition_to_compound_shape(&decomposition, out_shape);
}

static void multi_scene_draw_body(
    SDL_Surface* surface,
    const BallMultiSceneArtifactViewport2D* viewport,
    const BallRigidMultiSceneBodyDescriptor2D* descriptor,
    const BallRigidBody2D* body,
    Uint32 color,
    Uint32 label_color) {
    if (descriptor == NULL || body == NULL) {
        return;
    }

    if (strcmp(descriptor->shape_family, "generated_compound") == 0) {
        BallCollisionCompoundShape2D compound;
        if (multi_scene_compound_shape(descriptor->fixture_ref, &compound)) {
            for (int i = 0; i < compound.part_count; ++i) {
                multi_scene_draw_shape(surface, viewport, &compound.parts[i].shape, body->position_m, body->angle_rad, color);
            }
        }
    } else if (strcmp(descriptor->shape_family, "box") == 0) {
        BallCollisionShape2D shape;
        if (multi_scene_box_shape(&shape)) {
            multi_scene_draw_shape(surface, viewport, &shape, body->position_m, body->angle_rad, color);
        }
    } else if (strcmp(descriptor->shape_family, "convex_polygon") == 0) {
        BallCollisionShape2D shape;
        if (multi_scene_polygon_shape(&shape)) {
            multi_scene_draw_shape(surface, viewport, &shape, body->position_m, body->angle_rad, color);
        }
    }

    int x;
    int y;
    multi_scene_draw_cross(surface, viewport, body->position_m, 4, label_color);
    multi_scene_world_to_screen(viewport, body->position_m, &x, &y);
    multi_scene_draw_int(surface, x + 6, y - 18, body->id, 2, label_color);
}

static int write_multi_scene_timeline_json(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"rigid_multi_scene_review_artifacts\",\n");
    fprintf(stream, "  \"set\": \"%s\",\n", summary->descriptor.expectation.set_name);
    fprintf(stream, "  \"scene\": \"%s\",\n", summary->descriptor.expectation.scene_name);
    fprintf(stream, "  \"frames\": %d,\n", summary->frame_count);
    fprintf(stream, "  \"frame_record_count\": %d,\n", summary->frame_record_count);
    fprintf(stream, "  \"first_contact_frame\": %d,\n", summary->first_contact_frame);
    fprintf(stream, "  \"frames_with_contacts\": %d,\n", summary->frames_with_contacts);
    fprintf(stream, "  \"max_contacts\": %d,\n", summary->max_contact_count);
    fprintf(stream, "  \"final_contacts\": %d,\n", summary->final_contact_count);
    fprintf(stream, "  \"final_max_overlap_m\": %.6f,\n", summary->final_max_overlap_m);
    fprintf(stream, "  \"total_contacts_solved\": %d,\n", summary->total_contacts_solved);
    fprintf(stream, "  \"total_normal_impulse_kg_mps\": %.6f,\n", summary->total_normal_impulse_kg_mps);
    fprintf(stream, "  \"total_correction_depth_m\": %.6f,\n", summary->total_correction_depth_m);
    fprintf(stream, "  \"energy_ratio\": %.6f,\n", summary->kinetic_energy_ratio);
    fprintf(stream, "  \"frame_pattern\": \"frames/frame_%%04d.bmp\",\n");
    fprintf(stream, "  \"contact_strip_bmp\": null,\n");
    fprintf(stream, "  \"preview_mp4\": null\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_multi_scene_manifest(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.rigid_multi_scene_review_artifacts.v1\",\n");
    fprintf(stream, "  \"set\": \"%s\",\n", summary->descriptor.expectation.set_name);
    fprintf(stream, "  \"scene\": \"%s\",\n", summary->descriptor.expectation.scene_name);
    fprintf(stream, "  \"timeline_summary_json\": \"timeline_summary.json\",\n");
    fprintf(stream, "  \"frames_dir\": \"frames\",\n");
    fprintf(stream, "  \"frame_pattern\": \"frames/frame_%%04d.bmp\",\n");
    fprintf(stream, "  \"frame_count\": %d,\n", summary->frame_record_count);
    fprintf(stream, "  \"first_frame\": \"frames/frame_0000.bmp\",\n");
    fprintf(stream, "  \"first_contact_frame\": \"frames/frame_%04d.bmp\",\n", summary->first_contact_frame);
    fprintf(stream, "  \"final_frame\": \"frames/frame_%04d.bmp\"\n", summary->frame_count);
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_multi_scene_frame_bmp(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    const BallRigidMultiSceneTimelineFrame2D* frame,
    const char* output_path) {
    static const Uint8 body_rgb[5][3] = {
        {98, 188, 255},
        {245, 197, 91},
        {126, 219, 169},
        {214, 150, 255},
        {255, 132, 126},
    };

    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(
        0,
        BALL_MULTI_SCENE_FRAME_WIDTH,
        BALL_MULTI_SCENE_FRAME_HEIGHT,
        32,
        SDL_PIXELFORMAT_ARGB8888);
    if (surface == NULL) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    const BallMultiSceneArtifactViewport2D viewport = {
        .room = {
            BALL_MULTI_SCENE_MARGIN_PX,
            BALL_MULTI_SCENE_MARGIN_PX,
            BALL_MULTI_SCENE_FRAME_WIDTH - BALL_MULTI_SCENE_MARGIN_PX * 2,
            BALL_MULTI_SCENE_FRAME_HEIGHT - BALL_MULTI_SCENE_MARGIN_PX * 2,
        },
        .min_x_m = -4.20,
        .min_y_m = -2.70,
        .pixels_per_meter = 68.0,
    };

    SDL_FillRect(surface, NULL, multi_scene_color(surface->format, 10, 14, 20));
    SDL_FillRect(surface, &viewport.room, multi_scene_color(surface->format, 22, 29, 34));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 border = multi_scene_color(surface->format, 57, 70, 76);
    const Uint32 label = multi_scene_color(surface->format, 229, 236, 222);
    const Uint32 contact = multi_scene_color(surface->format, 255, 82, 82);
    const Uint32 progress = multi_scene_color(surface->format, 126, 219, 169);
    const Uint32 inactive = multi_scene_color(surface->format, 45, 55, 62);

    multi_scene_draw_rect_outline(surface, viewport.room, border);
    for (int i = 0; i < summary->descriptor.body_count; ++i) {
        const Uint32 color = multi_scene_color(
            surface->format,
            body_rgb[i][0],
            body_rgb[i][1],
            body_rgb[i][2]);
        multi_scene_draw_body(
            surface,
            &viewport,
            &summary->descriptor.bodies[i],
            &frame->bodies[i],
            color,
            label);
    }

    for (int i = 0; i < frame->contact_count; ++i) {
        const BallRigidMultiSceneContactRecord2D* record = &frame->contacts[i];
        for (int point = 0; point < record->contact.contact_point_count; ++point) {
            multi_scene_draw_cross(surface, &viewport, record->contact.contact_points_m[point], 6, contact);
        }
        if (record->contact.contact_point_count > 0) {
            const BallCollisionVec2 p = record->contact.contact_points_m[0];
            const BallCollisionVec2 n = record->contact.normal_from_a_to_b;
            int x0;
            int y0;
            int x1;
            int y1;
            multi_scene_world_to_screen(&viewport, p, &x0, &y0);
            multi_scene_world_to_screen(&viewport, ball_collision_vec2(p.x + n.x * 0.25, p.y + n.y * 0.25), &x1, &y1);
            multi_scene_draw_line(surface, x0, y0, x1, y1, contact);
            multi_scene_draw_int(surface, x0 + 8, y0 - 8, i + 1, 2, contact);
        }
    }

    const int progress_x = BALL_MULTI_SCENE_MARGIN_PX;
    const int progress_y = BALL_MULTI_SCENE_FRAME_HEIGHT - 28;
    const int progress_w = BALL_MULTI_SCENE_FRAME_WIDTH - BALL_MULTI_SCENE_MARGIN_PX * 2;
    const int progress_filled = summary->frame_count > 0 ?
        (progress_w * frame->frame_index) / summary->frame_count :
        0;
    for (int x = 0; x < progress_w; ++x) {
        const Uint32 color = x <= progress_filled ? progress : inactive;
        multi_scene_draw_line(surface, progress_x + x, progress_y, progress_x + x, progress_y + 4, color);
    }
    multi_scene_draw_int(surface, progress_x, progress_y - 20, frame->frame_index, 2, progress);

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    const int save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr,
                "rigid multi scene artifact write_frame_bmp failed path=%s error=%s\n",
                output_path,
                SDL_GetError());
        return -1;
    }
    return 0;
}

int write_rigid_multi_scene_review_artifacts(
    const char* set_name,
    const char* output_dir) {
    BallRigidMultiSceneTimelineSummary2D summary;
    char summary_path[PATH_MAX];
    char manifest_path[PATH_MAX];
    char frames_dir[PATH_MAX];
    char frame_path[PATH_MAX];

    if (output_dir == NULL || output_dir[0] == '\0') {
        errno = EINVAL;
        multi_scene_print_errno_failure("invalid_args", output_dir);
        return 2;
    }
    if (!ball_rigid_multi_scene_timeline_summary_init(set_name, &summary)) {
        fprintf(stderr, "rigid multi scene artifact timeline init failed set=%s\n", set_name ? set_name : "(null)");
        return 1;
    }
    if (multi_scene_ensure_directory_exists(output_dir) != 0) {
        multi_scene_print_errno_failure("ensure_output_dir", output_dir);
        return 1;
    }
    if (snprintf(frames_dir, sizeof(frames_dir), "%s/frames", output_dir) >= (int)sizeof(frames_dir)) {
        errno = ENAMETOOLONG;
        multi_scene_print_errno_failure("build_frames_dir", output_dir);
        return 1;
    }
    if (multi_scene_ensure_directory_exists(frames_dir) != 0) {
        multi_scene_print_errno_failure("ensure_frames_dir", frames_dir);
        return 1;
    }
    if (snprintf(summary_path, sizeof(summary_path), "%s/timeline_summary.json", output_dir) >=
        (int)sizeof(summary_path)) {
        errno = ENAMETOOLONG;
        multi_scene_print_errno_failure("build_summary_path", output_dir);
        return 1;
    }
    if (snprintf(manifest_path, sizeof(manifest_path), "%s/artifact_manifest.json", output_dir) >=
        (int)sizeof(manifest_path)) {
        errno = ENAMETOOLONG;
        multi_scene_print_errno_failure("build_manifest_path", output_dir);
        return 1;
    }

    if (write_multi_scene_timeline_json(&summary, summary_path) != 0) {
        multi_scene_print_errno_failure("write_timeline_summary_json", summary_path);
        return 1;
    }
    if (write_multi_scene_manifest(&summary, manifest_path) != 0) {
        multi_scene_print_errno_failure("write_artifact_manifest", manifest_path);
        return 1;
    }

    for (int i = 0; i < summary.frame_record_count; ++i) {
        const BallRigidMultiSceneTimelineFrame2D* frame = &summary.frames[i];
        if (snprintf(frame_path, sizeof(frame_path), "%s/frame_%04d.bmp", frames_dir, frame->frame_index) >=
            (int)sizeof(frame_path)) {
            errno = ENAMETOOLONG;
            multi_scene_print_errno_failure("build_frame_path", frames_dir);
            return 1;
        }
        if (write_multi_scene_frame_bmp(&summary, frame, frame_path) != 0) {
            return 1;
        }
    }

    return 0;
}
