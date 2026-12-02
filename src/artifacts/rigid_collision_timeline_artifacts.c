// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid_collision_timeline_artifacts.h"

#include <SDL2/SDL.h>

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

enum {
    BALL_TIMELINE_FRAME_WIDTH = 960,
    BALL_TIMELINE_FRAME_HEIGHT = 540,
    BALL_TIMELINE_MARGIN_PX = 48
};

typedef struct BallTimelineViewport2D {
    SDL_Rect room;
    double min_x_m;
    double min_y_m;
    double pixels_per_meter;
} BallTimelineViewport2D;

static Uint32 timeline_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
    return SDL_MapRGB(format, r, g, b);
}

static int ensure_directory_exists(const char* path) {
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

static void print_artifact_errno_failure(const char* stage, const char* path) {
    fprintf(stderr,
            "rigid collision timeline artifact %s failed path=%s error=%s\n",
            stage ? stage : "operation",
            path ? path : "(null)",
            strerror(errno));
}

static void put_pixel(SDL_Surface* surface, int x, int y, Uint32 color) {
    if (surface == NULL || x < 0 || y < 0 || x >= surface->w || y >= surface->h) {
        return;
    }

    Uint32* row = (Uint32*)((Uint8*)surface->pixels + y * surface->pitch);
    row[x] = color;
}

static void draw_line(SDL_Surface* surface, int x0, int y0, int x1, int y1, Uint32 color) {
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        put_pixel(surface, x0, y0, color);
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

static void draw_rect_outline(SDL_Surface* surface, SDL_Rect rect, Uint32 color) {
    draw_line(surface, rect.x, rect.y, rect.x + rect.w - 1, rect.y, color);
    draw_line(surface, rect.x + rect.w - 1, rect.y, rect.x + rect.w - 1, rect.y + rect.h - 1, color);
    draw_line(surface, rect.x + rect.w - 1, rect.y + rect.h - 1, rect.x, rect.y + rect.h - 1, color);
    draw_line(surface, rect.x, rect.y + rect.h - 1, rect.x, rect.y, color);
}

static void world_to_screen(
    const BallTimelineViewport2D* viewport,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = viewport->room.x + (int)((point_m.x - viewport->min_x_m) * viewport->pixels_per_meter + 0.5);
    *out_y = viewport->room.y + viewport->room.h -
        (int)((point_m.y - viewport->min_y_m) * viewport->pixels_per_meter + 0.5);
}

static void draw_cross(
    SDL_Surface* surface,
    const BallTimelineViewport2D* viewport,
    BallCollisionVec2 point_m,
    int radius_px,
    Uint32 color) {
    int x;
    int y;
    world_to_screen(viewport, point_m, &x, &y);
    draw_line(surface, x - radius_px, y, x + radius_px, y, color);
    draw_line(surface, x, y - radius_px, x, y + radius_px, color);
}

static void draw_box(
    SDL_Surface* surface,
    const BallTimelineViewport2D* viewport,
    const BallRigidBody2D* body,
    Uint32 color) {
    const double half_width_m = body->shape.data.box.half_width_m;
    const double half_height_m = body->shape.data.box.half_height_m;
    const BallCollisionVec2 corners[4] = {
        {-half_width_m, -half_height_m},
        {half_width_m, -half_height_m},
        {half_width_m, half_height_m},
        {-half_width_m, half_height_m},
    };
    int screen_x[4];
    int screen_y[4];

    for (int i = 0; i < 4; ++i) {
        const BallCollisionVec2 world = {
            body->position_m.x + corners[i].x,
            body->position_m.y + corners[i].y,
        };
        world_to_screen(viewport, world, &screen_x[i], &screen_y[i]);
    }
    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        draw_line(surface, screen_x[i], screen_y[i], screen_x[next], screen_y[next], color);
    }
    draw_cross(surface, viewport, body->position_m, 5, color);
}

static int write_manifest(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_path) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.rigid_collision_timeline_artifacts.v1\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", summary->profile_name);
    fprintf(stream, "  \"scene\": \"%s\",\n", summary->scene_name);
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

static int write_frame_bmp(
    const BallRigidCollisionTimelineSummary2D* summary,
    const BallRigidCollisionTimelineFrame2D* frame,
    const char* output_path) {
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(
        0,
        BALL_TIMELINE_FRAME_WIDTH,
        BALL_TIMELINE_FRAME_HEIGHT,
        32,
        SDL_PIXELFORMAT_ARGB8888);
    if (surface == NULL) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    const BallTimelineViewport2D viewport = {
        .room = {
            BALL_TIMELINE_MARGIN_PX,
            BALL_TIMELINE_MARGIN_PX,
            BALL_TIMELINE_FRAME_WIDTH - BALL_TIMELINE_MARGIN_PX * 2,
            BALL_TIMELINE_FRAME_HEIGHT - BALL_TIMELINE_MARGIN_PX * 2,
        },
        .min_x_m = -2.16,
        .min_y_m = -1.11,
        .pixels_per_meter = 200.0,
    };

    SDL_FillRect(surface, NULL, timeline_color(surface->format, 12, 16, 22));
    SDL_FillRect(surface, &viewport.room, timeline_color(surface->format, 25, 33, 38));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 border = timeline_color(surface->format, 54, 68, 76);
    const Uint32 body_a = timeline_color(surface->format, 99, 196, 255);
    const Uint32 body_b = timeline_color(surface->format, 245, 197, 91);
    const Uint32 contact = timeline_color(surface->format, 255, 94, 94);
    const Uint32 progress = timeline_color(surface->format, 126, 219, 169);
    const Uint32 inactive = timeline_color(surface->format, 45, 55, 62);

    draw_rect_outline(surface, viewport.room, border);
    draw_box(surface, &viewport, &frame->body_a, body_a);
    draw_box(surface, &viewport, &frame->body_b, body_b);

    if (frame->contact_count > 0) {
        for (int i = 0; i < frame->contact.contact_point_count; ++i) {
            draw_cross(surface, &viewport, frame->contact.contact_points_m[i], 6, contact);
        }
        if (frame->contact.contact_point_count > 0) {
            const BallCollisionVec2 p = frame->contact.contact_points_m[0];
            const BallCollisionVec2 n = frame->contact.normal_from_a_to_b;
            int x0;
            int y0;
            int x1;
            int y1;
            world_to_screen(&viewport, p, &x0, &y0);
            world_to_screen(&viewport, (BallCollisionVec2){p.x + n.x * 0.22, p.y + n.y * 0.22}, &x1, &y1);
            draw_line(surface, x0, y0, x1, y1, contact);
        }
    }

    const int progress_x = BALL_TIMELINE_MARGIN_PX;
    const int progress_y = BALL_TIMELINE_FRAME_HEIGHT - 28;
    const int progress_w = BALL_TIMELINE_FRAME_WIDTH - BALL_TIMELINE_MARGIN_PX * 2;
    const int progress_filled = summary->frame_count > 0 ?
        (progress_w * frame->frame_index) / summary->frame_count :
        0;
    for (int x = 0; x < progress_w; ++x) {
        const Uint32 color = x <= progress_filled ? progress : inactive;
        draw_line(surface, progress_x + x, progress_y, progress_x + x, progress_y + 4, color);
    }

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    const int save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr,
                "rigid collision timeline artifact write_frame_bmp failed path=%s error=%s\n",
                output_path,
                SDL_GetError());
        return -1;
    }

    return 0;
}

int write_rigid_collision_timeline_artifacts(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_dir) {
    char summary_path[PATH_MAX];
    char manifest_path[PATH_MAX];
    char frames_dir[PATH_MAX];
    char frame_path[PATH_MAX];

    if (summary == NULL || output_dir == NULL || output_dir[0] == '\0') {
        errno = EINVAL;
        print_artifact_errno_failure("invalid_args", output_dir);
        return 2;
    }
    if (ensure_directory_exists(output_dir) != 0) {
        print_artifact_errno_failure("ensure_output_dir", output_dir);
        return 1;
    }
    if (snprintf(frames_dir, sizeof(frames_dir), "%s/frames", output_dir) >= (int)sizeof(frames_dir)) {
        errno = ENAMETOOLONG;
        print_artifact_errno_failure("build_frames_dir", output_dir);
        return 1;
    }
    if (ensure_directory_exists(frames_dir) != 0) {
        print_artifact_errno_failure("ensure_frames_dir", frames_dir);
        return 1;
    }
    if (snprintf(summary_path, sizeof(summary_path), "%s/timeline_summary.json", output_dir) >=
        (int)sizeof(summary_path)) {
        errno = ENAMETOOLONG;
        print_artifact_errno_failure("build_summary_path", output_dir);
        return 1;
    }
    if (snprintf(manifest_path, sizeof(manifest_path), "%s/artifact_manifest.json", output_dir) >=
        (int)sizeof(manifest_path)) {
        errno = ENAMETOOLONG;
        print_artifact_errno_failure("build_manifest_path", output_dir);
        return 1;
    }

    if (!ball_rigid_collision_timeline_write_json_summary(summary, summary_path)) {
        print_artifact_errno_failure("write_timeline_summary_json", summary_path);
        return 1;
    }
    if (write_manifest(summary, manifest_path) != 0) {
        print_artifact_errno_failure("write_artifact_manifest", manifest_path);
        return 1;
    }

    for (int i = 0; i < summary->frame_record_count; ++i) {
        const BallRigidCollisionTimelineFrame2D* frame = &summary->frames[i];
        if (snprintf(frame_path, sizeof(frame_path), "%s/frame_%04d.bmp", frames_dir, frame->frame_index) >=
            (int)sizeof(frame_path)) {
            errno = ENAMETOOLONG;
            print_artifact_errno_failure("build_frame_path", frames_dir);
            return 1;
        }
        if (write_frame_bmp(summary, frame, frame_path) != 0) {
            return 1;
        }
    }

    return 0;
}
