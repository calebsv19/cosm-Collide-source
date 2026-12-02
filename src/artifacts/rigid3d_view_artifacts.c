// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid3d_view_artifacts.h"

#include <SDL2/SDL.h>

#include "render/ball_bounce_sim_render3d.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

static const double BALL_RIGID3D_VIEW_ARTIFACT_PI = 3.14159265358979323846;

static Uint32 artifact_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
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

static int join_path(char* buffer, size_t buffer_size, const char* dir, const char* file_name) {
    if (buffer == NULL || buffer_size == 0 || dir == NULL || file_name == NULL) {
        errno = EINVAL;
        return -1;
    }

    const int written = snprintf(buffer, buffer_size, "%s/%s", dir, file_name);
    if (written < 0 || (size_t)written >= buffer_size) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return 0;
}

static void print_artifact_errno_failure(const char* stage, const char* path) {
    fprintf(
        stderr,
        "rigid3d view artifact %s failed path=%s error=%s\n",
        stage != NULL ? stage : "operation",
        path != NULL ? path : "(null)",
        strerror(errno));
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

static void surface_draw_projected_line(
    SDL_Surface* surface,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 a,
    BallCollisionVec3 b,
    Uint32 color) {
    const BallRender3DProjectedPoint a_px = ball_render3d_project_point(view, a);
    const BallRender3DProjectedPoint b_px = ball_render3d_project_point(view, b);
    surface_draw_line(surface, a_px.x_px, a_px.y_px, b_px.x_px, b_px.y_px, color);
}

static void draw_basic_box(SDL_Surface* surface, const BallRender3DViewSummary* view) {
    const Uint32 background = artifact_color(surface->format, 10, 13, 18);
    const Uint32 grid = artifact_color(surface->format, 34, 45, 58);
    const Uint32 rear_box = artifact_color(surface->format, 65, 83, 104);
    const Uint32 floor = artifact_color(surface->format, 118, 228, 204);
    const Uint32 uprights = artifact_color(surface->format, 92, 126, 158);
    const Uint32 axis_x = artifact_color(surface->format, 228, 92, 92);
    const Uint32 axis_y = artifact_color(surface->format, 92, 210, 124);
    const Uint32 axis_z = artifact_color(surface->format, 92, 150, 228);

    SDL_FillRect(surface, NULL, background);

    const int floor_steps = 5;
    for (int i = 1; i < floor_steps; ++i) {
        const double t = (double)i / (double)floor_steps;
        const double x = view->room_min_m.x + view->room_width_m * t;
        const double z = view->room_min_m.z + view->room_depth_m * t;
        surface_draw_projected_line(
            surface,
            view,
            ball_collision_vec3(x, 0.0, view->room_min_m.z),
            ball_collision_vec3(x, 0.0, view->room_max_m.z),
            grid);
        surface_draw_projected_line(
            surface,
            view,
            ball_collision_vec3(view->room_min_m.x, 0.0, z),
            ball_collision_vec3(view->room_max_m.x, 0.0, z),
            grid);
    }

    const BallCollisionVec3 corners[8] = {
        ball_collision_vec3(view->room_min_m.x, view->room_min_m.y, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, view->room_min_m.y, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, view->room_min_m.y, view->room_max_m.z),
        ball_collision_vec3(view->room_min_m.x, view->room_min_m.y, view->room_max_m.z),
        ball_collision_vec3(view->room_min_m.x, view->room_max_m.y, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, view->room_max_m.y, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, view->room_max_m.y, view->room_max_m.z),
        ball_collision_vec3(view->room_min_m.x, view->room_max_m.y, view->room_max_m.z),
    };
    static const int edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };

    for (int i = 4; i < 8; ++i) {
        surface_draw_projected_line(surface, view, corners[edges[i][0]], corners[edges[i][1]], rear_box);
    }
    for (int i = 0; i < 4; ++i) {
        surface_draw_projected_line(surface, view, corners[edges[i][0]], corners[edges[i][1]], floor);
    }
    for (int i = 8; i < 12; ++i) {
        surface_draw_projected_line(surface, view, corners[edges[i][0]], corners[edges[i][1]], uprights);
    }

    const BallCollisionVec3 origin = ball_collision_vec3(0.0, 0.0, 0.0);
    surface_draw_projected_line(surface, view, origin, ball_collision_vec3(0.9, 0.0, 0.0), axis_x);
    surface_draw_projected_line(surface, view, origin, ball_collision_vec3(0.0, 0.9, 0.0), axis_y);
    surface_draw_projected_line(surface, view, origin, ball_collision_vec3(0.0, 0.0, 0.9), axis_z);
}

static void draw_fixture_sphere_ring(
    SDL_Surface* surface,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 center,
    double radius,
    int ring_axis,
    Uint32 color) {
    const int segments = 24;
    BallRender3DProjectedPoint previous = {0, 0};
    for (int i = 0; i <= segments; ++i) {
        const double angle = ((double)i / (double)segments) * 2.0 * BALL_RIGID3D_VIEW_ARTIFACT_PI;
        const double a = cos(angle) * radius;
        const double b = sin(angle) * radius;
        BallCollisionVec3 point = center;
        if (ring_axis == 0) {
            point.x += a;
            point.y += b;
        } else if (ring_axis == 1) {
            point.x += a;
            point.z += b;
        } else {
            point.y += a;
            point.z += b;
        }
        const BallRender3DProjectedPoint current = ball_render3d_project_point(view, point);
        if (i > 0) {
            surface_draw_line(surface, previous.x_px, previous.y_px, current.x_px, current.y_px, color);
        }
        previous = current;
    }
}

static void draw_solver_fixture(SDL_Surface* surface, const BallRender3DFixtureSummary* summary) {
    const BallRender3DViewSummary* view = &summary->view;
    const Uint32 plane = artifact_color(surface->format, 82, 106, 132);
    const Uint32 sphere = artifact_color(surface->format, 230, 195, 94);
    const Uint32 contact_marker = artifact_color(surface->format, 255, 255, 255);
    const Uint32 normal = artifact_color(surface->format, 92, 210, 124);
    const double marker_m = 0.080;

    draw_basic_box(surface, view);

    const BallCollisionVec3 plane_corners[4] = {
        ball_collision_vec3(view->room_min_m.x, summary->plane_y_m, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, summary->plane_y_m, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, summary->plane_y_m, view->room_max_m.z),
        ball_collision_vec3(view->room_min_m.x, summary->plane_y_m, view->room_max_m.z),
    };
    for (int i = 0; i < 4; ++i) {
        surface_draw_projected_line(surface, view, plane_corners[i], plane_corners[(i + 1) % 4], plane);
    }

    for (int axis = 0; axis < 3; ++axis) {
        draw_fixture_sphere_ring(surface, view, summary->sphere_center_m, summary->sphere_radius_m, axis, sphere);
    }

    const BallCollisionVec3 contact = summary->contact_point_m;
    surface_draw_projected_line(
        surface,
        view,
        ball_collision_vec3(contact.x - marker_m, contact.y, contact.z),
        ball_collision_vec3(contact.x + marker_m, contact.y, contact.z),
        contact_marker);
    surface_draw_projected_line(
        surface,
        view,
        ball_collision_vec3(contact.x, contact.y - marker_m, contact.z),
        ball_collision_vec3(contact.x, contact.y + marker_m, contact.z),
        contact_marker);
    surface_draw_projected_line(
        surface,
        view,
        ball_collision_vec3(contact.x, contact.y, contact.z - marker_m),
        ball_collision_vec3(contact.x, contact.y, contact.z + marker_m),
        contact_marker);
    surface_draw_projected_line(
        surface,
        view,
        ball_collision_vec3(contact.x - marker_m, contact.y, contact.z - marker_m),
        ball_collision_vec3(contact.x + marker_m, contact.y, contact.z + marker_m),
        contact_marker);
    surface_draw_line(
        surface,
        summary->contact_point_px.x_px,
        summary->contact_point_px.y_px,
        summary->normal_end_px.x_px,
        summary->normal_end_px.y_px,
        normal);
}

static int count_non_background_pixels(SDL_Surface* surface, Uint32 background) {
    int count = 0;

    if (surface == NULL) {
        return 0;
    }

    for (int y = 0; y < surface->h; ++y) {
        const Uint32* row = (const Uint32*)((const Uint8*)surface->pixels + y * surface->pitch);
        for (int x = 0; x < surface->w; ++x) {
            if (row[x] != background) {
                ++count;
            }
        }
    }
    return count;
}

static int write_preview_bmp(
    const BallRender3DFixtureSummary* summary,
    const char* output_path,
    int* out_non_background_pixels) {
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(
        0,
        summary->view.window_width_px,
        summary->view.window_height_px,
        32,
        SDL_PIXELFORMAT_RGB888);
    if (surface == NULL) {
        fprintf(stderr, "rigid3d view artifact surface allocation failed: %s\n", SDL_GetError());
        return -1;
    }

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "rigid3d view artifact surface lock failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 background = artifact_color(surface->format, 10, 13, 18);
    draw_solver_fixture(surface, summary);
    const int non_background_pixels = count_non_background_pixels(surface, background);

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }

    const int save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr, "rigid3d view artifact preview save failed path=%s error=%s\n", output_path, SDL_GetError());
        return -1;
    }

    if (out_non_background_pixels != NULL) {
        *out_non_background_pixels = non_background_pixels;
    }
    return 0;
}

static int write_summary_json(
    const BallRender3DFixtureSummary* summary,
    const char* output_path,
    int non_background_pixels) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"rigid_3d_view_artifact\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", summary->profile_name);
    fprintf(stream, "  \"runtime_gate\": \"rigid_3d_view_artifact_v1\",\n");
    fprintf(stream, "  \"artifact_profile\": \"solver_fixture_wireframe_preview_v1\",\n");
    fprintf(stream, "  \"view_fixture_summary\": \"%s\",\n", summary->profile_name);
    fprintf(stream, "  \"view_profile\": \"%s\",\n", summary->view.profile_name);
    fprintf(stream, "  \"solver_profile\": \"%s\",\n", summary->solver.profile_name);
    fprintf(stream, "  \"projection\": \"orthographic_parallel\",\n");
    fprintf(stream, "  \"perspective_enabled\": %d,\n", summary->view.perspective_enabled);
    fprintf(stream, "  \"window_px\": [%d, %d],\n", summary->view.window_width_px, summary->view.window_height_px);
    fprintf(stream, "  \"sphere_body_id\": %d,\n", summary->solver.body_before.id);
    fprintf(stream, "  \"sphere_center_m\": [%.6f, %.6f, %.6f],\n",
            summary->sphere_center_m.x,
            summary->sphere_center_m.y,
            summary->sphere_center_m.z);
    fprintf(stream, "  \"sphere_radius_m\": %.6f,\n", summary->sphere_radius_m);
    fprintf(stream, "  \"sphere_screen_center\": [%d, %d],\n",
            summary->sphere_center_px.x_px,
            summary->sphere_center_px.y_px);
    fprintf(stream, "  \"plane_body_id\": %d,\n", summary->solver.point.body_b_id);
    fprintf(stream, "  \"contact_point_m\": [%.6f, %.6f, %.6f],\n",
            summary->contact_point_m.x,
            summary->contact_point_m.y,
            summary->contact_point_m.z);
    fprintf(stream, "  \"contact_screen\": [%d, %d],\n",
            summary->contact_point_px.x_px,
            summary->contact_point_px.y_px);
    fprintf(stream, "  \"normal_screen_end\": [%d, %d],\n",
            summary->normal_end_px.x_px,
            summary->normal_end_px.y_px);
    fprintf(stream, "  \"normal_impulse_kg_mps\": %.6f,\n", summary->solver.point.normal_impulse_kg_mps);
    fprintf(stream, "  \"normal_speed_before_mps\": %.6f,\n", summary->solver.point.normal_speed_before_mps);
    fprintf(stream, "  \"normal_speed_after_mps\": %.6f,\n", summary->solver.point.normal_speed_after_mps);
    fprintf(stream, "  \"manual_velocity_edits\": %d,\n", summary->solver.manual_velocity_edits);
    fprintf(stream, "  \"manual_angular_edits\": %d,\n", summary->solver.manual_angular_edits);
    fprintf(stream, "  \"wire_segments\": %d,\n", summary->sphere_wire_segments);
    fprintf(stream, "  \"axis_rings\": %d,\n", summary->sphere_axis_rings);
    fprintf(stream, "  \"non_background_pixels\": %d,\n", non_background_pixels);
    fprintf(stream, "  \"runtime_behavior\": \"artifact_only\",\n");
    fprintf(stream, "  \"physics_step\": \"deferred\",\n");
    fprintf(stream, "  \"random_scene\": \"deferred\",\n");
    fprintf(stream, "  \"runtime_2d\": \"unchanged\",\n");
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"preview_bmp\": \"preview.bmp\",\n");
    fprintf(stream, "    \"artifact_manifest_json\": \"artifact_manifest.json\"\n");
    fprintf(stream, "  }\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

static int write_manifest_json(
    const BallRender3DFixtureSummary* summary,
    const char* output_path,
    int non_background_pixels) {
    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return -1;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"schema_version\": \"ball_bounce_sim.rigid3d_view_artifact.v1\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", summary->profile_name);
    fprintf(stream, "  \"runtime_gate\": \"rigid_3d_view_artifact_v1\",\n");
    fprintf(stream, "  \"runtime_behavior\": \"artifact_only\",\n");
    fprintf(stream, "  \"summary_json\": \"summary.json\",\n");
    fprintf(stream, "  \"preview_bmp\": \"preview.bmp\",\n");
    fprintf(stream, "  \"non_background_pixels\": %d,\n", non_background_pixels);
    fprintf(stream, "  \"frame_count\": 1,\n");
    fprintf(stream, "  \"drawn_overlays\": [\"orthographic_box\", \"floor_grid\", \"axis_tripod\", \"sphere_wireframe\", \"plane_patch\", \"contact_marker\", \"contact_normal\"],\n");
    fprintf(stream, "  \"deferred_scopes\": [\"physics_step\", \"random_scene\", \"default_runtime\"]\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return -1;
    }
    return 0;
}

int write_rigid3d_view_artifacts(const char* profile_name, const char* output_dir) {
    BallRender3DFixtureSummary summary;
    char summary_path[PATH_MAX];
    char manifest_path[PATH_MAX];
    char preview_path[PATH_MAX];
    int non_background_pixels = 0;

    if (output_dir == NULL || output_dir[0] == '\0') {
        errno = EINVAL;
        print_artifact_errno_failure("output_dir", output_dir);
        return -1;
    }

    if (!ball_render3d_fixture_summary_init(profile_name, &summary)) {
        fprintf(
            stderr,
            "rigid3d view artifact profile init failed profile=%s\n",
            profile_name != NULL ? profile_name : "(null)");
        return -1;
    }

    if (ensure_directory_exists(output_dir) != 0) {
        print_artifact_errno_failure("mkdir", output_dir);
        return -1;
    }
    if (join_path(summary_path, sizeof(summary_path), output_dir, "summary.json") != 0 ||
        join_path(manifest_path, sizeof(manifest_path), output_dir, "artifact_manifest.json") != 0 ||
        join_path(preview_path, sizeof(preview_path), output_dir, "preview.bmp") != 0) {
        print_artifact_errno_failure("path_join", output_dir);
        return -1;
    }

    if (write_preview_bmp(&summary, preview_path, &non_background_pixels) != 0) {
        return -1;
    }
    if (non_background_pixels <= 0) {
        fprintf(stderr, "rigid3d view artifact preview is blank path=%s\n", preview_path);
        return -1;
    }
    if (write_summary_json(&summary, summary_path, non_background_pixels) != 0) {
        print_artifact_errno_failure("summary_json", summary_path);
        return -1;
    }
    if (write_manifest_json(&summary, manifest_path, non_background_pixels) != 0) {
        print_artifact_errno_failure("manifest_json", manifest_path);
        return -1;
    }

    return 0;
}
