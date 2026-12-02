// SPDX-License-Identifier: Apache-2.0

#include "render/ball_bounce_sim_render3d_ccd_compare.h"
#include "render/ball_ui_painter.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

typedef struct ComparePanel {
    SDL_Rect rect;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
} ComparePanel;

typedef struct ComparePoint {
    int x;
    int y;
} ComparePoint;

static void draw_text(SDL_Renderer *renderer, int x, int y, int scale,
                      const char *text, SDL_Color color) {
    CoreFontTextSizeTier tier = scale >= 3 ? CORE_FONT_TEXT_SIZE_TITLE :
        scale == 2 ? CORE_FONT_TEXT_SIZE_BASIC : CORE_FONT_TEXT_SIZE_CAPTION;
    ball_ui_painter_label(renderer, x, y, tier, color, text);
}

static ComparePoint project(
    const ComparePanel* panel,
    BallCollisionVec3 point) {
    const double fx = (point.x - panel->min_x) /
        (panel->max_x - panel->min_x);
    const double fy = (point.y - panel->min_y) /
        (panel->max_y - panel->min_y);
    return (ComparePoint){
        panel->rect.x + (int)lrint(fx * (double)panel->rect.w),
        panel->rect.y + panel->rect.h -
            (int)lrint(fy * (double)panel->rect.h)};
}

static void draw_line(
    SDL_Renderer* renderer,
    ComparePoint a,
    ComparePoint b) {
    ball_ui_painter_line(renderer, a.x, a.y, b.x, b.y);
}

static void draw_circle(
    SDL_Renderer* renderer,
    const ComparePanel* panel,
    BallCollisionVec3 center,
    double radius) {
    ComparePoint previous = project(panel, ball_collision_vec3(
        center.x + radius, center.y, center.z));
    for (int segment = 1; segment <= 32; ++segment) {
        const double angle = 6.2831853071795864769 *
            (double)segment / 32.0;
        const ComparePoint next = project(panel, ball_collision_vec3(
            center.x + cos(angle) * radius,
            center.y + sin(angle) * radius,
            center.z));
        draw_line(renderer, previous, next);
        previous = next;
    }
}

static BallCollisionQuat3D quat_mul(
    BallCollisionQuat3D lhs,
    BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionVec3 quat_rotate(
    BallCollisionQuat3D orientation,
    BallCollisionVec3 vector) {
    const double length = sqrt(
        orientation.w * orientation.w + orientation.x * orientation.x +
        orientation.y * orientation.y + orientation.z * orientation.z);
    if (!(length > 0.0)) return vector;
    const BallCollisionQuat3D q = {
        orientation.w / length, orientation.x / length,
        orientation.y / length, orientation.z / length};
    const BallCollisionQuat3D conjugate = {q.w, -q.x, -q.y, -q.z};
    const BallCollisionQuat3D rotated = quat_mul(
        quat_mul(q, (BallCollisionQuat3D){0.0, vector.x, vector.y, vector.z}),
        conjugate);
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static void draw_box(
    SDL_Renderer* renderer,
    const ComparePanel* panel,
    BallCollisionVec3 center,
    BallCollisionVec3 half_extents,
    BallCollisionQuat3D orientation) {
    BallCollisionVec3 corners[4];
    int index = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            corners[index++] = ball_collision_geometry_vec3_add(center,
                quat_rotate(orientation, ball_collision_vec3(
                    (double)sx * half_extents.x,
                    (double)sy * half_extents.y, 0.0)));
        }
    }
    static const int edges[4][2] = {{0,2},{2,3},{3,1},{1,0}};
    for (int i = 0; i < 4; ++i)
        draw_line(renderer, project(panel, corners[edges[i][0]]),
            project(panel, corners[edges[i][1]]));
    draw_line(renderer, project(panel, corners[0]), project(panel, corners[3]));
}

static void draw_wedge(
    SDL_Renderer* renderer,
    const ComparePanel* panel,
    const BallRigid3DCcdVisualCompareLane* lane) {
    const int indices[3] = {0, 1, 2};
    ComparePoint points[3];
    for (int i = 0; i < 3; ++i) {
        const BallCollisionVec3 local = ball_collision_geometry_vec3_sub(
            lane->static_hull.local_vertices[indices[i]],
            lane->static_hull.local_centroid_m);
        points[i] = project(panel, ball_collision_geometry_vec3_add(
            lane->static_body.position_m, local));
    }
    draw_line(renderer, points[0], points[1]);
    draw_line(renderer, points[1], points[2]);
    draw_line(renderer, points[2], points[0]);
}

static void draw_dashed_trajectory(
    SDL_Renderer* renderer,
    const ComparePanel* panel,
    BallCollisionVec3 start,
    BallCollisionVec3 endpoint) {
    for (int segment = 0; segment < 12; segment += 2) {
        const double a = (double)segment / 12.0;
        const double b = (double)(segment + 1) / 12.0;
        const BallCollisionVec3 delta = ball_collision_geometry_vec3_sub(
            endpoint, start);
        draw_line(renderer,
            project(panel, ball_collision_geometry_vec3_add(start,
                ball_collision_geometry_vec3_scale(delta, a))),
            project(panel, ball_collision_geometry_vec3_add(start,
                ball_collision_geometry_vec3_scale(delta, b))));
    }
}

static void draw_panel(
    SDL_Renderer* renderer,
    const BallRigid3DCcdVisualCompareState* state,
    int lane_index,
    const ComparePanel* panel) {
    const BallRigid3DCcdVisualCompareLane* lane = &state->lanes[lane_index];
    const SDL_Color accent = lane->ccd_enabled
        ? (SDL_Color){82, 224, 150, 255}
        : (SDL_Color){244, 104, 104, 255};
    SDL_SetRenderDrawColor(renderer, 18, 24, 34, 255);
    ball_ui_painter_fill_current(renderer, &panel->rect);
    SDL_SetRenderDrawColor(renderer, accent.r, accent.g, accent.b, accent.a);
    ball_ui_painter_border_current(renderer, &panel->rect);
    draw_text(renderer, panel->rect.x + 12, panel->rect.y + 10, 2,
        lane->ccd_enabled ? "CCD ON" : "DISCRETE CONTROL", accent);
    draw_text(renderer, panel->rect.x + 12, panel->rect.y + 30, 2,
        lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL
            ? "WALL IMPACT" : "WEDGE SLOPE", (SDL_Color){194,205,220,255});

    SDL_Rect clip = panel->rect;
    clip.y += 54;
    clip.h -= 54;
    ball_ui_painter_clip(renderer, &clip);
    SDL_SetRenderDrawColor(renderer, 64, 78, 96, 255);
    const ComparePoint floor_a = project(panel,
        ball_collision_vec3(panel->min_x, 0.0, 0.0));
    const ComparePoint floor_b = project(panel,
        ball_collision_vec3(panel->max_x, 0.0, 0.0));
    draw_line(renderer, floor_a, floor_b);
    SDL_SetRenderDrawColor(renderer, 88, 104, 124, 255);
    draw_dashed_trajectory(renderer, panel,
        lane->start_position_m, lane->endpoint_position_m);
    if (lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL) {
        SDL_SetRenderDrawColor(renderer, 236, 196, 86, 255);
        draw_box(renderer, panel, lane->static_body.position_m,
            lane->static_body.shape.data.box.half_extents_m,
            lane->static_body.orientation);
    } else {
        SDL_SetRenderDrawColor(renderer, 236, 196, 86, 255);
        draw_wedge(renderer, panel, lane);
    }
    if (lane->event_executed && lane->ccd_caught &&
        lane->result.response.earliest_toi_fraction >= 0.0 &&
        lane->result.response.earliest_toi_fraction <= 1.0) {
        const BallCollisionVec3 toi_center = ball_collision_geometry_vec3_add(
            lane->start_position_m,
            ball_collision_geometry_vec3_scale(
                ball_collision_geometry_vec3_sub(
                    lane->endpoint_position_m, lane->start_position_m),
                lane->result.response.earliest_toi_fraction));
        const ComparePoint toi = project(panel, toi_center);
        SDL_SetRenderDrawColor(renderer, 246, 226, 112, 255);
        draw_line(renderer, (ComparePoint){toi.x - 7, toi.y - 7},
            (ComparePoint){toi.x + 7, toi.y + 7});
        draw_line(renderer, (ComparePoint){toi.x - 7, toi.y + 7},
            (ComparePoint){toi.x + 7, toi.y - 7});
        draw_text(renderer, toi.x + 10, toi.y - 10, 1, "TOI",
            (SDL_Color){246,226,112,255});
    }
    const BallCollisionVec3 display_position =
        ball_rigid3d_ccd_visual_compare_display_position(state, lane_index);
    SDL_SetRenderDrawColor(renderer, accent.r, accent.g, accent.b, accent.a);
    if (lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL) {
        draw_circle(renderer, panel, display_position,
            lane->dynamic_body.shape.data.sphere.radius_m);
    } else {
        draw_box(renderer, panel, display_position,
            lane->dynamic_body.shape.data.box.half_extents_m,
            lane->event_executed ? lane->dynamic_body.orientation
                : ball_collision_quat3d_identity());
    }
    ball_ui_painter_clip(renderer, NULL);
    if (lane->event_executed) {
        const char* status = lane->ccd_caught
            ? (lane->angular_response ? "RESULT: CAUGHT / ANGULAR RESPONSE"
                                      : "RESULT: CAUGHT")
            : "RESULT: TUNNELED";
        ball_ui_painter_clip(renderer, &panel->rect);
        draw_text(renderer, panel->rect.x + 12,
            panel->rect.y + panel->rect.h - 20, 1, status, accent);
        ball_ui_painter_clip(renderer, NULL);
    }
}

void ball_bounce_sim_render3d_draw_ccd_compare(
    SDL_Renderer* renderer,
    const BallRigid3DCcdVisualCompareState* state) {
    if (renderer == NULL ||
        !ball_rigid3d_ccd_visual_compare_state_validate(state)) return;
    SDL_SetRenderDrawColor(renderer, 8, 11, 17, 255);
    ball_ui_painter_begin_canvas(renderer);
    ball_ui_painter_clear_current(renderer);
    draw_text(renderer, 38, 20, 3, "RIGID CCD VISUAL COMPARISON",
        (SDL_Color){228,235,244,255});
    draw_text(renderer, 38, 48, 1,
        state->loop_frame < BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES
            ? "SWEEP PREVIEW" : "SOLVER RESULT HOLD",
        (SDL_Color){146,166,192,255});
    int width = 0, height = 0;
    SDL_RenderGetLogicalSize(renderer, &width, &height);
    if (width <= 0 || height <= 0) SDL_GetRendererOutputSize(renderer, &width, &height);
    draw_text(renderer, width - 180, 48, 1, "Q/ESC TO CLOSE",
        (SDL_Color){146,166,192,255});
    const int panel_width = (width - 76 - 20) / 2;
    const int panel_height = (height - 76 - 24 - 20) / 2;
    if (panel_width <= 0 || panel_height <= 0) return;
    const int right = 38 + panel_width + 20, bottom = 76 + panel_height + 20;
    const ComparePanel panels[4] = {
        {{38, 76, panel_width, panel_height}, -2.4, 1.4, -1.5, 1.5},
        {{right, 76, panel_width, panel_height}, -2.4, 1.4, -1.5, 1.5},
        {{38, bottom, panel_width, panel_height}, -1.0, 1.4, -0.35, 2.8},
        {{right, bottom, panel_width, panel_height}, -1.0, 1.4, -0.35, 2.8},
    };
    for (int i = 0; i < 4; ++i) draw_panel(renderer, state, i, &panels[i]);
}

void ball_bounce_sim_render3d_submit_ccd_compare(
    SDL_Renderer* renderer,
    const BallRigid3DCcdVisualCompareState* state) {
    ball_bounce_sim_render3d_draw_ccd_compare(renderer, state);
    SDL_RenderPresent(renderer);
}
