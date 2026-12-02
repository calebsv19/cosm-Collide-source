#include "render/ball_bounce_sim_render3d_viewport_internal.h"

int ball_render3d_view_round_to_int(double value) {
    return (int)(value >= 0.0 ? value + 0.5 : value - 0.5);
}

double ball_render3d_view_raw_x(const BallRender3DViewSummary* summary, BallCollisionVec3 point_m) {
    return point_m.x * summary->axis_x_screen_x +
        point_m.y * summary->axis_y_screen_x +
        point_m.z * summary->axis_z_screen_x;
}

double ball_render3d_view_raw_y(const BallRender3DViewSummary* summary, BallCollisionVec3 point_m) {
    return point_m.x * summary->axis_x_screen_y +
        point_m.y * summary->axis_y_screen_y +
        point_m.z * summary->axis_z_screen_y;
}

BallRender3DProjectedPoint ball_render3d_project_point(
    const BallRender3DViewSummary* summary,
    BallCollisionVec3 point_m) {
    if (!summary) {
        return (BallRender3DProjectedPoint){0, 0};
    }
    const double raw_x = ball_render3d_view_raw_x(summary, point_m);
    const double raw_y = ball_render3d_view_raw_y(summary, point_m);
    return (BallRender3DProjectedPoint){
        ball_render3d_view_round_to_int(
            (double)summary->screen_center_px.x_px +
            (raw_x - summary->raw_center_x) * summary->pixels_per_meter),
        ball_render3d_view_round_to_int(
            (double)summary->screen_center_px.y_px +
            (raw_y - summary->raw_center_y) * summary->pixels_per_meter),
    };
}

void ball_render3d_view_box_corners(const BallRender3DViewSummary* summary, BallCollisionVec3 corners[8]) {
    const BallCollisionVec3 min = summary->room_min_m;
    const BallCollisionVec3 max = summary->room_max_m;
    if (summary->z_up_coordinates) {
        corners[0] = (BallCollisionVec3){min.x,min.y,min.z};
        corners[1] = (BallCollisionVec3){max.x,min.y,min.z};
        corners[2] = (BallCollisionVec3){max.x,max.y,min.z};
        corners[3] = (BallCollisionVec3){min.x,max.y,min.z};
        corners[4] = (BallCollisionVec3){min.x,min.y,max.z};
        corners[5] = (BallCollisionVec3){max.x,min.y,max.z};
        corners[6] = (BallCollisionVec3){max.x,max.y,max.z};
        corners[7] = (BallCollisionVec3){min.x,max.y,max.z};
        return;
    }
    corners[0] = (BallCollisionVec3){min.x, min.y, min.z};
    corners[1] = (BallCollisionVec3){max.x, min.y, min.z};
    corners[2] = (BallCollisionVec3){max.x, min.y, max.z};
    corners[3] = (BallCollisionVec3){min.x, min.y, max.z};
    corners[4] = (BallCollisionVec3){min.x, max.y, min.z};
    corners[5] = (BallCollisionVec3){max.x, max.y, min.z};
    corners[6] = (BallCollisionVec3){max.x, max.y, max.z};
    corners[7] = (BallCollisionVec3){min.x, max.y, max.z};
}

bool ball_render3d_view_recompute_fit(BallRender3DViewSummary* summary) {
    BallCollisionVec3 corners[8];
    double raw_min_x;
    double raw_max_x;
    double raw_min_y;
    double raw_max_y;
    double raw_width;
    double raw_height;
    double available_width;
    double available_height;
    double scale_x;
    double scale_y;
    if (!summary) return false;
    ball_render3d_view_box_corners(summary, corners);
    raw_min_x = raw_max_x = ball_render3d_view_raw_x(summary, corners[0]);
    raw_min_y = raw_max_y = ball_render3d_view_raw_y(summary, corners[0]);
    for (int i = 1; i < 8; ++i) {
        const double x = ball_render3d_view_raw_x(summary, corners[i]);
        const double y = ball_render3d_view_raw_y(summary, corners[i]);
        if (x < raw_min_x) raw_min_x = x;
        if (x > raw_max_x) raw_max_x = x;
        if (y < raw_min_y) raw_min_y = y;
        if (y > raw_max_y) raw_max_y = y;
    }
    raw_width = raw_max_x - raw_min_x;
    raw_height = raw_max_y - raw_min_y;
    available_width = (double)(summary->window_width_px - summary->margin_px * 2);
    available_height = (double)(summary->window_height_px - summary->margin_px * 2);
    if (!(raw_width > 0.0) || !(raw_height > 0.0) ||
        !(available_width > 0.0) || !(available_height > 0.0)) return false;
    scale_x = available_width / raw_width;
    scale_y = available_height / raw_height;
    summary->pixels_per_meter = scale_x < scale_y ? scale_x : scale_y;
    summary->raw_center_x = (raw_min_x + raw_max_x) * 0.5;
    summary->raw_center_y = (raw_min_y + raw_max_y) * 0.5;
    summary->projected_min_x_px = ball_render3d_view_round_to_int(
        (double)summary->screen_center_px.x_px +
        (raw_min_x - summary->raw_center_x) * summary->pixels_per_meter);
    summary->projected_max_x_px = ball_render3d_view_round_to_int(
        (double)summary->screen_center_px.x_px +
        (raw_max_x - summary->raw_center_x) * summary->pixels_per_meter);
    summary->projected_min_y_px = ball_render3d_view_round_to_int(
        (double)summary->screen_center_px.y_px +
        (raw_min_y - summary->raw_center_y) * summary->pixels_per_meter);
    summary->projected_max_y_px = ball_render3d_view_round_to_int(
        (double)summary->screen_center_px.y_px +
        (raw_max_y - summary->raw_center_y) * summary->pixels_per_meter);
    return true;
}

bool ball_render3d_view_summary_resize(BallRender3DViewSummary* summary,
                                      int window_width_px,
                                      int window_height_px) {
    int short_side;
    if (!summary || window_width_px <= 0 || window_height_px <= 0) return false;
    short_side = window_width_px < window_height_px ? window_width_px : window_height_px;
    summary->window_width_px = window_width_px;
    summary->window_height_px = window_height_px;
    summary->margin_px = short_side / 10;
    if (summary->margin_px > 72) summary->margin_px = 72;
    if (summary->margin_px < 12) summary->margin_px = 12;
    summary->screen_center_px.x_px = window_width_px / 2;
    summary->screen_center_px.y_px = window_height_px / 2;
    return ball_render3d_view_recompute_fit(summary);
}
