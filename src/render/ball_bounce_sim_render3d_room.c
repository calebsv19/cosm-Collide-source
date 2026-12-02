#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d.h"
#include "render/ball_bounce_sim_render3d_viewport_internal.h"

static void draw_line(
    SDL_Renderer* renderer,
    BallRender3DProjectedPoint a,
    BallRender3DProjectedPoint b) {
    ball_scene_line(renderer, a.x_px, a.y_px, b.x_px, b.y_px);
}

void ball_bounce_sim_render3d_draw_basic_room(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* summary) {
    if (!renderer || !summary) return;
    BallCollisionVec3 corners[8];
    BallRender3DProjectedPoint projected[8];
    ball_render3d_view_box_corners(summary, corners);
    for (int i = 0; i < 8; ++i) projected[i] = ball_render3d_project_point(summary, corners[i]);

    SDL_SetRenderDrawColor(renderer, 34, 45, 58, 255);
    for (int i = 1; i < 5; ++i) {
        const double t = (double)i / 5.0;
        const double x = summary->room_min_m.x + summary->room_width_m * t;
        if (summary->z_up_coordinates) {
            const double y = summary->room_min_m.y + summary->room_depth_m * t;
            const double floor_z = summary->room_min_m.z;
            draw_line(renderer,
                ball_render3d_project_point(summary, ball_collision_vec3(x,summary->room_min_m.y,floor_z)),
                ball_render3d_project_point(summary, ball_collision_vec3(x,summary->room_max_m.y,floor_z)));
            draw_line(renderer,
                ball_render3d_project_point(summary, ball_collision_vec3(summary->room_min_m.x,y,floor_z)),
                ball_render3d_project_point(summary, ball_collision_vec3(summary->room_max_m.x,y,floor_z)));
            continue;
        }
        const double z = summary->room_min_m.z + summary->room_depth_m * t;
        draw_line(renderer,
                  ball_render3d_project_point(summary, ball_collision_vec3(x, 0.0, summary->room_min_m.z)),
                  ball_render3d_project_point(summary, ball_collision_vec3(x, 0.0, summary->room_max_m.z)));
        draw_line(renderer,
                  ball_render3d_project_point(summary, ball_collision_vec3(summary->room_min_m.x, 0.0, z)),
                  ball_render3d_project_point(summary, ball_collision_vec3(summary->room_max_m.x, 0.0, z)));
    }

    static const int edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
        {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };
    SDL_SetRenderDrawColor(renderer, 65, 83, 104, 255);
    for (int i = 4; i < 8; ++i) draw_line(renderer, projected[edges[i][0]], projected[edges[i][1]]);
    SDL_SetRenderDrawColor(renderer, 118, 228, 204, 255);
    for (int i = 0; i < 4; ++i) draw_line(renderer, projected[edges[i][0]], projected[edges[i][1]]);
    SDL_SetRenderDrawColor(renderer, 92, 126, 158, 255);
    for (int i = 8; i < 12; ++i) draw_line(renderer, projected[edges[i][0]], projected[edges[i][1]]);

    const BallRender3DProjectedPoint origin = ball_render3d_project_point(summary, ball_collision_vec3(0.0, 0.0, 0.0));
    SDL_SetRenderDrawColor(renderer, 228, 92, 92, 255);
    draw_line(renderer, origin, ball_render3d_project_point(summary, ball_collision_vec3(0.9, 0.0, 0.0)));
    SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
    draw_line(renderer, origin, ball_render3d_project_point(summary, ball_collision_vec3(0.0, 0.9, 0.0)));
    SDL_SetRenderDrawColor(renderer, 92, 150, 228, 255);
    draw_line(renderer, origin, ball_render3d_project_point(summary, ball_collision_vec3(0.0, 0.0, 0.9)));
}
