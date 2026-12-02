#include "render/ball_bounce_sim_viewport.h"

#include <math.h>

bool ball_bounce_sim_viewport_fit(
    int viewport_width_px,
    int viewport_height_px,
    int preferred_margin_px,
    double world_width_m,
    double world_height_m,
    BallBounceSimViewportFit* out_fit) {
    int short_side;
    int margin;
    int available_width;
    int available_height;
    double scale_x;
    double scale_y;
    int room_width;
    int room_height;
    if (!out_fit || viewport_width_px <= 0 || viewport_height_px <= 0 ||
        !isfinite(world_width_m) || !isfinite(world_height_m) ||
        world_width_m <= 0.0 || world_height_m <= 0.0) return false;
    short_side = viewport_width_px < viewport_height_px ? viewport_width_px : viewport_height_px;
    margin = short_side / 10;
    if (margin > preferred_margin_px) margin = preferred_margin_px;
    if (margin < 8) margin = 8;
    available_width = viewport_width_px - margin * 2;
    available_height = viewport_height_px - margin * 2;
    if (available_width < 1 || available_height < 1) return false;
    scale_x = (double)available_width / world_width_m;
    scale_y = (double)available_height / world_height_m;
    out_fit->pixels_per_meter = scale_x < scale_y ? scale_x : scale_y;
    room_width = (int)(world_width_m * out_fit->pixels_per_meter + 0.5);
    room_height = (int)(world_height_m * out_fit->pixels_per_meter + 0.5);
    out_fit->room = (SDL_Rect){
        (viewport_width_px - room_width) / 2,
        (viewport_height_px - room_height) / 2,
        room_width,
        room_height,
    };
    return true;
}
