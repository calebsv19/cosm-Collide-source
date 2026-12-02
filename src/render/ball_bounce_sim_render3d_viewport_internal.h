#ifndef BALL_BOUNCE_SIM_RENDER3D_VIEWPORT_INTERNAL_H
#define BALL_BOUNCE_SIM_RENDER3D_VIEWPORT_INTERNAL_H

#include "render/ball_bounce_sim_render3d.h"

int ball_render3d_view_round_to_int(double value);
double ball_render3d_view_raw_x(const BallRender3DViewSummary* summary, BallCollisionVec3 point_m);
double ball_render3d_view_raw_y(const BallRender3DViewSummary* summary, BallCollisionVec3 point_m);
void ball_render3d_view_box_corners(const BallRender3DViewSummary* summary, BallCollisionVec3 corners[8]);
bool ball_render3d_view_recompute_fit(BallRender3DViewSummary* summary);

#endif
