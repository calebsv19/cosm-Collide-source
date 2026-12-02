#ifndef BALL_BOUNCE_SIM_RENDER3D_SEEDED_COMPOUND_PAIR_H
#define BALL_BOUNCE_SIM_RENDER3D_SEEDED_COMPOUND_PAIR_H

#include "physics/rigid3d/rigid_seeded_compound_pair_3d.h"
#include "render/ball_bounce_sim_render3d_depth_surface.h"

bool ball_bounce_sim_render3d_seeded_compound_pair_view_init(
    BallRender3DViewSummary* output);
bool ball_bounce_sim_render3d_draw_seeded_compound_pair(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundPairState3D* state,
    BallRender3DDepthSurface* depth_surface);
bool ball_bounce_sim_render3d_submit_seeded_compound_pair(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundPairState3D* state,
    BallRender3DDepthSurface* depth_surface);

#endif
