#ifndef BALL_BOUNCE_SIM_RENDER3D_SEEDED_COMPOUND_ROOM_H
#define BALL_BOUNCE_SIM_RENDER3D_SEEDED_COMPOUND_ROOM_H

#include "physics/rigid3d/rigid_seeded_compound_room_3d.h"
#include "session/collision_session.h"
#include "render/ball_bounce_sim_render3d_depth_surface.h"
#include "render/ball_bounce_sim_render3d.h"

typedef struct BallRender3DSeededCompoundRoomTrace {
    unsigned clear_count;
    unsigned present_count;
    unsigned room_count;
    unsigned dynamic_body_count;
    unsigned child_count;
    unsigned solid_face_count;
    unsigned culled_face_count;
    size_t depth_covered_pixel_count;
    size_t depth_rejected_fragment_count;
    unsigned feature_edge_count;
    unsigned center_of_mass_marker_count;
    unsigned velocity_cue_count;
    unsigned orientation_cue_count;
    unsigned contact_marker_count;
    unsigned contact_normal_count;
    unsigned active_child_highlight_count;
} BallRender3DSeededCompoundRoomTrace;

bool ball_bounce_sim_render3d_seeded_compound_room_view_init(
    BallRender3DViewSummary* output);
bool ball_bounce_sim_render3d_seeded_compound_room_view_init_for_profile(
    const char* profile_name,
    BallRender3DViewSummary* output);
bool ball_bounce_sim_render3d_submit_seeded_compound_room_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface,
    BallRender3DSeededCompoundRoomTrace* trace);
bool ball_bounce_sim_render3d_draw_seeded_compound_room_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface,
    BallRender3DSeededCompoundRoomTrace* trace);
void ball_bounce_sim_render3d_submit_seeded_compound_room(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface);

bool ball_bounce_sim_render3d_draw_session_snapshot(
    SDL_Renderer*, const BallRender3DViewSummary*, const BallSessionSnapshot*,
    BallRender3DDepthSurface*, BallRender3DSeededCompoundRoomTrace*);

#endif
