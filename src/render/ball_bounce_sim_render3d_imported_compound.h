#ifndef BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_H
#define BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_H

#include <SDL2/SDL.h>

#include "physics/rigid3d/rigid_imported_compound_lab_3d.h"
#include "render/ball_bounce_sim_render3d.h"

typedef struct BallRender3DImportedCompoundFrameTrace {
    unsigned clear_count;
    unsigned room_count;
    unsigned static_compound_count;
    unsigned dynamic_compound_count;
    unsigned present_count;
    unsigned guide_line_count;
    unsigned feature_edge_count;
    unsigned suppressed_triangle_edges;
    unsigned center_of_mass_marker_count;
    unsigned contact_marker_count;
    unsigned supporting_face_count;
    unsigned contact_derived_supporting_face_count;
    unsigned sequence_code;
} BallRender3DImportedCompoundFrameTrace;

BallCollisionVec3 ball_bounce_sim_render3d_imported_compound_vertex_world(
    const BallRigid3DCompoundBody* body,
    size_t child_index,
    BallCollisionVec3 child_vertex);
bool ball_bounce_sim_render3d_draw_imported_compound_lab_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DImportedCompoundFrameTrace* trace);
bool ball_bounce_sim_render3d_draw_imported_compound_lab(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state);
bool ball_bounce_sim_render3d_submit_imported_compound_lab_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DImportedCompoundFrameTrace* trace);
void ball_bounce_sim_render3d_submit_imported_compound_lab(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state);

#endif
