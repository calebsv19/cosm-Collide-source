#ifndef BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_PAIR_H
#define BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_PAIR_H

#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"
#include "render/ball_bounce_sim_render3d.h"

typedef struct BallRender3DImportedCompoundPairContract {
    BallCollisionAabb3D initial_pair_aabb;
    BallCollisionAabb3D framing_aabb;
    bool aabb_derived;
    bool initial_contained;
} BallRender3DImportedCompoundPairContract;

typedef struct BallRender3DImportedCompoundPairTrace {
    unsigned clear_count;
    unsigned present_count;
    unsigned dynamic_body_count;
    unsigned child_count;
    unsigned child_palette_assignment_count;
    unsigned active_contact_child_highlight_count;
    unsigned feature_edge_count;
    unsigned contact_marker_count;
    unsigned current_contact_normal_count;
    unsigned first_contact_snapshot_count;
    unsigned first_contact_normal_count;
    unsigned center_of_mass_marker_count;
    unsigned support_evidence_count;
    unsigned room_line_count;
    unsigned top_view_inset_count;
    unsigned top_view_body_count;
    unsigned top_view_feature_edge_count;
} BallRender3DImportedCompoundPairTrace;

bool ball_bounce_sim_render3d_imported_compound_pair_view_init(
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DViewSummary* out_view,
    BallRender3DImportedCompoundPairContract* out_contract);
bool ball_bounce_sim_render3d_draw_imported_compound_pair_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DImportedCompoundPairTrace* trace);
bool ball_bounce_sim_render3d_draw_imported_compound_pair(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state);
bool ball_bounce_sim_render3d_submit_imported_compound_pair_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DImportedCompoundPairTrace* trace);
void ball_bounce_sim_render3d_submit_imported_compound_pair(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state);

#endif
