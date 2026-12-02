#ifndef BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_VIEW_H
#define BALL_BOUNCE_SIM_RENDER3D_IMPORTED_COMPOUND_VIEW_H

#include "physics/rigid3d/rigid_imported_compound_lab_3d.h"
#include "render/ball_bounce_sim_render3d.h"

typedef struct BallRender3DImportedCompoundViewContract {
    BallCollisionAabb3D dynamic_initial_aabb;
    BallCollisionAabb3D dynamic_target_aabb;
    BallCollisionAabb3D static_aabb;
    BallCollisionAabb3D framing_aabb;
    BallRigid3DImportedCompoundMotionPlane motion_plane;
    bool aabb_derived;
    bool initial_contained;
    bool target_contained;
    bool full_static_contained;
} BallRender3DImportedCompoundViewContract;

bool ball_bounce_sim_render3d_imported_compound_body_aabb(
    const BallRigid3DCompoundBody* body,
    BallCollisionAabb3D* out_aabb);
bool ball_bounce_sim_render3d_imported_compound_view_init(
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DViewSummary* out_view,
    BallRender3DImportedCompoundViewContract* out_contract);

#endif
