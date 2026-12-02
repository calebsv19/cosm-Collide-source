#ifndef BALL_RIGID_COMPOUND_GRAVITY_SUPPORT_3D_H
#define BALL_RIGID_COMPOUND_GRAVITY_SUPPORT_3D_H

#include "physics/rigid3d/rigid_support_patch_3d.h"

typedef enum BallRigid3DCompoundGravitySupportMode {
    BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_NONE = 0,
    BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_POINT,
    BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_EDGE
} BallRigid3DCompoundGravitySupportMode;

typedef struct BallRigid3DCompoundGravitySupportResult {
    BallRigid3DCompoundGravitySupportMode mode;
    size_t candidate_count;
    size_t hull_point_count;
    BallRigid3DSupportPatch source_patch;
} BallRigid3DCompoundGravitySupportResult;

/* Reduces an unstable lowest compound feature to the real point or hull edge
 * nearest the projected center of mass. A COM-containing face is deliberately
 * rejected here and remains owned by the supporting-face manifold path. */
bool ball_rigid3d_compound_gravity_boundary_manifold(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    BallCollisionVec3 normal_from_a_to_b,
    double plane_tolerance_m,
    double penetration_depth_m,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DCompoundGravitySupportResult* out_result);

#endif
