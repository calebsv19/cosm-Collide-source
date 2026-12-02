#ifndef BALL_COLLISION_CONVEX_ASSET_PRINCIPAL_3D_H
#define BALL_COLLISION_CONVEX_ASSET_PRINCIPAL_3D_H
#include "physics/collision3d/collision_convex_asset_3d.h"
typedef struct BallCollisionPrincipalFrame3D {
  BallCollisionVec3 source_center_m;
  BallCollisionMat3D principal_to_source;
  BallCollisionVec3 unit_mass_moments_m2;
} BallCollisionPrincipalFrame3D;
bool ball_collision_convex_asset_principalize_3d(
    const BallCollisionConvexAsset3D *source, const char *asset_id,
    BallCollisionConvexAsset3D *out_asset,
    BallCollisionPrincipalFrame3D *out_frame);
bool ball_collision_principal_frame_3d_validate(
    const BallCollisionPrincipalFrame3D *frame);
bool ball_collision_principal_frame_3d_from_inertia(
    BallCollisionVec3 source_center_m,
    BallCollisionMat3D unit_mass_inertia_center_m2,
    BallCollisionPrincipalFrame3D *out_frame);
#endif
