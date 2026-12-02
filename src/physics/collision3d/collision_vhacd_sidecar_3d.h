#ifndef BALL_COLLISION_VHACD_SIDECAR_3D_H
#define BALL_COLLISION_VHACD_SIDECAR_3D_H

#include "physics/collision3d/collision_vhacd_asset_3d.h"

bool ball_collision_vhacd_sidecar_3d_write(
    const BallCollisionVhacdAsset3D* asset, const char* path);
bool ball_collision_vhacd_sidecar_3d_read(
    const char* path, BallCollisionVhacdAsset3D* out_asset);

#endif
