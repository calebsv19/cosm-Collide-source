#ifndef BALL_COLLISION_VHACD_OVERLAY_3D_H
#define BALL_COLLISION_VHACD_OVERLAY_3D_H

#include "physics/collision3d/collision_vhacd_asset_3d.h"

typedef struct BallCollisionVhacdOverlayStats3D {
    size_t child_count;
    size_t vertex_count;
    size_t triangle_count;
    size_t provenance_triangle_count;
} BallCollisionVhacdOverlayStats3D;

bool ball_collision_vhacd_overlay_3d_write_obj(
    const BallCollisionVhacdAsset3D* asset, const char* path,
    BallCollisionVhacdOverlayStats3D* out_stats);

#endif
