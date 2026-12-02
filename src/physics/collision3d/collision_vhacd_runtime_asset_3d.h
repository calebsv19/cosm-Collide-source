#ifndef BALL_COLLISION_VHACD_RUNTIME_ASSET_3D_H
#define BALL_COLLISION_VHACD_RUNTIME_ASSET_3D_H

#include "physics/collision3d/collision_compound_principal_3d.h"

typedef struct BallCollisionVhacdRuntimeAsset3D {
    char asset_id[64];
    char backend_version[64];
    size_t part_count;
    BallCollisionConvexAsset3D* parts;
    BallCollisionCompoundAsset3D compound;
    BallCollisionPrincipalFrame3D principal_frame;
    uint64_t source_hash, settings_hash, output_hash;
    double source_volume_m3;
    double aggregate_hull_volume_m3;
    double aggregate_hull_volume_bias;
    size_t source_triangle_count;
    size_t assigned_triangle_count;
    size_t unassigned_triangle_count;
    size_t multiply_assigned_triangle_count;
    double coverage_ratio;
} BallCollisionVhacdRuntimeAsset3D;

void ball_collision_vhacd_runtime_asset_3d_init(
    BallCollisionVhacdRuntimeAsset3D* asset);
void ball_collision_vhacd_runtime_asset_3d_free(
    BallCollisionVhacdRuntimeAsset3D* asset);
bool ball_collision_vhacd_runtime_asset_3d_validate(
    const BallCollisionVhacdRuntimeAsset3D* asset);
bool ball_collision_vhacd_runtime_asset_3d_read(
    const char* path, BallCollisionVhacdRuntimeAsset3D* out_asset);

#endif
