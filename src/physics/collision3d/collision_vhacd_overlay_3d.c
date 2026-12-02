#include "physics/collision3d/collision_vhacd_overlay_3d.h"

#include <stdio.h>
#include <string.h>

bool ball_collision_vhacd_overlay_3d_write_obj(
    const BallCollisionVhacdAsset3D* asset, const char* path,
    BallCollisionVhacdOverlayStats3D* out_stats) {
    if (!ball_collision_vhacd_asset_3d_validate(asset) || path == NULL ||
        path[0] == '\0' || out_stats == NULL)
        return false;
    if(asset->config.source_owned_representation && !ball_collision_vhacd_asset_3d_owned_geometry_passes(asset))return false;
    char temporary[1024];
    if (snprintf(temporary, sizeof(temporary), "%s.tmp", path) <= 0 ||
        strlen(temporary) >= sizeof(temporary) - 1)
        return false;
    FILE* file = fopen(temporary, "wb");
    if (file == NULL) return false;
    BallCollisionVhacdOverlayStats3D stats = {
        .child_count = asset->part_count,
        .provenance_triangle_count =
            asset->provenance.source_triangle_count};
    bool ok = fprintf(file,
                      "# Ball Bounce VHACD collision overlay\n"
                      "# backend %s\n# source_hash %llu\n"
                      "# output_hash %llu\n# coverage %a\n",
                      asset->config.source_patch_candidate ? BALL_COLLISION_SOURCE_PATCH_VERSION :
                      asset->config.source_outline_joint ? BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION :
                      asset->config.source_outline_refinement ? BALL_COLLISION_SOURCE_OUTLINE_VERSION :
                      asset->config.source_connected_grouping ? BALL_COLLISION_SOURCE_CONNECTED_VERSION :
                      asset->config.source_thin_grouping ? BALL_COLLISION_SOURCE_LAYER_VERSION :
                      asset->config.source_feature_refinement ? (asset->legacy_source_feature_recipe?BALL_COLLISION_SOURCE_FEATURE_LEGACY_VERSION:BALL_COLLISION_SOURCE_FEATURE_VERSION) :
                      asset->config.source_owned_representation ? BALL_COLLISION_SOURCE_OWNED_VERSION :
                      asset->config.source_joint_repartition ? (asset->legacy_source_joint_recipe ? BALL_COLLISION_SOURCE_JOINT_LEGACY_VERSION : BALL_COLLISION_SOURCE_JOINT_VERSION) :
                      asset->config.source_boundary_refinement ? BALL_COLLISION_SOURCE_BOUNDARY_VERSION :
        asset->config.source_partition_refinement ? BALL_COLLISION_SOURCE_PARTITION_VERSION :
                      ball_collision_vhacd_backend_3d_version(&asset->config.backend),
                      (unsigned long long)asset->source_hash,
                      (unsigned long long)asset->output_hash,
                      asset->provenance.coverage_ratio) > 0;
    for (size_t i = 0; ok &&
         i < asset->provenance.source_triangle_count; ++i)
        ok = fprintf(file, "# provenance %llu %zu %llu\n",
                     (unsigned long long)
                         asset->provenance.source_triangle_hash_by_triangle[i],
                     asset->provenance.primary_child_by_triangle[i],
                     (unsigned long long)
                         asset->provenance.child_mask_by_triangle[i].words[0]) > 0;
    size_t vertex_offset = 1;
    for (size_t child = 0; ok && child < asset->part_count; ++child) {
        const BallCollisionConvexAsset3D* part = &asset->parts[child];
        ok = fprintf(file,
                     "g collision_child_%03zu\n"
                     "# color_hsv %zu 0.72 0.95\n"
                     "usemtl collision_child_%03zu\n",
                     child, (child * 137u) % 360u, child) > 0;
        for (size_t vertex = 0; ok && vertex < part->vertex_count; ++vertex)
            ok = fprintf(file, "v %a %a %a\n",
                         part->local_vertices[vertex].x,
                         part->local_vertices[vertex].y,
                         part->local_vertices[vertex].z) > 0;
        for (size_t face = 0; ok && face < part->face_count; ++face)
            ok = fprintf(file, "f %zu %zu %zu\n",
                         vertex_offset + part->faces[face].vertex_indices[0],
                         vertex_offset + part->faces[face].vertex_indices[1],
                         vertex_offset + part->faces[face].vertex_indices[2]) > 0;
        stats.vertex_count += part->vertex_count;
        stats.triangle_count += part->face_count;
        vertex_offset += part->vertex_count;
    }
    if (fclose(file) != 0) ok = false;
    if (!ok || rename(temporary, path) != 0) {
        remove(temporary);
        return false;
    }
    *out_stats = stats;
    return true;
}
