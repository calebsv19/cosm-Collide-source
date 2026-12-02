#include "physics/collision3d/collision_vhacd_runtime_asset_3d.h"
#include "physics/collision3d/collision_mesh_source_3d.h"
#include "physics/collision3d/collision_vhacd_backend_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void ball_collision_vhacd_runtime_asset_3d_init(
    BallCollisionVhacdRuntimeAsset3D* asset) {
    if (asset != NULL) *asset = (BallCollisionVhacdRuntimeAsset3D){0};
}

void ball_collision_vhacd_runtime_asset_3d_free(
    BallCollisionVhacdRuntimeAsset3D* asset) {
    if (asset == NULL) return;
    ball_collision_compound_asset_3d_free(&asset->compound);
    for (size_t i = 0; i < asset->part_count; ++i)
        ball_collision_convex_asset_3d_free(&asset->parts[i]);
    free(asset->parts);
    ball_collision_vhacd_runtime_asset_3d_init(asset);
}

bool ball_collision_vhacd_runtime_asset_3d_validate(
    const BallCollisionVhacdRuntimeAsset3D* asset) {
    if (asset == NULL || asset->asset_id[0] == '\0' ||
        strcmp(asset->backend_version, BALL_COLLISION_VHACD_BACKEND_VERSION) != 0 ||
        asset->part_count < 2 ||
        asset->part_count > BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN ||
        asset->parts == NULL ||
        !ball_collision_compound_asset_3d_validate(&asset->compound) ||
        asset->compound.child_count != asset->part_count ||
        !asset->compound.mass_properties_from_source_solid ||
        asset->compound.volumes_non_overlapping ||
        !ball_collision_principal_frame_3d_validate(&asset->principal_frame) ||
        asset->source_hash == 0 || asset->settings_hash == 0 ||
        asset->output_hash == 0 || !(asset->source_volume_m3 > 0.0) ||
        !(asset->aggregate_hull_volume_m3 > 0.0) ||
        !isfinite(asset->aggregate_hull_volume_bias) ||
        asset->aggregate_hull_volume_bias < 0.0 ||
        asset->source_triangle_count == 0 ||
        asset->assigned_triangle_count + asset->unassigned_triangle_count !=
            asset->source_triangle_count ||
        !isfinite(asset->coverage_ratio) || asset->coverage_ratio < 0.0 ||
        asset->coverage_ratio > 1.0) return false;
    for (size_t i = 0; i < asset->part_count; ++i)
        if (!ball_collision_convex_asset_3d_validate(&asset->parts[i]) ||
            asset->compound.children[i].asset != &asset->parts[i]) return false;
    return true;
}

static bool read_part(FILE* file, BallCollisionConvexAsset3D* out_part,
                      BallCollisionCompoundChild3D* out_child) {
    char token[16], part_id[64];
    size_t vertex_count = 0, face_count = 0;
    if (fscanf(file, " %15s %63s %63s %zu %zu %la %la %la %la %la %la %la",
               token, out_child->child_id, part_id, &vertex_count, &face_count,
               &out_child->local_position_m.x, &out_child->local_position_m.y,
               &out_child->local_position_m.z, &out_child->local_orientation.w,
               &out_child->local_orientation.x, &out_child->local_orientation.y,
               &out_child->local_orientation.z) != 12 ||
        strcmp(token, "part") != 0 || vertex_count < 4 || face_count < 4)
        return false;
    CoreMeshAssetRuntimeVertex* vertices = calloc(vertex_count, sizeof(*vertices));
    CoreMeshAssetRuntimeTriangle* triangles = calloc(face_count, sizeof(*triangles));
    if (vertices == NULL || triangles == NULL) {
        free(vertices); free(triangles); return false;
    }
    BallCollisionVec3 minimum = {INFINITY, INFINITY, INFINITY};
    BallCollisionVec3 maximum = {-INFINITY, -INFINITY, -INFINITY};
    bool ok = true;
    for (size_t i = 0; ok && i < vertex_count; ++i) {
        ok = fscanf(file, " %15s %la %la %la", token,
            &vertices[i].position.x, &vertices[i].position.y,
            &vertices[i].position.z) == 4 && strcmp(token, "v") == 0;
        minimum.x = fmin(minimum.x, vertices[i].position.x);
        minimum.y = fmin(minimum.y, vertices[i].position.y);
        minimum.z = fmin(minimum.z, vertices[i].position.z);
        maximum.x = fmax(maximum.x, vertices[i].position.x);
        maximum.y = fmax(maximum.y, vertices[i].position.y);
        maximum.z = fmax(maximum.z, vertices[i].position.z);
    }
    for (size_t i = 0; ok && i < face_count; ++i) {
        ok = fscanf(file, " %15s %zu %zu %zu", token, &triangles[i].a,
                    &triangles[i].b, &triangles[i].c) == 4 &&
             strcmp(token, "f") == 0;
        strcpy(triangles[i].surface_group_id, "vhacd_runtime");
    }
    CoreMeshAssetRuntimeDocument document = {0};
    strncpy(document.contract.asset_id, part_id,
            sizeof(document.contract.asset_id) - 1);
    document.contract.asset_type = CORE_MESH_ASSET_TYPE_SOLID_MESH;
    document.contract.vertex_count = document.vertex_count = vertex_count;
    document.contract.triangle_count = document.triangle_count = face_count;
    document.contract.local_bounds = (CoreMeshAssetBounds3){
        .min = {minimum.x, minimum.y, minimum.z},
        .max = {maximum.x, maximum.y, maximum.z}};
    document.vertices = vertices;
    document.triangles = triangles;
    BallCollisionMeshSource3D source;
    BallCollisionMeshSource3DFailure source_failure;
    BallCollisionConvexAsset3DFailure asset_failure;
    ok = ok && ball_collision_mesh_source_3d_from_runtime_document(
        &document, &source, &source_failure) &&
        ball_collision_convex_asset_3d_from_mesh_source(
            &source, out_part, &asset_failure);
    free(vertices); free(triangles);
    if (ok) out_child->asset = out_part;
    return ok;
}

bool ball_collision_vhacd_runtime_asset_3d_read(
    const char* path, BallCollisionVhacdRuntimeAsset3D* out_asset) {
    if (path == NULL || path[0] == '\0' || out_asset == NULL) return false;
    FILE* file = fopen(path, "rb");
    if (file == NULL) return false;
    BallCollisionVhacdRuntimeAsset3D local = {0};
    char magic[64], token[16];
    unsigned int resolution, maximum_hulls, maximum_vertices, recursion, edge;
    double minimum_error, provenance_tolerance, maximum_bias, maximum_plane_error;
    int shrink_wrap;
    unsigned long long source_hash = 0, settings_hash = 0, output_hash = 0;
    bool ok = fscanf(file, "%63s", magic) == 1 &&
        strcmp(magic, "ball_collision_vhacd_v3") == 0 &&
        fscanf(file, " %15s %63s", token, local.backend_version) == 2 &&
        strcmp(token, "backend") == 0 &&
        fscanf(file,
            " %15s %63s %u %u %u %u %u %la %d %la %la %zu %llu %llu %llu %la %la %la %zu %zu %zu %zu %la %la",
            token, local.asset_id, &resolution, &maximum_hulls,
            &maximum_vertices, &recursion, &edge, &minimum_error, &shrink_wrap,
            &provenance_tolerance, &maximum_bias, &local.part_count,
            &source_hash, &settings_hash, &output_hash, &local.source_volume_m3,
            &local.aggregate_hull_volume_m3, &local.aggregate_hull_volume_bias,
            &local.source_triangle_count, &local.assigned_triangle_count,
            &local.unassigned_triangle_count,
            &local.multiply_assigned_triangle_count, &local.coverage_ratio,
            &maximum_plane_error) == 24 && strcmp(token, "meta") == 0;
    local.source_hash = source_hash;
    local.settings_hash = settings_hash;
    local.output_hash = output_hash;
    BallCollisionVec3 source_center;
    BallCollisionMat3D source_inertia;
    ok = ok && fscanf(file, " %15s %la %la %la", token, &source_center.x,
                      &source_center.y, &source_center.z) == 4 &&
         strcmp(token, "source_mass") == 0;
    for (size_t row = 0; ok && row < 3; ++row)
        for (size_t column = 0; ok && column < 3; ++column)
            ok = fscanf(file, " %la", &source_inertia.m[row][column]) == 1;
    ok = ok && fscanf(file, " %15s %la %la %la", token,
        &local.principal_frame.source_center_m.x,
        &local.principal_frame.source_center_m.y,
        &local.principal_frame.source_center_m.z) == 4 &&
        strcmp(token, "principal_frame") == 0;
    for (size_t row = 0; ok && row < 3; ++row)
        for (size_t column = 0; ok && column < 3; ++column)
            ok = fscanf(file, " %la",
                &local.principal_frame.principal_to_source.m[row][column]) == 1;
    ok = ok && fscanf(file, " %la %la %la",
        &local.principal_frame.unit_mass_moments_m2.x,
        &local.principal_frame.unit_mass_moments_m2.y,
        &local.principal_frame.unit_mass_moments_m2.z) == 3;
    BallCollisionVec3 center;
    BallCollisionMat3D inertia;
    ok = ok && fscanf(file, " %15s %la %la %la", token, &center.x,
                      &center.y, &center.z) == 4 && strcmp(token, "mass") == 0;
    for (size_t row = 0; ok && row < 3; ++row)
        for (size_t column = 0; ok && column < 3; ++column)
            ok = fscanf(file, " %la", &inertia.m[row][column]) == 1;
    for (size_t i = 0; ok && i < local.source_triangle_count; ++i) {
        unsigned long long triangle_hash, mask;
        size_t primary;
        ok = fscanf(file, " %15s %llu %zu %llu", token, &triangle_hash,
                    &primary, &mask) == 4 && strcmp(token, "provenance") == 0;
    }
    local.parts = calloc(local.part_count, sizeof(*local.parts));
    BallCollisionCompoundChild3D* children =
        calloc(local.part_count, sizeof(*children));
    if (local.parts == NULL || children == NULL) ok = false;
    for (size_t i = 0; ok && i < local.part_count; ++i)
        ok = read_part(file, &local.parts[i], &children[i]);
    if (ok) {
        BallCollisionCompoundAsset3DFailure failure;
        ok = ball_collision_compound_asset_3d_build(
            local.asset_id, children, local.part_count, true,
            &local.compound, &failure);
    }
    free(children);
    if (ok) {
        local.compound.volumes_non_overlapping = false;
        local.compound.mass_properties_from_source_solid = true;
        local.compound.total_volume_m3 = local.source_volume_m3;
        local.compound.local_center_of_mass_m = center;
        local.compound.unit_mass_inertia_center_m2 = inertia;
        ok = ball_collision_vhacd_runtime_asset_3d_validate(&local);
    }
    fclose(file);
    if (!ok) {
        ball_collision_vhacd_runtime_asset_3d_free(&local);
        return false;
    }
    *out_asset = local;
    return true;
}
