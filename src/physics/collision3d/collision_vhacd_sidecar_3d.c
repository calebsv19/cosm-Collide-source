#include "physics/collision3d/collision_source_capacity_3d.h"
#include "physics/collision3d/collision_vhacd_sidecar_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool write_mass(FILE* file, const char* label, BallCollisionVec3 center,
                       BallCollisionMat3D inertia) {
    if (fprintf(file, "%s %a %a %a", label, center.x, center.y, center.z) <= 0)
        return false;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            if (fprintf(file, " %a", inertia.m[row][column]) <= 0)
                return false;
    return fprintf(file, "\n") > 0;
}

static bool write_principal_frame(FILE* file,
                                  const BallCollisionPrincipalFrame3D* frame) {
    if (fprintf(file, "principal_frame %a %a %a", frame->source_center_m.x,
                frame->source_center_m.y, frame->source_center_m.z) <= 0)
        return false;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            if (fprintf(file, " %a", frame->principal_to_source.m[row][column]) <= 0)
                return false;
    return fprintf(file, " %a %a %a\n", frame->unit_mass_moments_m2.x,
                   frame->unit_mass_moments_m2.y,
                   frame->unit_mass_moments_m2.z) > 0;
}

#include "collision_vhacd_owned_sidecar_3d.inc"

bool ball_collision_vhacd_sidecar_3d_write(
    const BallCollisionVhacdAsset3D* asset, const char* path) {
    if (!ball_collision_vhacd_asset_3d_validate(asset) || path == NULL ||
        path[0] == '\0')
        return false;
    if(asset->config.source_owned_representation && !ball_collision_vhacd_asset_3d_owned_geometry_passes(asset))return false;
    char temporary[1024];
    if (snprintf(temporary, sizeof(temporary), "%s.tmp", path) <= 0 ||
        strlen(temporary) >= sizeof(temporary) - 1)
        return false;
    FILE* file = fopen(temporary, "wb");
    if (file == NULL) return false;
    const BallCollisionVhacdConfig3D* backend = &asset->config.backend;
    bool ok = asset->compound_principalized &&
        fprintf(file, "%s\nbackend %s\n",asset->config.source_owned_representation?(asset->config.backend.maximum_hulls>64?"ball_collision_vhacd_v5":"ball_collision_vhacd_v4"):"ball_collision_vhacd_v3",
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
                      ball_collision_vhacd_backend_3d_version(backend)) > 0 &&
        fprintf(file,
                "meta %s %u %u %u %u %u %a %d %a %a %zu %llu %llu %llu "
                "%a %a %a %zu %zu %zu %zu %a %a\n",
                asset->asset_id, backend->resolution, backend->maximum_hulls,
                backend->maximum_vertices_per_hull,
                backend->maximum_recursion_depth, backend->minimum_edge_length,
                backend->minimum_volume_percent_error,
                backend->shrink_wrap ? 1 : 0,
                asset->config.provenance_relative_tolerance,
                asset->config.maximum_aggregate_hull_volume_bias,
                asset->part_count, (unsigned long long)asset->source_hash,
                (unsigned long long)asset->settings_hash,
                (unsigned long long)asset->output_hash, asset->source_volume_m3,
                asset->aggregate_hull_volume_m3,
                asset->aggregate_hull_volume_bias,
                asset->provenance.source_triangle_count,
                asset->provenance.assigned_triangle_count,
                asset->provenance.unassigned_triangle_count,
                asset->provenance.multiply_assigned_triangle_count,
                asset->provenance.coverage_ratio,
                asset->provenance.maximum_surface_plane_error_m) > 0 &&
        write_mass(file, "source_mass", asset->source_center_of_mass_m,
                   asset->source_unit_mass_inertia_center_m2) &&
        write_principal_frame(file, &asset->principal_frame) &&
        write_mass(file, "mass", asset->compound.local_center_of_mass_m,
                   asset->compound.unit_mass_inertia_center_m2);
    if(ok && asset->config.source_owned_representation)ok=write_owned_quality(file,asset);
    for (size_t i = 0; ok && i < asset->provenance.source_triangle_count; ++i) {
        ok = fprintf(file, "provenance %llu %zu %llu\n",
                     (unsigned long long)
                         asset->provenance.source_triangle_hash_by_triangle[i],
                     asset->provenance.primary_child_by_triangle[i],
                     (unsigned long long)
                         asset->provenance.child_mask_by_triangle[i].words[0]) > 0;
        if(ok && asset->config.source_owned_representation)ok=fprintf(file,"proximity %llu\n",(unsigned long long)asset->provenance.proximity_mask_by_triangle[i].words[0])>0;
        if(ok && asset->config.backend.maximum_hulls>64){
            ok=fprintf(file,"upper_masks")>0;
            for(size_t w=1;ok&&w<4;w++)ok=fprintf(file," %llu %llu",(unsigned long long)asset->provenance.child_mask_by_triangle[i].words[w],(unsigned long long)asset->provenance.proximity_mask_by_triangle[i].words[w])>0;
            if(ok)ok=fprintf(file,"\n")>0;
        }
    }
    for (size_t i = 0; ok && i < asset->part_count; ++i) {
        const BallCollisionConvexAsset3D* part = &asset->parts[i];
        const BallCollisionCompoundChild3D* child = &asset->compound.children[i];
        ok = fprintf(file,
                     "part %s %s %zu %zu %a %a %a %a %a %a %a\n",
                     child->child_id, part->asset_id, part->vertex_count,
                     part->face_count, child->local_position_m.x,
                     child->local_position_m.y, child->local_position_m.z,
                     child->local_orientation.w, child->local_orientation.x,
                     child->local_orientation.y, child->local_orientation.z) > 0;
        for (size_t vertex = 0; ok && vertex < part->vertex_count; ++vertex)
            ok = fprintf(file, "v %a %a %a\n",
                         part->local_vertices[vertex].x,
                         part->local_vertices[vertex].y,
                         part->local_vertices[vertex].z) > 0;
        for (size_t face = 0; ok && face < part->face_count; ++face)
            ok = fprintf(file, "f %zu %zu %zu\n",
                         part->faces[face].vertex_indices[0],
                         part->faces[face].vertex_indices[1],
                         part->faces[face].vertex_indices[2]) > 0;
    }
    if (fclose(file) != 0) ok = false;
    if (!ok || rename(temporary, path) != 0) {
        remove(temporary);
        return false;
    }
    return true;
}

static bool read_part(FILE* file, BallCollisionConvexAsset3D* out_part,
                      BallCollisionCompoundChild3D* out_child) {
    char token[16];
    char part_id[64];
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
        free(vertices);
        free(triangles);
        return false;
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
        strcpy(triangles[i].surface_group_id, "vhacd");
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
    free(vertices);
    free(triangles);
    if (ok) out_child->asset = out_part;
    return ok;
}

bool ball_collision_vhacd_sidecar_3d_read(
    const char* path, BallCollisionVhacdAsset3D* out_asset) {
    if (path == NULL || path[0] == '\0' || out_asset == NULL) return false;
    FILE* file = fopen(path, "rb");
    if (file == NULL) return false;
    BallCollisionVhacdAsset3D local = {0};
    char magic[64], token[16], backend_version[64];
    int shrink_wrap = 0;
    unsigned long long source_hash = 0, settings_hash = 0, output_hash = 0;
    bool ok = fscanf(file, "%63s", magic) == 1;
    const bool is_v5 = ok && strcmp(magic,"ball_collision_vhacd_v5")==0;
    const bool is_v4 = is_v5 || (ok && strcmp(magic,"ball_collision_vhacd_v4")==0);
    const bool is_v3 = is_v4 || (ok && strcmp(magic, "ball_collision_vhacd_v3") == 0);
    const bool is_v2 = ok && strcmp(magic, "ball_collision_vhacd_v2") == 0;
    ok = (is_v2 || is_v3) &&
        fscanf(file, " %15s %63s", token, backend_version) == 2 &&
        strcmp(token, "backend") == 0 &&
        ((is_v4 && ((strcmp(backend_version,BALL_COLLISION_SOURCE_PATCH_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OWNED_VERSION)==0) || (((((strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_CONNECTED_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_LAYER_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_FEATURE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_FEATURE_LEGACY_VERSION)==0))) || strcmp(backend_version, BALL_COLLISION_VHACD_BACKEND_VERSION) == 0 ||
         (is_v3 && (strcmp(backend_version, BALL_COLLISION_VHACD_THIN_FEATURE_VERSION) == 0 ||
                    strcmp(backend_version, BALL_COLLISION_SOURCE_PARTITION_VERSION) == 0 ||
                    strcmp(backend_version, BALL_COLLISION_SOURCE_BOUNDARY_VERSION) == 0 ||
                    (strcmp(backend_version, BALL_COLLISION_SOURCE_JOINT_VERSION) == 0 || strcmp(backend_version, BALL_COLLISION_SOURCE_JOINT_LEGACY_VERSION) == 0)))) &&
        fscanf(file,
               " %15s %63s %u %u %u %u %u %la %d %la %la %zu %llu %llu "
               "%llu %la %la %la %zu %zu %zu %zu %la %la",
               token, local.asset_id, &local.config.backend.resolution,
               &local.config.backend.maximum_hulls,
               &local.config.backend.maximum_vertices_per_hull,
               &local.config.backend.maximum_recursion_depth,
               &local.config.backend.minimum_edge_length,
               &local.config.backend.minimum_volume_percent_error,
               &shrink_wrap, &local.config.provenance_relative_tolerance,
               &local.config.maximum_aggregate_hull_volume_bias,
               &local.part_count, &source_hash, &settings_hash, &output_hash,
               &local.source_volume_m3, &local.aggregate_hull_volume_m3,
               &local.aggregate_hull_volume_bias,
               &local.provenance.source_triangle_count,
               &local.provenance.assigned_triangle_count,
               &local.provenance.unassigned_triangle_count,
               &local.provenance.multiply_assigned_triangle_count,
               &local.provenance.coverage_ratio,
               &local.provenance.maximum_surface_plane_error_m) == 24 &&
        strcmp(token, "meta") == 0 && local.part_count > 0 &&
        local.part_count <= (is_v5?256u:64u) &&
        (!is_v5 || (local.config.backend.maximum_hulls==256 && strcmp(backend_version,BALL_COLLISION_SOURCE_PATCH_VERSION)==0)) &&
        (is_v5 || local.config.backend.maximum_hulls<=64) &&
        local.provenance.source_triangle_count > 0;
    local.legacy_source_feature_recipe=ok && strcmp(backend_version,BALL_COLLISION_SOURCE_FEATURE_LEGACY_VERSION)==0;
    local.config.source_patch_candidate=ok && strcmp(backend_version,BALL_COLLISION_SOURCE_PATCH_VERSION)==0;
    local.config.source_outline_joint=ok && strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0;
    local.config.source_outline_refinement=ok && (strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_VERSION)==0);
    local.config.source_connected_grouping=ok && ((strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_CONNECTED_VERSION)==0);
    local.config.source_thin_grouping=ok && (((strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_CONNECTED_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_LAYER_VERSION)==0);
    local.config.source_feature_refinement=ok && (local.config.source_patch_candidate || (((((strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OUTLINE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_CONNECTED_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_LAYER_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_FEATURE_VERSION)==0) || strcmp(backend_version,BALL_COLLISION_SOURCE_FEATURE_LEGACY_VERSION)==0));
    local.config.source_owned_representation=ok && (local.config.source_feature_refinement || (strcmp(backend_version,BALL_COLLISION_SOURCE_PATCH_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_OWNED_VERSION)==0));
    ok=ok && (is_v4==local.config.source_owned_representation) && (!is_v4 || local.provenance.source_triangle_count<=BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES);
    local.legacy_source_joint_recipe = ok && strcmp(backend_version,BALL_COLLISION_SOURCE_JOINT_LEGACY_VERSION)==0;
    local.config.source_joint_repartition = ok && (strcmp(backend_version,BALL_COLLISION_SOURCE_JOINT_VERSION)==0 || strcmp(backend_version,BALL_COLLISION_SOURCE_JOINT_LEGACY_VERSION)==0);
    local.config.source_boundary_refinement = ok &&
        (strcmp(backend_version,BALL_COLLISION_SOURCE_BOUNDARY_VERSION)==0 || local.config.source_joint_repartition);
    local.config.source_partition_refinement = ok &&
        (strcmp(backend_version, BALL_COLLISION_SOURCE_PARTITION_VERSION) == 0 ||
         local.config.source_owned_representation || local.config.source_boundary_refinement);
    local.config.backend.thin_feature_mode = ok &&
        (strcmp(backend_version, BALL_COLLISION_VHACD_THIN_FEATURE_VERSION) == 0 ||
         local.config.source_partition_refinement);
    local.config.backend.shrink_wrap = shrink_wrap != 0;
    local.source_hash = source_hash;
    local.settings_hash = settings_hash;
    local.output_hash = output_hash;
    BallCollisionVec3 center = {0};
    BallCollisionMat3D inertia = {0};
    if (is_v3) {
        ok = ok && fscanf(file, " %15s %la %la %la", token,
                          &local.source_center_of_mass_m.x,
                          &local.source_center_of_mass_m.y,
                          &local.source_center_of_mass_m.z) == 4 &&
             strcmp(token, "source_mass") == 0;
        for (size_t row = 0; ok && row < 3; ++row)
            for (size_t column = 0; ok && column < 3; ++column)
                ok = fscanf(file, " %la",
                            &local.source_unit_mass_inertia_center_m2.m[row][column]) == 1;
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
    }
    ok = ok && fscanf(file, " %15s %la %la %la", token, &center.x, &center.y,
                      &center.z) == 4 && strcmp(token, "mass") == 0;
    for (size_t row = 0; ok && row < 3; ++row)
        for (size_t column = 0; ok && column < 3; ++column)
            ok = fscanf(file, " %la", &inertia.m[row][column]) == 1;
    if(ok && is_v4)ok=read_owned_quality(file,&local);
    if (!ok) goto failure;
    local.provenance.source_triangle_hash_by_triangle =
        malloc(local.provenance.source_triangle_count * sizeof(uint64_t));
    local.provenance.primary_child_by_triangle =
        malloc(local.provenance.source_triangle_count * sizeof(size_t));
    local.provenance.child_mask_by_triangle =
        calloc(1,local.provenance.source_triangle_count * sizeof(BallCollisionChildMask3D));
    if(is_v4)local.provenance.proximity_mask_by_triangle=calloc(local.provenance.source_triangle_count,sizeof(BallCollisionChildMask3D));
    local.parts = calloc(local.part_count, sizeof(*local.parts));
    BallCollisionCompoundChild3D* children =
        calloc(local.part_count, sizeof(*children));
    if (local.provenance.source_triangle_hash_by_triangle == NULL ||
        local.provenance.primary_child_by_triangle == NULL ||
        local.provenance.child_mask_by_triangle == NULL || local.parts == NULL ||
        children == NULL || (is_v4 && !local.provenance.proximity_mask_by_triangle)) {
        free(children);
        goto failure;
    }
    for (size_t i = 0; ok && i < local.provenance.source_triangle_count; ++i) {
        unsigned long long triangle_hash = 0, child_mask = 0;
        ok = fscanf(file, " %15s %llu %zu %llu", token, &triangle_hash,
                    &local.provenance.primary_child_by_triangle[i],
                    &child_mask) == 4 && strcmp(token, "provenance") == 0;
        local.provenance.source_triangle_hash_by_triangle[i] = triangle_hash;
        local.provenance.child_mask_by_triangle[i].words[0] = child_mask;
        if(ok && is_v4){unsigned long long proximity=0;ok=fscanf(file," %15s %llu",token,&proximity)==2 && strcmp(token,"proximity")==0;local.provenance.proximity_mask_by_triangle[i].words[0]=proximity;}
        if(ok && is_v5){
            ok=fscanf(file," %15s",token)==1 && strcmp(token,"upper_masks")==0;
            for(size_t w=1;ok&&w<4;w++){
                unsigned long long owner=0,near=0;ok=fscanf(file," %llu %llu",&owner,&near)==2;
                local.provenance.child_mask_by_triangle[i].words[w]=owner;
                local.provenance.proximity_mask_by_triangle[i].words[w]=near;
            }
        }
    }
    for (size_t i = 0; ok && i < local.part_count; ++i)
        ok = read_part(file, &local.parts[i], &children[i]);
    char trailing = '\0';
    if (ok) ok = fscanf(file, " %c", &trailing) == EOF;
    if (ok) {
        BallCollisionCompoundAsset3DFailure failure;
        ok = ball_collision_compound_asset_3d_build(
            local.asset_id, children, local.part_count, true, &local.compound,
            &failure);
    }
    free(children);
    if (!ok) goto failure;
    local.compound.volumes_non_overlapping = false;
    local.compound.mass_properties_from_source_solid = true;
    local.compound.total_volume_m3 = local.source_volume_m3;
    local.compound.local_center_of_mass_m = center;
    local.compound.unit_mass_inertia_center_m2 = inertia;
    local.compound_principalized = is_v3;
    if (is_v2) {
        local.source_center_of_mass_m = center;
        local.source_unit_mass_inertia_center_m2 = inertia;
    }
    if (!ball_collision_vhacd_asset_3d_validate(&local) || (is_v4 && !ball_collision_vhacd_asset_3d_owned_geometry_passes(&local))) goto failure;
    fclose(file);
    *out_asset = local;
    return true;

failure:
    fclose(file);
    ball_collision_vhacd_asset_3d_free(&local);
    return false;
}
