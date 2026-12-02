#include "physics/collision3d/collision_vhacd_asset_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/collision3d/collision_source_partition_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void set_failure(BallCollisionVhacdAssetFailure3D failure,
                        BallCollisionVhacdAssetFailure3D* output) {
    if (output != NULL) *output = failure;
}

BallCollisionVhacdAssetConfig3D ball_collision_vhacd_asset_3d_default_config(void) {
    return (BallCollisionVhacdAssetConfig3D){
        .backend = ball_collision_vhacd_config_3d(
            BALL_COLLISION_VHACD_PRESET_3D_BALANCED),
        .provenance_relative_tolerance = 0.002,
        .maximum_aggregate_hull_volume_bias = 0.50};
}

void ball_collision_vhacd_asset_3d_init(BallCollisionVhacdAsset3D* asset) {
    if (asset != NULL) *asset = (BallCollisionVhacdAsset3D){0};
}

void ball_collision_vhacd_asset_3d_free(BallCollisionVhacdAsset3D* asset) {
    if (asset == NULL) return;
    ball_collision_compound_asset_3d_free(&asset->compound);
    for (size_t i = 0; asset->parts && i < asset->part_count; ++i)
        ball_collision_convex_asset_3d_free(&asset->parts[i]);
    free(asset->parts);
    free(asset->provenance.source_triangle_hash_by_triangle);
    free(asset->provenance.primary_child_by_triangle);
    free(asset->provenance.child_mask_by_triangle);
    free(asset->provenance.proximity_mask_by_triangle);
    ball_collision_vhacd_asset_3d_init(asset);
}

static bool config_valid(const BallCollisionVhacdAssetConfig3D* config) {
    return config != NULL &&
           (!config->source_patch_candidate || (config->source_owned_representation && config->source_feature_refinement)) &&
           (!config->source_outline_joint || config->source_outline_refinement) &&
           (!config->source_outline_refinement || config->source_connected_grouping) &&
           (!config->source_connected_grouping || config->source_thin_grouping) &&
           (!config->source_thin_grouping || config->source_feature_refinement) &&
           (!config->source_feature_refinement || config->source_owned_representation) &&
           (!config->source_owned_representation || (config->source_partition_refinement && !config->source_boundary_refinement && !config->source_joint_repartition && config->maximum_aggregate_hull_volume_bias<=.05 && config->backend.maximum_vertices_per_hull<=128)) &&
           (!config->source_joint_repartition || config->source_boundary_refinement) &&
           (!config->source_boundary_refinement || config->source_partition_refinement) &&
           (!config->source_partition_refinement ||
            (config->backend.thin_feature_mode && config->backend.maximum_hulls >= 2)) &&
           config->backend.resolution >= 10000 &&
           config->backend.resolution <= 10000000 &&
           config->backend.maximum_hulls >= 1 &&
           (config->backend.maximum_hulls <= 64 ||
            (config->backend.maximum_hulls == 256 && config->source_patch_candidate)) &&
           config->backend.maximum_vertices_per_hull >= 4 &&
           config->backend.maximum_vertices_per_hull <= 256 &&
           config->backend.maximum_recursion_depth >= 1 &&
           config->backend.maximum_recursion_depth <= 15 &&
           config->backend.minimum_edge_length >= 1 &&
           config->backend.minimum_edge_length <= 32 &&
           isfinite(config->backend.minimum_volume_percent_error) &&
           config->backend.minimum_volume_percent_error > 0.0 &&
           config->backend.minimum_volume_percent_error <= 10.0 &&
           isfinite(config->provenance_relative_tolerance) &&
           config->provenance_relative_tolerance >= 0.0 &&
           config->provenance_relative_tolerance <= 0.05 &&
           isfinite(config->maximum_aggregate_hull_volume_bias) &&
           config->maximum_aggregate_hull_volume_bias >= 0.0 &&
           config->maximum_aggregate_hull_volume_bias <= 10.0;
}

static BallCollisionVec3 source_vertex(const BallCollisionMeshSource3D* source,
                                       size_t index) {
    const CoreObjectVec3 point = source->vertices[index].position;
    return ball_collision_vec3(point.x, point.y, point.z);
}

/* Backend-child topology only: zero-area geometry must not hide an open,
 * disconnected, nonmanifold or inconsistently wound index shell. Original
 * source-solid intake remains exclusively in collision_mesh_source_3d. */
typedef struct VhacdChildEdge { size_t lo, hi, from, to; } VhacdChildEdge;
static int child_edge_order(const void* lhs, const void* rhs) {
    const VhacdChildEdge* a = lhs; const VhacdChildEdge* b = rhs;
    if (a->lo != b->lo) return a->lo < b->lo ? -1 : 1;
    if (a->hi != b->hi) return a->hi < b->hi ? -1 : 1;
    if (a->from != b->from) return a->from < b->from ? -1 : 1;
    return a->to < b->to ? -1 : a->to > b->to;
}
static size_t child_root(size_t* parents, size_t v) {
    while (parents[v] != v) { parents[v] = parents[parents[v]]; v = parents[v]; }
    return v;
}
static bool child_shell_closed(const CoreMeshAssetRuntimeDocument* doc) {
    if (doc->vertex_count < 4 || doc->vertex_count > 256 ||
        doc->triangle_count != 2 * doc->vertex_count - 4) return false;
    VhacdChildEdge* edges = calloc(doc->triangle_count * 3, sizeof(*edges));
    if (!edges) return false;
    size_t parents[256];
    for (size_t i = 0; i < doc->vertex_count; ++i) parents[i] = i;
    for (size_t i = 0; i < doc->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle t = doc->triangles[i];
        const size_t ids[3] = {t.a, t.b, t.c};
        for (size_t k = 0; k < 3; ++k) {
            size_t a = ids[k], b = ids[(k + 1) % 3];
            if (a >= doc->vertex_count || b >= doc->vertex_count || a == b) { free(edges); return false; }
            parents[child_root(parents, b)] = child_root(parents, a);
            edges[3*i+k] = (VhacdChildEdge){a < b ? a : b, a < b ? b : a, a, b};
        }
    }
    qsort(edges, doc->triangle_count * 3, sizeof(*edges), child_edge_order);
    bool ok = true;
    for (size_t i = 0; ok && i < doc->triangle_count * 3;) {
        size_t end = i + 1;
        while (end < doc->triangle_count * 3 && edges[end].lo == edges[i].lo && edges[end].hi == edges[i].hi) ++end;
        ok = end - i == 2 && edges[i].from == edges[i+1].to && edges[i].to == edges[i+1].from;
        i = end;
    }
    for (size_t i = 1; ok && i < doc->vertex_count; ++i)
        ok = child_root(parents, i) == child_root(parents, 0);
    free(edges); return ok;
}

static bool build_part(const char* source_id,
                       size_t part_index,
                       const BallCollisionVhacdHull3D* hull,
                       BallCollisionConvexAsset3D* out_part) {
    /* Bounds follow the backend's existing <=256-vertex convex-child contract.
     * Validate the entire payload before any possible retessellation. */
    if (!source_id || !*source_id || !out_part || !hull ||
        !hull->points_xyz || !hull->triangle_indices ||
        hull->point_count < 4 || hull->point_count > 256 ||
        hull->triangle_count < 4 || hull->triangle_count > 2*hull->point_count-4)
        return false;
    for (size_t i = 0; i < hull->point_count * 3; ++i)
        if (!isfinite(hull->points_xyz[i])) return false;
    for (size_t i = 0; i < hull->triangle_count; ++i) {
        const uint32_t* t = hull->triangle_indices + 3*i;
        if (t[0] >= hull->point_count || t[1] >= hull->point_count || t[2] >= hull->point_count ||
            t[0] == t[1] || t[1] == t[2] || t[2] == t[0]) return false;
    }
    CoreMeshAssetRuntimeVertex* vertices =
        calloc(hull->point_count, sizeof(*vertices));
    CoreMeshAssetRuntimeTriangle* triangles =
        calloc(hull->triangle_count, sizeof(*triangles));
    if (vertices == NULL || triangles == NULL) {
        free(vertices);
        free(triangles);
        return false;
    }
    BallCollisionAabb3D bounds = {
        .min_m = {INFINITY, INFINITY, INFINITY},
        .max_m = {-INFINITY, -INFINITY, -INFINITY}};
    for (size_t i = 0; i < hull->point_count; ++i) {
        const double x = hull->points_xyz[i * 3 + 0];
        const double y = hull->points_xyz[i * 3 + 1];
        const double z = hull->points_xyz[i * 3 + 2];
        vertices[i].position = (CoreObjectVec3){x, y, z};
        bounds.min_m.x = fmin(bounds.min_m.x, x);
        bounds.min_m.y = fmin(bounds.min_m.y, y);
        bounds.min_m.z = fmin(bounds.min_m.z, z);
        bounds.max_m.x = fmax(bounds.max_m.x, x);
        bounds.max_m.y = fmax(bounds.max_m.y, y);
        bounds.max_m.z = fmax(bounds.max_m.z, z);
    }
    for (size_t i = 0; i < hull->triangle_count; ++i) {
        triangles[i].a = hull->triangle_indices[i * 3 + 0];
        triangles[i].b = hull->triangle_indices[i * 3 + 1];
        triangles[i].c = hull->triangle_indices[i * 3 + 2];
        strcpy(triangles[i].surface_group_id, "vhacd");
    }
    /* VHACD may retain points that no output triangle references. Compact only
     * those unused output points before the strict source-solid validator; the
     * hull surface and its winding are unchanged. Original source intake stays
     * strict, and every retained hull vertex must still pass all solid checks. */
    size_t* remap = calloc(hull->point_count, sizeof(*remap));
    if (remap == NULL) { free(vertices); free(triangles); return false; }
    for (size_t i = 0; i < hull->triangle_count; ++i) {
        const size_t ids[3] = {triangles[i].a, triangles[i].b, triangles[i].c};
        for (size_t k = 0; k < 3; ++k) {
            if (ids[k] >= hull->point_count) {
                free(remap); free(vertices); free(triangles); return false;
            }
            remap[ids[k]] = 1;
        }
    }
    size_t used_count = 0;
    bounds = (BallCollisionAabb3D){
        .min_m = {INFINITY, INFINITY, INFINITY},
        .max_m = {-INFINITY, -INFINITY, -INFINITY}};
    for (size_t i = 0; i < hull->point_count; ++i) {
        if (!remap[i]) continue;
        remap[i] = used_count;
        vertices[used_count++] = vertices[i];
        const CoreObjectVec3 p = vertices[used_count - 1].position;
        bounds.min_m.x = fmin(bounds.min_m.x, p.x);
        bounds.min_m.y = fmin(bounds.min_m.y, p.y);
        bounds.min_m.z = fmin(bounds.min_m.z, p.z);
        bounds.max_m.x = fmax(bounds.max_m.x, p.x);
        bounds.max_m.y = fmax(bounds.max_m.y, p.y);
        bounds.max_m.z = fmax(bounds.max_m.z, p.z);
    }
    for (size_t i = 0; i < hull->triangle_count; ++i) {
        triangles[i].a = remap[triangles[i].a];
        triangles[i].b = remap[triangles[i].b];
        triangles[i].c = remap[triangles[i].c];
    }
    free(remap);
    CoreMeshAssetRuntimeDocument document = {0};
    snprintf(document.contract.asset_id, sizeof(document.contract.asset_id),
             "%.48s.vh%03zu", source_id, part_index);
    document.contract.asset_type = CORE_MESH_ASSET_TYPE_SOLID_MESH;
    document.contract.vertex_count = document.vertex_count = used_count;
    document.contract.triangle_count = document.triangle_count =
        hull->triangle_count;
    document.contract.local_bounds = (CoreMeshAssetBounds3){
        .min = {bounds.min_m.x, bounds.min_m.y, bounds.min_m.z},
        .max = {bounds.max_m.x, bounds.max_m.y, bounds.max_m.z}};
    document.vertices = vertices;
    document.triangles = triangles;
    BallCollisionMeshSource3D part_source;
    BallCollisionMeshSource3DFailure source_failure;
    BallCollisionConvexAsset3DFailure asset_failure;
    const bool source_ok = ball_collision_mesh_source_3d_from_runtime_document(
        &document, &part_source, &source_failure);
    bool ok = source_ok && ball_collision_convex_asset_3d_from_mesh_source(
        &part_source, out_part, &asset_failure);
    /* A backend child is defined by its referenced convex point set. Its
     * triangulation may be non-convex or contain a collinear facet. The latter
     * fails mesh geometry intake first, so check its full index shell separately
     * before retessellating. Never hull the original concave source or join
     * children. Source mass, coverage, volume and physical gates are unchanged. */
    const bool degenerate_child = !source_ok &&
        source_failure == BALL_COLLISION_MESH_SOURCE_3D_FAILURE_DEGENERATE &&
        child_shell_closed(&document);
    if (!ok && (degenerate_child || (source_ok &&
        asset_failure == BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NON_CONVEX))) {
        BallCollisionVec3* points = calloc(used_count, sizeof(*points));
        if (points != NULL) {
            for (size_t i = 0; i < used_count; ++i) {
                const CoreObjectVec3 p = vertices[i].position;
                points[i] = (BallCollisionVec3){p.x, p.y, p.z};
            }
            BallCollisionConvexHullBuild3DFailure hull_failure;
            ok = ball_collision_convex_hull_build_3d_from_points(
                document.contract.asset_id, points, used_count, out_part,
                &hull_failure);
            free(points);
        }
    }
    free(vertices);
    free(triangles);
    return ok;
}

static bool source_partition_hull(const char* id,
                                   const BallCollisionVec3* points, size_t count,
                                   size_t maximum_vertices,
                                   BallCollisionConvexAsset3D* out, void* user) {
    (void)user;
    if (count > 65536) return false;
    double* flat = calloc(count * 3, sizeof(*flat));
    if (!flat) return false;
    for (size_t i=0;i<count;++i) {
        flat[3*i]=points[i].x; flat[3*i+1]=points[i].y; flat[3*i+2]=points[i].z;
    }
    BallCollisionVhacdHull3D hull = {0};
    const bool ok = ball_collision_vhacd_hull_3d_from_points(
        flat,count,(uint32_t)maximum_vertices,&hull) && build_part(id,0,&hull,out);
    ball_collision_vhacd_hull_3d_free(&hull);
    free(flat);
    return ok;
}
/* Feature-profile fallback for ill-conditioned backend tessellations. Rebuild
 * the same clipped region point set, never the original concave source or a
 * different child union. Keep output atomic and the caller's vertex/patch,
 * source, volume, coverage and complete geometry gates unchanged. */
static bool source_partition_feature_hull(const char *id,
 const BallCollisionVec3 *points,size_t count,size_t maximum_vertices,
 BallCollisionConvexAsset3D *out,void *user) {
 if(source_partition_hull(id,points,count,maximum_vertices,out,user))return true;
 /* Bound the incremental builder's input as well as the existing output cap. */
 if(count>1024)return false;
 BallCollisionConvexAsset3D local={0};BallCollisionConvexHullBuild3DFailure failure;
 if(!ball_collision_convex_hull_build_3d_from_points(id,points,count,&local,&failure))return false;
 if(local.vertex_count>maximum_vertices||!ball_collision_convex_asset_3d_validate(&local)){
  ball_collision_convex_asset_3d_free(&local);return false;
 }
 *out=local;return true;
}
static uint64_t source_partition_settings_hash(uint64_t parent, double target_error) {
    const unsigned char* p = (const unsigned char*)BALL_COLLISION_SOURCE_PARTITION_VERSION;
    for (size_t i=0;i<sizeof(BALL_COLLISION_SOURCE_PARTITION_VERSION);++i) {
        parent ^= p[i]; parent *= UINT64_C(1099511628211);
    }
    if (target_error == 0.0) target_error = 0.0;
    const unsigned char* value = (const unsigned char*)&target_error;
    for (size_t i=0;i<sizeof(target_error);++i) {
        parent ^= value[i]; parent *= UINT64_C(1099511628211);
    }
    return parent;
}

static uint64_t source_boundary_settings_hash(uint64_t parent, double band) {
    const unsigned char *tag=(const unsigned char*)BALL_COLLISION_SOURCE_BOUNDARY_VERSION;
    for(size_t i=0;i<sizeof(BALL_COLLISION_SOURCE_BOUNDARY_VERSION);i++) {
        parent^=tag[i];parent*=UINT64_C(1099511628211);
    }
    if(band==0)band=0;
    const unsigned char *value=(const unsigned char*)&band;
    for(size_t i=0;i<sizeof(band);i++){parent^=value[i];parent*=UINT64_C(1099511628211);}
    return parent;
}

static uint64_t source_joint_settings_hash(uint64_t parent) {
    const unsigned char *tag=(const unsigned char*)BALL_COLLISION_SOURCE_JOINT_VERSION;
    for(size_t i=0;i<sizeof(BALL_COLLISION_SOURCE_JOINT_VERSION);i++){parent^=tag[i];parent*=UINT64_C(1099511628211);}
    return parent;
}

static double point_plane_error(const BallCollisionConvexAsset3D* part,
                                BallCollisionVec3 point) {
    double maximum = -INFINITY;
    for (size_t i = 0; i < part->face_count; ++i) {
        const BallCollisionConvexAssetFace3D* face = &part->faces[i];
        const BallCollisionVec3 plane_point =
            part->local_vertices[face->vertex_indices[0]];
        const double error = ball_collision_geometry_vec3_dot(
            face->outward_normal,
            ball_collision_geometry_vec3_sub(point, plane_point));
        maximum = fmax(maximum, error);
    }
    return maximum;
}

typedef struct CanonicalTriangle {
    BallCollisionVec3 points[3];
} CanonicalTriangle;

static int compare_point(const void* lhs, const void* rhs) {
    const BallCollisionVec3* a = lhs;
    const BallCollisionVec3* b = rhs;
    if (a->x != b->x) return a->x < b->x ? -1 : 1;
    if (a->y != b->y) return a->y < b->y ? -1 : 1;
    if (a->z != b->z) return a->z < b->z ? -1 : 1;
    return 0;
}

static int compare_triangle(const void* lhs, const void* rhs) {
    const CanonicalTriangle* a = lhs;
    const CanonicalTriangle* b = rhs;
    for (size_t i = 0; i < 3; ++i) {
        const int order = compare_point(&a->points[i], &b->points[i]);
        if (order != 0) return order;
    }
    return 0;
}

static uint64_t triangle_hash(const CanonicalTriangle* triangle) {
    uint64_t hash = UINT64_C(1469598103934665603);
    const unsigned char* bytes = (const unsigned char*)triangle->points;
    for (size_t i = 0; i < sizeof(triangle->points); ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static bool build_provenance(const BallCollisionMeshSource3D* source,
                             double relative_tolerance,
                             BallCollisionVhacdAsset3D* asset) {
    BallCollisionVhacdProvenance3D provenance = {0};
    provenance.source_triangle_count = source->triangle_count;
    provenance.source_triangle_hash_by_triangle =
        malloc(source->triangle_count * sizeof(uint64_t));
    provenance.primary_child_by_triangle =
        malloc(source->triangle_count * sizeof(size_t));
    provenance.child_mask_by_triangle =
        calloc(source->triangle_count, sizeof(BallCollisionChildMask3D));
    CanonicalTriangle* canonical =
        malloc(source->triangle_count * sizeof(*canonical));
    if (provenance.source_triangle_hash_by_triangle == NULL ||
        provenance.primary_child_by_triangle == NULL ||
        canonical == NULL ||
        provenance.child_mask_by_triangle == NULL) {
        free(provenance.source_triangle_hash_by_triangle);
        free(provenance.primary_child_by_triangle);
        free(provenance.child_mask_by_triangle);
        free(canonical);
        return false;
    }
    for (size_t i = 0; i < source->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
        canonical[i].points[0] = source_vertex(source, triangle.a);
        canonical[i].points[1] = source_vertex(source, triangle.b);
        canonical[i].points[2] = source_vertex(source, triangle.c);
        for (size_t point = 0; point < 3; ++point) {
            if (canonical[i].points[point].x == 0.0)
                canonical[i].points[point].x = 0.0;
            if (canonical[i].points[point].y == 0.0)
                canonical[i].points[point].y = 0.0;
            if (canonical[i].points[point].z == 0.0)
                canonical[i].points[point].z = 0.0;
        }
        qsort(canonical[i].points, 3, sizeof(canonical[i].points[0]),
              compare_point);
    }
    qsort(canonical, source->triangle_count, sizeof(*canonical),
          compare_triangle);
    const BallCollisionVec3 span = ball_collision_geometry_vec3_sub(
        source->local_bounds.max_m, source->local_bounds.min_m);
    const double tolerance = relative_tolerance *
        fmax(1.0, ball_collision_geometry_vec3_length(span));
    double maximum_error = 0.0;
    for (size_t triangle_index = 0;
         triangle_index < source->triangle_count; ++triangle_index) {
        provenance.source_triangle_hash_by_triangle[triangle_index] =
            triangle_hash(&canonical[triangle_index]);
        const BallCollisionVec3 centroid = ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(
                canonical[triangle_index].points[0],
                ball_collision_geometry_vec3_add(
                    canonical[triangle_index].points[1],
                    canonical[triangle_index].points[2])),
            1.0 / 3.0);
        double nearest_error = INFINITY;
        size_t nearest_child = SIZE_MAX;
        BallCollisionChildMask3D mask = {0};
        size_t membership_count = 0;
        for (size_t child = 0; child < asset->part_count; ++child) {
            const double error = point_plane_error(&asset->parts[child], centroid);
            if (error < nearest_error) {
                nearest_error = error;
                nearest_child = child;
            }
            if (error <= tolerance) {
                ball_child_mask_set(&mask,child);
                ++membership_count;
            }
        }
        provenance.child_mask_by_triangle[triangle_index] = mask;
        if (membership_count == 0) {
            provenance.primary_child_by_triangle[triangle_index] = SIZE_MAX;
            ++provenance.unassigned_triangle_count;
        } else {
            provenance.primary_child_by_triangle[triangle_index] =
                ball_child_mask_first(mask);
            ++provenance.assigned_triangle_count;
            if (membership_count > 1)
                ++provenance.multiply_assigned_triangle_count;
        }
        if (nearest_child == SIZE_MAX || !isfinite(nearest_error)) {
            free(provenance.source_triangle_hash_by_triangle);
            free(provenance.primary_child_by_triangle);
            free(provenance.child_mask_by_triangle);
            free(canonical);
            return false;
        }
        maximum_error = fmax(maximum_error, fmax(0.0, nearest_error));
    }
    provenance.coverage_ratio = source->triangle_count == 0 ? 0.0 :
        (double)provenance.assigned_triangle_count /
        (double)source->triangle_count;
    provenance.maximum_surface_plane_error_m = maximum_error;
    free(canonical);
    asset->provenance = provenance;
    return true;
}

#include "collision_vhacd_owned_3d.inc"
#include "collision_vhacd_candidate_3d.inc"

static bool build_impl(
    const BallCollisionMeshSource3D* source,
    const BallCollisionVhacdAssetConfig3D* config,
    BallCollisionVhacdAsset3D* out_asset,
    BallCollisionVhacdAssetFailure3D* out_failure,
    const BallCollisionVhacdCandidate3D *candidate) {
    set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_NONE, out_failure);
    if (!ball_collision_mesh_source_3d_validate_for_decomposition(source) ||
        out_asset == NULL) {
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_SOURCE,
                    out_failure);
        return false;
    }
    if (!config_valid(config) || (config->source_patch_candidate != (candidate != NULL))) {
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_CONFIG,
                    out_failure);
        return false;
    }
    double* points = malloc(source->vertex_count * 3 * sizeof(double));
    uint32_t* triangles =
        malloc(source->triangle_count * 3 * sizeof(uint32_t));
    if (points == NULL || triangles == NULL) {
        free(points);
        free(triangles);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_ALLOCATION,
                    out_failure);
        return false;
    }
    for (size_t i = 0; i < source->vertex_count; ++i) {
        const CoreObjectVec3 point = source->vertices[i].position;
        points[i * 3 + 0] = point.x;
        points[i * 3 + 1] = point.y;
        points[i * 3 + 2] = point.z;
    }
    for (size_t i = 0; i < source->triangle_count; ++i) {
        triangles[i * 3 + 0] = (uint32_t)source->triangles[i].a;
        triangles[i * 3 + 1] = (uint32_t)source->triangles[i].b;
        triangles[i * 3 + 2] = (uint32_t)source->triangles[i].c;
    }
    BallCollisionVhacdInput3D backend_input = {
        points, source->vertex_count, triangles, source->triangle_count};
    BallCollisionVhacdResult3D backend;
    ball_collision_vhacd_result_3d_init(&backend);
    BallCollisionVhacdFailure3D backend_failure;
    const bool backend_ok = config->source_owned_representation ?
        ball_collision_vhacd_identity_3d(&backend_input,&config->backend,&backend.canonical_input_hash,&backend.settings_hash,&backend_failure) :
        ball_collision_vhacd_decompose_3d(&backend_input, &config->backend, &backend, &backend_failure);
    free(points);
    free(triangles);
    if (!backend_ok) {
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_BACKEND, out_failure);
        return false;
    }
    BallCollisionVhacdAsset3D local = {0};
    strncpy(local.asset_id, source->asset_id, sizeof(local.asset_id) - 1);
    local.config = *config;
    local.part_count = backend.hull_count;
    local.source_hash = backend.canonical_input_hash;
    local.settings_hash = backend.settings_hash;
    local.output_hash = backend.canonical_output_hash;
    bool parts_ok = true;
    BallCollisionVhacdAssetFailure3D candidate_failure=BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PART;
    if (candidate) {
        parts_ok=build_candidate_parts(source,candidate,&local,&candidate_failure);
    } else if (config->source_partition_refinement) {
        local.part_count = 0; /* A refused refiner has not transferred any parts. */
        BallCollisionSourcePartitionConfig3D partition_config =
            ball_collision_source_partition_3d_default_config();
        partition_config.quality_refinement = config->source_owned_representation;
        partition_config.feature_refinement = config->source_feature_refinement;
        partition_config.thin_feature_grouping = config->source_thin_grouping;
        partition_config.outline_joint_repartition = config->source_outline_joint;
        partition_config.outline_refinement = config->source_outline_refinement;
        partition_config.connected_thin_grouping = config->source_connected_grouping;
        partition_config.boundary_refinement = config->source_boundary_refinement;
        partition_config.joint_repartition = config->source_joint_repartition;
        partition_config.provenance_relative_tolerance = config->provenance_relative_tolerance;
        partition_config.maximum_parts = config->backend.maximum_hulls;
        partition_config.maximum_vertices_per_part = config->backend.maximum_vertices_per_hull;
        partition_config.target_relative_volume_error = config->maximum_aggregate_hull_volume_bias;
        BallCollisionSourcePartition3D refined = {0};
        BallCollisionSourcePartitionFailure3D partition_failure;
        parts_ok = ball_collision_source_partition_3d_build(
            source,&partition_config,config->source_feature_refinement?source_partition_feature_hull:source_partition_hull,NULL,&refined,&partition_failure);
        if (parts_ok) {
            local.parts = refined.parts;
            local.part_count = refined.part_count;
            local.settings_hash = source_partition_settings_hash(local.settings_hash,config->maximum_aggregate_hull_volume_bias);
            if(config->source_boundary_refinement)
                local.settings_hash=source_boundary_settings_hash(local.settings_hash,config->provenance_relative_tolerance);
            if(config->source_joint_repartition)
                local.settings_hash=source_joint_settings_hash(local.settings_hash);
            if(config->source_owned_representation){const unsigned char *tag=(const unsigned char*)(config->source_outline_joint?BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION:config->source_outline_refinement?BALL_COLLISION_SOURCE_OUTLINE_VERSION:config->source_connected_grouping?BALL_COLLISION_SOURCE_CONNECTED_VERSION:config->source_thin_grouping?BALL_COLLISION_SOURCE_LAYER_VERSION:config->source_feature_refinement?BALL_COLLISION_SOURCE_FEATURE_VERSION:BALL_COLLISION_SOURCE_OWNED_VERSION);for(size_t k=0;k<=strlen((const char*)tag);k++){local.settings_hash^=tag[k];local.settings_hash*=UINT64_C(1099511628211);}}
            local.output_hash = refined.stats.geometry_hash;
        }
    } else {
        local.parts = calloc(local.part_count, sizeof(*local.parts));
        if (!local.parts) {
            ball_collision_vhacd_result_3d_free(&backend);
            set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_ALLOCATION,out_failure);
            return false;
        }
        parts_ok = true;
        for (size_t i=0;parts_ok && i<local.part_count;++i)
            parts_ok = build_part(source->asset_id,i,&backend.hulls[i],&local.parts[i]);
    }
    ball_collision_vhacd_result_3d_free(&backend);
    if (!parts_ok) {
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(candidate?candidate_failure:BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PART,out_failure);
        return false;
    }
    BallCollisionCompoundChild3D* children = calloc(local.part_count,sizeof(*children));
    if (!children) {
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_ALLOCATION,out_failure);
        return false;
    }
    for (size_t i=0;i<local.part_count;++i) {
        snprintf(children[i].child_id,sizeof(children[i].child_id),"vhacd.%03zu",i);
        children[i].asset = &local.parts[i];
        children[i].local_orientation = (BallCollisionQuat3D){.w=1.0,.x=0.0,.y=0.0,.z=0.0};
        local.aggregate_hull_volume_m3 += local.parts[i].volume_m3;
    }
    BallCollisionPolyhedronMass3D source_mass;
    if (!ball_collision_polyhedron_mass_3d_compute(source, 1.0, &source_mass)) {
        free(children);
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PART, out_failure);
        return false;
    }
    local.source_volume_m3 = source_mass.volume_m3;
    local.source_center_of_mass_m = source_mass.center_of_mass_m;
    local.source_unit_mass_inertia_center_m2 = source_mass.inertia_center_kg_m2;
    local.aggregate_hull_volume_bias = fabs(
        local.aggregate_hull_volume_m3 - local.source_volume_m3) /
        local.source_volume_m3;
    if (local.aggregate_hull_volume_bias >
        config->maximum_aggregate_hull_volume_bias) {
        free(children);
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_VOLUME_BUDGET,
                    out_failure);
        return false;
    }
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_source_mass_3d_build(
            source->asset_id, children, local.part_count, &source_mass,
            &local.compound, &compound_failure)) {
        free(children);
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_COMPOUND, out_failure);
        return false;
    }
    BallCollisionCompoundAsset3D principal = {0};
    if (!ball_collision_compound_asset_principalize_3d(
            &local.compound, source->asset_id, &principal,
            &local.principal_frame)) {
        free(children);
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_COMPOUND, out_failure);
        return false;
    }
    ball_collision_compound_asset_3d_free(&local.compound);
    local.compound = principal;
    local.compound.volumes_non_overlapping = false;
    local.compound.mass_properties_from_source_solid = true;
    local.compound.total_volume_m3 = source_mass.volume_m3;
    local.compound.local_center_of_mass_m = ball_collision_vec3(0.0, 0.0, 0.0);
    local.compound.unit_mass_inertia_center_m2 = (BallCollisionMat3D){.m = {
        {local.principal_frame.unit_mass_moments_m2.x, 0.0, 0.0},
        {0.0, local.principal_frame.unit_mass_moments_m2.y, 0.0},
        {0.0, 0.0, local.principal_frame.unit_mass_moments_m2.z}}};
    local.compound_principalized = true;
    free(children);
    if (!build_provenance(source, config->provenance_relative_tolerance,
                          &local)) {
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PROVENANCE,
                    out_failure);
        return false;
    }
    if(config->source_owned_representation){
        if(!build_owned_provenance(source,&local) || !ball_collision_owned_quality_3d_measure(source,local.parts,local.part_count,config->maximum_aggregate_hull_volume_bias,&local.quality)){
            ball_collision_vhacd_asset_3d_free(&local);set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PROVENANCE,out_failure);return false;
        }
        local.quality.source_hash=local.source_hash;local.quality.settings_hash=local.settings_hash;
    }
    if (!ball_collision_vhacd_asset_3d_validate(&local)) {
        ball_collision_vhacd_asset_3d_free(&local);
        set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PROVENANCE,
                    out_failure);
        return false;
    }
    *out_asset = local;
    return true;
}

bool ball_collision_vhacd_asset_3d_build(const BallCollisionMeshSource3D *source,const BallCollisionVhacdAssetConfig3D *config,BallCollisionVhacdAsset3D *out,BallCollisionVhacdAssetFailure3D *failure) {
 return build_impl(source,config,out,failure,NULL);
}
bool ball_collision_vhacd_asset_3d_build_candidate(const BallCollisionMeshSource3D *source,const BallCollisionVhacdAssetConfig3D *config,const BallCollisionVhacdCandidate3D *candidate,BallCollisionVhacdAsset3D *out,BallCollisionVhacdAssetFailure3D *failure) {
 if(!candidate||!config||!config->source_patch_candidate){set_failure(BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_CONFIG,failure);return false;}
 return build_impl(source,config,out,failure,candidate);
}

static bool principal_state_valid(const BallCollisionVhacdAsset3D* asset) {
    if (!asset->compound_principalized) {
        return fabs(asset->source_center_of_mass_m.x -
                    asset->compound.local_center_of_mass_m.x) <= 1e-10 &&
               fabs(asset->source_center_of_mass_m.y -
                    asset->compound.local_center_of_mass_m.y) <= 1e-10 &&
               fabs(asset->source_center_of_mass_m.z -
                    asset->compound.local_center_of_mass_m.z) <= 1e-10;
    }
    return ball_collision_principal_frame_3d_validate(&asset->principal_frame) &&
        fabs(asset->source_center_of_mass_m.x -
             asset->principal_frame.source_center_m.x) <= 1e-10 &&
        fabs(asset->source_center_of_mass_m.y -
             asset->principal_frame.source_center_m.y) <= 1e-10 &&
        fabs(asset->source_center_of_mass_m.z -
             asset->principal_frame.source_center_m.z) <= 1e-10 &&
        fabs(asset->compound.local_center_of_mass_m.x) <= 1e-10 &&
        fabs(asset->compound.local_center_of_mass_m.y) <= 1e-10 &&
        fabs(asset->compound.local_center_of_mass_m.z) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[0][0] -
             asset->principal_frame.unit_mass_moments_m2.x) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[1][1] -
             asset->principal_frame.unit_mass_moments_m2.y) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[2][2] -
             asset->principal_frame.unit_mass_moments_m2.z) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[0][1]) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[0][2]) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[1][0]) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[1][2]) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[2][0]) <= 1e-10 &&
        fabs(asset->compound.unit_mass_inertia_center_m2.m[2][1]) <= 1e-10;
}

bool ball_collision_vhacd_asset_3d_validate(
    const BallCollisionVhacdAsset3D* asset) {
    if (asset == NULL || !config_valid(&asset->config) ||
        asset->asset_id[0] == '\0' || asset->part_count == 0 ||
        asset->part_count > BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN ||
        asset->part_count > asset->config.backend.maximum_hulls ||
        asset->parts == NULL ||
        !ball_collision_compound_asset_3d_validate(&asset->compound) ||
        !asset->compound.mass_properties_from_source_solid ||
        asset->compound.volumes_non_overlapping ||
        asset->compound.child_count != asset->part_count ||
        asset->provenance.source_triangle_count == 0 ||
        asset->provenance.source_triangle_hash_by_triangle == NULL ||
        asset->provenance.primary_child_by_triangle == NULL ||
        asset->provenance.child_mask_by_triangle == NULL ||
        asset->provenance.assigned_triangle_count +
                asset->provenance.unassigned_triangle_count !=
            asset->provenance.source_triangle_count ||
        !isfinite(asset->provenance.coverage_ratio) ||
        asset->provenance.coverage_ratio < 0.0 ||
        asset->provenance.coverage_ratio > 1.0 ||
        !isfinite(asset->provenance.maximum_surface_plane_error_m) ||
        asset->provenance.maximum_surface_plane_error_m < 0.0 ||
        asset->source_hash == 0 || asset->settings_hash == 0 ||
        asset->output_hash == 0 || !isfinite(asset->source_volume_m3) ||
        !(asset->source_volume_m3 > 0.0) ||
        !isfinite(asset->aggregate_hull_volume_m3) ||
        !(asset->aggregate_hull_volume_m3 > 0.0) ||
        !isfinite(asset->aggregate_hull_volume_bias) ||
        asset->aggregate_hull_volume_bias < 0.0 ||
        asset->aggregate_hull_volume_bias >
            asset->config.maximum_aggregate_hull_volume_bias ||
        !principal_state_valid(asset) ||
        fabs(asset->compound.total_volume_m3 - asset->source_volume_m3) >
            1e-10 * fmax(1.0, asset->source_volume_m3) ||
        fabs(asset->provenance.coverage_ratio -
             (double)asset->provenance.assigned_triangle_count /
                 (double)asset->provenance.source_triangle_count) > 1e-12)
        return false;
    if(asset->config.source_owned_representation && !owned_record_valid(asset))return false;
    for (size_t i = 0; i < asset->provenance.source_triangle_count; ++i) {
        BallCollisionChildMask3D mask=asset->provenance.child_mask_by_triangle[i];
        if (!asset->provenance.source_triangle_hash_by_triangle[i] ||
            !ball_child_mask_valid(mask,asset->part_count) ||
            asset->provenance.primary_child_by_triangle[i]!=ball_child_mask_first(mask))return false;
    }
    for (size_t i = 0; i < asset->part_count; ++i)
        if (!ball_collision_convex_asset_3d_validate(&asset->parts[i]) ||
            asset->compound.children[i].asset != &asset->parts[i])
            return false;
    return true;
}

bool ball_collision_vhacd_asset_3d_owned_geometry_passes(const BallCollisionVhacdAsset3D *a) {
    if(!ball_collision_vhacd_asset_3d_validate(a)||!a->config.source_owned_representation||a->part_count<2||a->part_count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN||a->provenance.unassigned_triangle_count||a->provenance.coverage_ratio!=1.0||!ball_collision_owned_quality_3d_passes(&a->quality,a->source_volume_m3))return false;
    for(size_t i=0;i<a->part_count;i++)if(a->parts[i].vertex_count>128||a->parts[i].volume_m3<.0025*a->source_volume_m3)return false;
    return true;
}

const char* ball_collision_vhacd_asset_failure_3d_name(
    BallCollisionVhacdAssetFailure3D failure) {
    switch (failure) {
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT:return "candidate_input";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_HULL:return "candidate_hull";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_PATCH:return "candidate_patch";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_SOURCE_VERTICES:return "candidate_source_vertices";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_NONE: return "none";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_SOURCE: return "invalid_source";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_CONFIG: return "invalid_config";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_ALLOCATION: return "allocation";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_BACKEND: return "backend";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PART: return "part";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_COMPOUND: return "compound";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PROVENANCE: return "provenance";
        case BALL_COLLISION_VHACD_ASSET_FAILURE_3D_VOLUME_BUDGET: return "volume_budget";
    }
    return "unknown";
}
