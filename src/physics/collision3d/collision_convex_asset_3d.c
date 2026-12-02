#include "physics/collision3d/collision_convex_asset_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static void set_failure(BallCollisionConvexAsset3DFailure value,
                        BallCollisionConvexAsset3DFailure* out_failure) {
    if (out_failure != NULL) *out_failure = value;
}

void ball_collision_convex_asset_3d_init(BallCollisionConvexAsset3D* asset) {
    if (asset != NULL) *asset = (BallCollisionConvexAsset3D){0};
}

void ball_collision_convex_asset_3d_free(BallCollisionConvexAsset3D* asset) {
    if (asset == NULL) return;
    free(asset->local_vertices);
    free(asset->faces);
    free(asset->neighbor_offsets);
    free(asset->neighbor_indices);
    *asset = (BallCollisionConvexAsset3D){0};
}

static bool finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static BallCollisionVec3 source_vertex(const BallCollisionMeshSource3D* source,
                                       size_t index) {
    const CoreObjectVec3 value = source->vertices[index].position;
    return ball_collision_vec3(value.x, value.y, value.z);
}

typedef struct ConvexAssetEdge3D { size_t a, b; } ConvexAssetEdge3D;
static int edge_compare(const void* lhs_pointer, const void* rhs_pointer) {
    const ConvexAssetEdge3D* lhs = lhs_pointer;
    const ConvexAssetEdge3D* rhs = rhs_pointer;
    if (lhs->a != rhs->a) return lhs->a < rhs->a ? -1 : 1;
    if (lhs->b != rhs->b) return lhs->b < rhs->b ? -1 : 1;
    return 0;
}

bool ball_collision_convex_asset_3d_build_adjacency(
    BallCollisionConvexAsset3D* asset) {
    if (asset == NULL || asset->vertex_count < 4 || asset->face_count < 4 ||
        asset->local_vertices == NULL || asset->faces == NULL ||
        asset->face_count > SIZE_MAX / (3u * sizeof(ConvexAssetEdge3D)))
        return false;
    ConvexAssetEdge3D* edges =
        malloc(asset->face_count * 3u * sizeof(*edges));
    size_t* degrees = calloc(asset->vertex_count, sizeof(*degrees));
    if (edges == NULL || degrees == NULL) { free(edges); free(degrees); return false; }
    size_t edge_count = 0;
    for (size_t face_index = 0; face_index < asset->face_count; ++face_index) {
        const BallCollisionConvexAssetFace3D* face = &asset->faces[face_index];
        for (size_t edge = 0; edge < 3; ++edge) {
            size_t a = face->vertex_indices[edge];
            size_t b = face->vertex_indices[(edge + 1u) % 3u];
            if (a >= asset->vertex_count || b >= asset->vertex_count || a == b) {
                free(edges); free(degrees); return false;
            }
            if (a > b) { const size_t temporary = a; a = b; b = temporary; }
            edges[edge_count++] = (ConvexAssetEdge3D){a, b};
        }
    }
    qsort(edges, edge_count, sizeof(*edges), edge_compare);
    size_t unique_count = 0;
    for (size_t i = 0; i < edge_count; ++i) {
        if (unique_count > 0 && edges[i].a == edges[unique_count - 1].a &&
            edges[i].b == edges[unique_count - 1].b) continue;
        edges[unique_count++] = edges[i];
        ++degrees[edges[i].a]; ++degrees[edges[i].b];
    }
    size_t* offsets = malloc((asset->vertex_count + 1u) * sizeof(*offsets));
    size_t* neighbors = malloc(2u * unique_count * sizeof(*neighbors));
    size_t* cursors = malloc(asset->vertex_count * sizeof(*cursors));
    if (offsets == NULL || neighbors == NULL || cursors == NULL) {
        free(edges); free(degrees); free(offsets); free(neighbors); free(cursors);
        return false;
    }
    offsets[0] = 0;
    for (size_t i = 0; i < asset->vertex_count; ++i)
        offsets[i + 1u] = offsets[i] + degrees[i];
    memcpy(cursors, offsets, asset->vertex_count * sizeof(*cursors));
    for (size_t i = 0; i < unique_count; ++i) {
        neighbors[cursors[edges[i].a]++] = edges[i].b;
        neighbors[cursors[edges[i].b]++] = edges[i].a;
    }
    free(asset->neighbor_offsets);
    free(asset->neighbor_indices);
    asset->neighbor_offsets = offsets;
    asset->neighbor_indices = neighbors;
    asset->neighbor_index_count = 2u * unique_count;
    free(edges); free(degrees); free(cursors);
    return true;
}

bool ball_collision_convex_asset_3d_from_mesh_source(
    const BallCollisionMeshSource3D* source,
    BallCollisionConvexAsset3D* out_asset,
    BallCollisionConvexAsset3DFailure* out_failure) {
    set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NONE, out_failure);
    if (!ball_collision_mesh_source_3d_validate(source) || out_asset == NULL) {
        set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_INVALID_SOURCE, out_failure);
        return false;
    }
    BallCollisionPolyhedronMass3D unit_mass;
    if (!ball_collision_polyhedron_mass_3d_compute(source, 1.0, &unit_mass)) {
        set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_MASS_PROPERTIES, out_failure);
        return false;
    }
    BallCollisionConvexAsset3D result = {0};
    result.local_vertices = malloc(source->vertex_count * sizeof(*result.local_vertices));
    result.faces = malloc(source->triangle_count * sizeof(*result.faces));
    if (result.local_vertices == NULL || result.faces == NULL) {
        ball_collision_convex_asset_3d_free(&result);
        set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_ALLOCATION, out_failure);
        return false;
    }
    strncpy(result.asset_id, source->asset_id, sizeof(result.asset_id) - 1u);
    result.vertex_count = source->vertex_count;
    result.face_count = source->triangle_count;
    result.local_centroid_m = unit_mass.center_of_mass_m;
    result.local_aabb = source->local_bounds;
    result.volume_m3 = unit_mass.volume_m3;
    result.unit_mass_inertia_center_m2 = unit_mass.inertia_center_kg_m2;
    for (size_t i = 0; i < source->vertex_count; ++i)
        result.local_vertices[i] = source_vertex(source, i);

    const bool reverse = unit_mass.signed_volume_m3 < 0.0;
    for (size_t i = 0; i < source->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
        BallCollisionConvexAssetFace3D* face = &result.faces[i];
        face->vertex_indices[0] = triangle.a;
        face->vertex_indices[1] = reverse ? triangle.c : triangle.b;
        face->vertex_indices[2] = reverse ? triangle.b : triangle.c;
        const BallCollisionVec3 a = result.local_vertices[face->vertex_indices[0]];
        const BallCollisionVec3 b = result.local_vertices[face->vertex_indices[1]];
        const BallCollisionVec3 c = result.local_vertices[face->vertex_indices[2]];
        if (!ball_collision_geometry_vec3_normalize(
                ball_collision_geometry_vec3_cross(
                    ball_collision_geometry_vec3_sub(b, a),
                    ball_collision_geometry_vec3_sub(c, a)),
                &face->outward_normal)) {
            ball_collision_convex_asset_3d_free(&result);
            set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_FACE, out_failure);
            return false;
        }
    }
    if (!ball_collision_convex_asset_3d_build_adjacency(&result)) {
        ball_collision_convex_asset_3d_free(&result);
        set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_ALLOCATION, out_failure);
        return false;
    }

    const BallCollisionVec3 span = ball_collision_geometry_vec3_sub(
        result.local_aabb.max_m, result.local_aabb.min_m);
    const double tolerance = 1e-9 * (1.0 + ball_collision_geometry_vec3_length(span));
    for (size_t face_index = 0; face_index < result.face_count; ++face_index) {
        const BallCollisionConvexAssetFace3D* face = &result.faces[face_index];
        const BallCollisionVec3 plane_point =
            result.local_vertices[face->vertex_indices[0]];
        for (size_t vertex_index = 0; vertex_index < result.vertex_count; ++vertex_index) {
            const double distance = ball_collision_geometry_vec3_dot(
                face->outward_normal,
                ball_collision_geometry_vec3_sub(
                    result.local_vertices[vertex_index], plane_point));
            if (distance > tolerance) {
                ball_collision_convex_asset_3d_free(&result);
                set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NON_CONVEX, out_failure);
                return false;
            }
        }
    }
    if (!ball_collision_convex_asset_3d_validate(&result)) {
        ball_collision_convex_asset_3d_free(&result);
        set_failure(BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_FACE, out_failure);
        return false;
    }
    *out_asset = result;
    return true;
}

bool ball_collision_convex_asset_3d_validate(const BallCollisionConvexAsset3D* asset) {
    if (asset == NULL || asset->asset_id[0] == '\0' || asset->vertex_count < 4 ||
        asset->face_count < 4 || asset->local_vertices == NULL || asset->faces == NULL ||
        asset->neighbor_offsets == NULL || asset->neighbor_indices == NULL ||
        asset->neighbor_index_count == 0 || asset->neighbor_offsets[asset->vertex_count] != asset->neighbor_index_count ||
        !finite_vec(asset->local_centroid_m) || !(asset->volume_m3 > 0.0) ||
        !isfinite(asset->volume_m3)) return false;
    for (size_t i = 0; i < asset->vertex_count; ++i)
        if (!finite_vec(asset->local_vertices[i]) ||
            asset->neighbor_offsets[i] >= asset->neighbor_offsets[i + 1u] ||
            asset->neighbor_offsets[i + 1u] > asset->neighbor_index_count) return false;
    for (size_t i = 0; i < asset->neighbor_index_count; ++i)
        if (asset->neighbor_indices[i] >= asset->vertex_count) return false;
    for (size_t i = 0; i < asset->face_count; ++i) {
        const BallCollisionConvexAssetFace3D* face = &asset->faces[i];
        if (face->vertex_indices[0] >= asset->vertex_count ||
            face->vertex_indices[1] >= asset->vertex_count ||
            face->vertex_indices[2] >= asset->vertex_count ||
            !finite_vec(face->outward_normal) ||
            fabs(ball_collision_geometry_vec3_length(face->outward_normal) - 1.0) > 1e-6)
            return false;
    }
    return true;
}

bool ball_collision_convex_asset_3d_support(
    const BallCollisionConvexAsset3D* asset,
    BallCollisionVec3 local_direction,
    size_t* out_vertex_index,
    BallCollisionVec3* out_local_point) {
    size_t visited = 0;
    return ball_collision_convex_asset_3d_support_accelerated(
        asset, local_direction, 0, out_vertex_index, out_local_point, &visited);
}

bool ball_collision_convex_asset_3d_support_accelerated(
    const BallCollisionConvexAsset3D* asset,
    BallCollisionVec3 local_direction,
    size_t seed_vertex_index,
    size_t* out_vertex_index,
    BallCollisionVec3* out_local_point,
    size_t* out_vertices_visited) {
    if (!ball_collision_convex_asset_3d_validate(asset) || out_vertex_index == NULL ||
        out_local_point == NULL || !finite_vec(local_direction) ||
        out_vertices_visited == NULL || seed_vertex_index >= asset->vertex_count ||
        !(ball_collision_geometry_vec3_dot(local_direction, local_direction) > 1e-24))
        return false;
    size_t best_index = seed_vertex_index;
    size_t visited = 1;
    double best_dot = ball_collision_geometry_vec3_dot(
        asset->local_vertices[best_index], local_direction);
    for (;;) {
        size_t next_index = best_index;
        double next_dot = best_dot;
        for (size_t i = asset->neighbor_offsets[best_index];
             i < asset->neighbor_offsets[best_index + 1u]; ++i) {
            const size_t neighbor = asset->neighbor_indices[i];
            const double candidate = ball_collision_geometry_vec3_dot(
                asset->local_vertices[neighbor], local_direction);
            ++visited;
            if (candidate > next_dot + 1e-15 ||
                (fabs(candidate - next_dot) <= 1e-15 && neighbor < next_index)) {
                next_dot = candidate; next_index = neighbor;
            }
        }
        if (next_index == best_index || next_dot <= best_dot + 1e-15) break;
        best_index = next_index; best_dot = next_dot;
    }
    *out_vertex_index = best_index;
    *out_local_point = asset->local_vertices[best_index];
    *out_vertices_visited = visited;
    return true;
}

const char* ball_collision_convex_asset_3d_failure_name(BallCollisionConvexAsset3DFailure failure) {
    switch (failure) {
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NONE: return "none";
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_INVALID_SOURCE: return "invalid_source";
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_ALLOCATION: return "allocation";
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_MASS_PROPERTIES: return "mass_properties";
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_FACE: return "face";
        case BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NON_CONVEX: return "non_convex";
    }
    return "unknown";
}
