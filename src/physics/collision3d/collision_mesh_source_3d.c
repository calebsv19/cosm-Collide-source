#include "physics/collision3d/collision_mesh_source_3d.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct MeshEdge3D { size_t lo, hi, from, to; } MeshEdge3D;

static bool finite_vec(CoreObjectVec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }
static BallCollisionVec3 vec(CoreObjectVec3 v) { return ball_collision_vec3(v.x, v.y, v.z); }
static int edge_compare(const void* lhs_ptr, const void* rhs_ptr) {
    const MeshEdge3D* lhs = lhs_ptr; const MeshEdge3D* rhs = rhs_ptr;
    if (lhs->lo != rhs->lo) return lhs->lo < rhs->lo ? -1 : 1;
    if (lhs->hi != rhs->hi) return lhs->hi < rhs->hi ? -1 : 1;
    if (lhs->from != rhs->from) return lhs->from < rhs->from ? -1 : 1;
    if (lhs->to != rhs->to) return lhs->to < rhs->to ? -1 : 1;
    return 0;
}
static size_t root_of(size_t* parents, size_t value) {
    size_t root = value;
    while (parents[root] != root) root = parents[root];
    while (parents[value] != value) { const size_t next = parents[value]; parents[value] = root; value = next; }
    return root;
}
static void join(size_t* parents, size_t a, size_t b) {
    a = root_of(parents, a); b = root_of(parents, b);
    if (a == b) return;
    if (a < b) parents[b] = a; else parents[a] = b;
}
static void fail(BallCollisionMeshSource3DFailure value, BallCollisionMeshSource3DFailure* out) {
    if (out != NULL) *out = value;
}

static bool from_runtime_document(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure,
    bool require_connected,
    bool require_closed) {
    fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NONE, out_failure);
    if (document == NULL || out_source == NULL) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NULL, out_failure); return false; }
    if (document->contract.asset_id[0] == '\0' || document->contract.asset_type != CORE_MESH_ASSET_TYPE_SOLID_MESH ||
        document->vertices == NULL || document->triangles == NULL || document->vertex_count == 0 || document->triangle_count == 0 ||
        document->contract.vertex_count != document->vertex_count || document->contract.triangle_count != document->triangle_count) {
        fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_CONTRACT, out_failure); return false;
    }
    if (document->vertex_count > BALL_COLLISION_MESH_SOURCE_3D_MAX_VERTICES ||
        document->triangle_count > BALL_COLLISION_MESH_SOURCE_3D_MAX_TRIANGLES ||
        document->triangle_count > SIZE_MAX / (3u * sizeof(MeshEdge3D))) {
        fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_CAPACITY, out_failure); return false;
    }
    MeshEdge3D* edges = malloc(document->triangle_count * 3u * sizeof(*edges));
    size_t* parents = malloc(document->vertex_count * sizeof(*parents));
    bool* used = calloc(document->vertex_count, sizeof(*used));
    if (edges == NULL || parents == NULL || used == NULL) {
        free(edges); free(parents); free(used); fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_ALLOCATION, out_failure); return false;
    }
    BallCollisionVec3 min_v = ball_collision_vec3(INFINITY, INFINITY, INFINITY);
    BallCollisionVec3 max_v = ball_collision_vec3(-INFINITY, -INFINITY, -INFINITY);
    for (size_t i = 0; i < document->vertex_count; ++i) {
        const CoreObjectVec3 p = document->vertices[i].position;
        if (!finite_vec(p)) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_VERTEX, out_failure); goto failure; }
        if (p.x < min_v.x) min_v.x = p.x; if (p.y < min_v.y) min_v.y = p.y; if (p.z < min_v.z) min_v.z = p.z;
        if (p.x > max_v.x) max_v.x = p.x; if (p.y > max_v.y) max_v.y = p.y; if (p.z > max_v.z) max_v.z = p.z;
        parents[i] = i;
    }
    for (size_t i = 0; i < document->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle t = document->triangles[i]; const size_t ids[3] = {t.a, t.b, t.c};
        if (ids[0] >= document->vertex_count || ids[1] >= document->vertex_count || ids[2] >= document->vertex_count ||
            ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0]) {
            fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_TRIANGLE, out_failure); goto failure;
        }
        const BallCollisionVec3 a = vec(document->vertices[ids[0]].position);
        const BallCollisionVec3 b = vec(document->vertices[ids[1]].position);
        const BallCollisionVec3 c = vec(document->vertices[ids[2]].position);
        const BallCollisionVec3 cross = ball_collision_geometry_vec3_cross(ball_collision_geometry_vec3_sub(b, a), ball_collision_geometry_vec3_sub(c, a));
        if (!(ball_collision_geometry_vec3_dot(cross, cross) > 1e-24)) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_DEGENERATE, out_failure); goto failure; }
        join(parents, ids[0], ids[1]); join(parents, ids[1], ids[2]); used[ids[0]] = used[ids[1]] = used[ids[2]] = true;
        for (size_t e = 0; e < 3; ++e) {
            const size_t from = ids[e], to = ids[(e + 1u) % 3u];
            edges[i * 3u + e] = (MeshEdge3D){from < to ? from : to, from < to ? to : from, from, to};
        }
    }
    const CoreMeshAssetBounds3 declared = document->contract.local_bounds; const double epsilon = 1e-9;
    if (!finite_vec(declared.min) || !finite_vec(declared.max) || fabs(declared.min.x-min_v.x)>epsilon ||
        fabs(declared.min.y-min_v.y)>epsilon || fabs(declared.min.z-min_v.z)>epsilon || fabs(declared.max.x-max_v.x)>epsilon ||
        fabs(declared.max.y-max_v.y)>epsilon || fabs(declared.max.z-max_v.z)>epsilon) {
        fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_BOUNDS, out_failure); goto failure;
    }
    qsort(edges, document->triangle_count * 3u, sizeof(*edges), edge_compare);
    bool closed = true;
    for (size_t i = 0; i < document->triangle_count * 3u;) {
        size_t end = i + 1u;
        while (end < document->triangle_count * 3u && edges[end].lo == edges[i].lo && edges[end].hi == edges[i].hi) ++end;
        const size_t edge_uses = end - i;
        if (edge_uses == 1u) {
            closed = false;
            if (require_closed) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_EDGE_MANIFOLD, out_failure); goto failure; }
        } else if (edge_uses == 2u) {
            if (edges[i].from == edges[i+1u].from || edges[i].to == edges[i+1u].to) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_WINDING, out_failure); goto failure; }
        } else {
            fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_EDGE_MANIFOLD, out_failure); goto failure;
        }
        i = end;
    }
    size_t components = 0;
    for (size_t i = 0; i < document->vertex_count; ++i) {
        if (!used[i]) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_VERTEX, out_failure); goto failure; }
        if (root_of(parents, i) == i) ++components;
    }
    if (require_connected && components != 1u) { fail(BALL_COLLISION_MESH_SOURCE_3D_FAILURE_DISCONNECTED, out_failure); goto failure; }
    BallCollisionMeshSource3D result = {0};
    strncpy(result.asset_id, document->contract.asset_id, sizeof(result.asset_id)-1u);
    result.vertices = document->vertices; result.vertex_count = document->vertex_count;
    result.triangles = document->triangles; result.triangle_count = document->triangle_count;
    result.local_bounds = (BallCollisionAabb3D){min_v, max_v}; result.connected_component_count = components;
    result.closed_manifold = closed; result.consistently_wound = true; *out_source = result;
    free(edges); free(parents); free(used); return true;
failure:
    free(edges); free(parents); free(used); return false;
}

bool ball_collision_mesh_source_3d_from_runtime_document(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure) {
    return from_runtime_document(document, out_source, out_failure, true, true);
}

bool ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure) {
    return from_runtime_document(document, out_source, out_failure, false, true);
}

bool ball_collision_mesh_source_3d_from_runtime_document_for_static_surface(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure) {
    return from_runtime_document(document, out_source, out_failure, false, false);
}

bool ball_collision_mesh_source_3d_validate(const BallCollisionMeshSource3D* source) {
    return source != NULL && source->asset_id[0] != '\0' && source->vertices != NULL && source->triangles != NULL &&
           source->vertex_count > 0 && source->triangle_count > 0 && source->connected_component_count == 1u &&
           source->closed_manifold && source->consistently_wound;
}
bool ball_collision_mesh_source_3d_validate_for_decomposition(
    const BallCollisionMeshSource3D* source) {
    return source != NULL && source->asset_id[0] != '\0' &&
        source->vertices != NULL && source->triangles != NULL &&
        source->vertex_count > 0 && source->triangle_count > 0 &&
        source->connected_component_count > 0 && source->closed_manifold &&
        source->consistently_wound;
}
bool ball_collision_mesh_source_3d_validate_for_static_surface(
    const BallCollisionMeshSource3D* source) {
    return source != NULL && source->asset_id[0] != '\0' &&
        source->vertices != NULL && source->triangles != NULL &&
        source->vertex_count > 0 && source->triangle_count > 0 &&
        source->connected_component_count > 0 && source->consistently_wound;
}
const char* ball_collision_mesh_source_3d_failure_name(BallCollisionMeshSource3DFailure failure) {
    static const char* names[] = {"none","null","contract","capacity","vertex","triangle","degenerate","bounds","edge_manifold","winding","disconnected","allocation"};
    return failure >= BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NONE && failure <= BALL_COLLISION_MESH_SOURCE_3D_FAILURE_ALLOCATION ? names[failure] : "unknown";
}
