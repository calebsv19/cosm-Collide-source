#include "physics/collision3d/collision_mesh_convex_hull_3d.h"

#include <math.h>

static BallCollisionVec3 vertex(const BallCollisionMeshSource3D* source, size_t index) {
    const CoreObjectVec3 value = source->vertices[index].position;
    return ball_collision_vec3(value.x, value.y, value.z);
}

static void set_failure(BallCollisionMeshHull3DFailure value,
                        BallCollisionMeshHull3DFailure* out_failure) {
    if (out_failure != NULL) *out_failure = value;
}

bool ball_collision_mesh_source_3d_to_fixed_convex_hull(
    const BallCollisionMeshSource3D* source,
    BallCollisionConvexHull3D* out_hull,
    BallCollisionMeshHull3DFailure* out_failure) {
    set_failure(BALL_COLLISION_MESH_HULL_3D_FAILURE_NONE, out_failure);
    if (!ball_collision_mesh_source_3d_validate(source) || out_hull == NULL) {
        set_failure(BALL_COLLISION_MESH_HULL_3D_FAILURE_INVALID_SOURCE, out_failure);
        return false;
    }
    if (source->vertex_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES ||
        source->triangle_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES) {
        set_failure(BALL_COLLISION_MESH_HULL_3D_FAILURE_CAPACITY, out_failure);
        return false;
    }
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES] = {0};
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES] = {0};
    for (size_t i = 0; i < source->vertex_count; ++i) vertices[i] = vertex(source, i);
    double signed_volume = 0.0;
    for (size_t i = 0; i < source->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
        signed_volume += ball_collision_geometry_vec3_dot(
            vertex(source, triangle.a),
            ball_collision_geometry_vec3_cross(
                vertex(source, triangle.b), vertex(source, triangle.c))) / 6.0;
    }
    if (!isfinite(signed_volume) || fabs(signed_volume) <= 1e-15) {
        set_failure(BALL_COLLISION_MESH_HULL_3D_FAILURE_VOLUME, out_failure);
        return false;
    }
    const bool reverse = signed_volume < 0.0;
    for (size_t i = 0; i < source->triangle_count; ++i) {
        const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
        faces[i].vertex_count = 3;
        faces[i].vertex_indices[0] = (int)triangle.a;
        faces[i].vertex_indices[1] = (int)(reverse ? triangle.c : triangle.b);
        faces[i].vertex_indices[2] = (int)(reverse ? triangle.b : triangle.c);
    }
    BallCollisionConvexHull3D result;
    if (!ball_collision_convex_hull_3d_init(
            &result, source->asset_id, vertices, (int)source->vertex_count,
            faces, (int)source->triangle_count)) {
        set_failure(BALL_COLLISION_MESH_HULL_3D_FAILURE_NON_CONVEX, out_failure);
        return false;
    }
    *out_hull = result;
    return true;
}

const char* ball_collision_mesh_hull_3d_failure_name(BallCollisionMeshHull3DFailure failure) {
    switch (failure) {
        case BALL_COLLISION_MESH_HULL_3D_FAILURE_NONE: return "none";
        case BALL_COLLISION_MESH_HULL_3D_FAILURE_INVALID_SOURCE: return "invalid_source";
        case BALL_COLLISION_MESH_HULL_3D_FAILURE_CAPACITY: return "capacity";
        case BALL_COLLISION_MESH_HULL_3D_FAILURE_VOLUME: return "volume";
        case BALL_COLLISION_MESH_HULL_3D_FAILURE_NON_CONVEX: return "non_convex";
    }
    return "unknown";
}
