#include "physics/collision3d/collision_convex_hull_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const double BALL_COLLISION_CONVEX_HULL_3D_EPSILON = 1.0e-9;

static bool hull_finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool hull_face_indices_valid(const BallCollisionConvexHullFace3D* face, int vertex_count) {
    if (face == NULL || face->vertex_count < 3 ||
        face->vertex_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES) {
        return false;
    }
    for (int i = 0; i < face->vertex_count; ++i) {
        if (face->vertex_indices[i] < 0 || face->vertex_indices[i] >= vertex_count) {
            return false;
        }
        for (int j = i + 1; j < face->vertex_count; ++j) {
            if (face->vertex_indices[i] == face->vertex_indices[j]) {
                return false;
            }
        }
    }
    return true;
}

static bool hull_derive_centroid_and_aabb(BallCollisionConvexHull3D* hull) {
    double signed_volume = 0.0;
    BallCollisionVec3 weighted_centroid = ball_collision_vec3(0.0, 0.0, 0.0);
    BallCollisionAabb3D aabb = {0};
    if (hull == NULL || hull->vertex_count < 4 || hull->face_count < 4) {
        return false;
    }
    aabb.min_m = hull->local_vertices[0];
    aabb.max_m = hull->local_vertices[0];
    for (int i = 0; i < hull->vertex_count; ++i) {
        const BallCollisionVec3 v = hull->local_vertices[i];
        if (!hull_finite_vec3(v)) {
            return false;
        }
        if (v.x < aabb.min_m.x) aabb.min_m.x = v.x;
        if (v.y < aabb.min_m.y) aabb.min_m.y = v.y;
        if (v.z < aabb.min_m.z) aabb.min_m.z = v.z;
        if (v.x > aabb.max_m.x) aabb.max_m.x = v.x;
        if (v.y > aabb.max_m.y) aabb.max_m.y = v.y;
        if (v.z > aabb.max_m.z) aabb.max_m.z = v.z;
    }
    for (int f = 0; f < hull->face_count; ++f) {
        const BallCollisionConvexHullFace3D* face = &hull->faces[f];
        if (!hull_face_indices_valid(face, hull->vertex_count)) {
            return false;
        }
        const BallCollisionVec3 a = hull->local_vertices[face->vertex_indices[0]];
        for (int i = 1; i + 1 < face->vertex_count; ++i) {
            const BallCollisionVec3 b = hull->local_vertices[face->vertex_indices[i]];
            const BallCollisionVec3 c = hull->local_vertices[face->vertex_indices[i + 1]];
            const double volume = ball_collision_geometry_vec3_dot(
                a, ball_collision_geometry_vec3_cross(b, c)) / 6.0;
            const BallCollisionVec3 tetra_centroid = ball_collision_geometry_vec3_scale(
                ball_collision_geometry_vec3_add(a, ball_collision_geometry_vec3_add(b, c)), 0.25);
            signed_volume += volume;
            weighted_centroid = ball_collision_geometry_vec3_add(
                weighted_centroid, ball_collision_geometry_vec3_scale(tetra_centroid, volume));
        }
    }
    if (!isfinite(signed_volume) || fabs(signed_volume) <= BALL_COLLISION_CONVEX_HULL_3D_EPSILON) {
        return false;
    }
    hull->local_centroid_m = ball_collision_geometry_vec3_scale(weighted_centroid, 1.0 / signed_volume);
    hull->local_aabb = aabb;
    return hull_finite_vec3(hull->local_centroid_m) && ball_collision_aabb_3d_validate(&aabb);
}

static bool hull_derive_and_validate_faces(BallCollisionConvexHull3D* hull) {
    int edge_use[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES][BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES] = {{0}};
    if (hull == NULL) return false;
    for (int f = 0; f < hull->face_count; ++f) {
        BallCollisionConvexHullFace3D* face = &hull->faces[f];
        const BallCollisionVec3 a = hull->local_vertices[face->vertex_indices[0]];
        const BallCollisionVec3 b = hull->local_vertices[face->vertex_indices[1]];
        const BallCollisionVec3 c = hull->local_vertices[face->vertex_indices[2]];
        BallCollisionVec3 normal = ball_collision_geometry_vec3_cross(
            ball_collision_geometry_vec3_sub(b, a), ball_collision_geometry_vec3_sub(c, a));
        if (!ball_collision_geometry_vec3_normalize(normal, &normal) ||
            ball_collision_geometry_vec3_dot(normal, ball_collision_geometry_vec3_sub(hull->local_centroid_m, a)) >= -BALL_COLLISION_CONVEX_HULL_3D_EPSILON) return false;
        for (int i = 0; i < face->vertex_count; ++i) {
            const int current = face->vertex_indices[i];
            const int next = face->vertex_indices[(i + 1) % face->vertex_count];
            const int low = current < next ? current : next;
            const int high = current < next ? next : current;
            ++edge_use[low][high];
            if (edge_use[low][high] > 2) return false;
        }
        for (int i = 0; i < hull->vertex_count; ++i) {
            const double signed_distance = ball_collision_geometry_vec3_dot(
                normal, ball_collision_geometry_vec3_sub(hull->local_vertices[i], a));
            if (!isfinite(signed_distance) || signed_distance > BALL_COLLISION_CONVEX_HULL_3D_EPSILON) return false;
        }
        face->outward_normal = normal;
    }
    for (int low = 0; low < hull->vertex_count; ++low) {
        for (int high = low + 1; high < hull->vertex_count; ++high) {
            if (edge_use[low][high] != 0 && edge_use[low][high] != 2) return false;
        }
    }
    return true;
}

BallCollisionConvexHull3D ball_collision_convex_hull_3d_zero(void) {
    BallCollisionConvexHull3D hull = {0};
    return hull;
}

bool ball_collision_convex_hull_3d_init(
    BallCollisionConvexHull3D* out_hull,
    const char* name,
    const BallCollisionVec3* local_vertices,
    int vertex_count,
    const BallCollisionConvexHullFace3D* faces,
    int face_count) {
    if (out_hull == NULL || name == NULL || name[0] == '\0' || local_vertices == NULL || faces == NULL ||
        vertex_count < 4 || vertex_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES ||
        face_count < 4 || face_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES) return false;
    BallCollisionConvexHull3D hull = ball_collision_convex_hull_3d_zero();
    hull.name = name;
    hull.vertex_count = vertex_count;
    hull.face_count = face_count;
    memcpy(hull.local_vertices, local_vertices, (size_t)vertex_count * sizeof(*local_vertices));
    memcpy(hull.faces, faces, (size_t)face_count * sizeof(*faces));
    if (!hull_derive_centroid_and_aabb(&hull) || !hull_derive_and_validate_faces(&hull)) return false;
    *out_hull = hull;
    return true;
}

bool ball_collision_convex_hull_3d_wedge_fixture(BallCollisionConvexHull3D* out_hull) {
    const BallCollisionVec3 vertices[6] = {
        {-0.6, -0.4, -0.4}, {0.6, -0.4, -0.4}, {-0.6, 0.5, -0.4},
        {-0.6, -0.4, 0.4}, {0.6, -0.4, 0.4}, {-0.6, 0.5, 0.4}
    };
    const BallCollisionConvexHullFace3D faces[5] = {
        {.vertex_count = 3, .vertex_indices = {0, 2, 1}}, {.vertex_count = 3, .vertex_indices = {3, 4, 5}},
        {.vertex_count = 4, .vertex_indices = {0, 1, 4, 3}}, {.vertex_count = 4, .vertex_indices = {1, 2, 5, 4}},
        {.vertex_count = 4, .vertex_indices = {0, 3, 5, 2}}
    };
    return ball_collision_convex_hull_3d_init(out_hull, "convex_wedge_v1", vertices, 6, faces, 5);
}

bool ball_collision_convex_hull_3d_beveled_box_fixture(BallCollisionConvexHull3D* out_hull) {
    const BallCollisionVec3 vertices[8] = {
        {-0.60, -0.40, -0.50}, {0.60, -0.40, -0.50}, {0.60, -0.40, 0.50}, {-0.60, -0.40, 0.50},
        {-0.45, 0.40, -0.35}, {0.45, 0.40, -0.35}, {0.45, 0.40, 0.35}, {-0.45, 0.40, 0.35}
    };
    const BallCollisionConvexHullFace3D faces[6] = {
        {.vertex_count = 4, .vertex_indices = {0, 1, 2, 3}}, {.vertex_count = 4, .vertex_indices = {4, 7, 6, 5}},
        {.vertex_count = 4, .vertex_indices = {0, 4, 5, 1}}, {.vertex_count = 4, .vertex_indices = {1, 5, 6, 2}},
        {.vertex_count = 4, .vertex_indices = {2, 6, 7, 3}}, {.vertex_count = 4, .vertex_indices = {3, 7, 4, 0}}
    };
    return ball_collision_convex_hull_3d_init(out_hull, "beveled_box_v1", vertices, 8, faces, 6);
}

bool ball_collision_convex_hull_3d_validate(const BallCollisionConvexHull3D* hull) {
    BallCollisionConvexHull3D rebuilt;
    if (hull == NULL) return false;
    if (!ball_collision_convex_hull_3d_init(&rebuilt, hull->name, hull->local_vertices, hull->vertex_count, hull->faces, hull->face_count)) return false;
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(rebuilt.local_centroid_m, hull->local_centroid_m)) <= BALL_COLLISION_CONVEX_HULL_3D_EPSILON &&
        ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(rebuilt.local_aabb.min_m, hull->local_aabb.min_m)) <= BALL_COLLISION_CONVEX_HULL_3D_EPSILON &&
        ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(rebuilt.local_aabb.max_m, hull->local_aabb.max_m)) <= BALL_COLLISION_CONVEX_HULL_3D_EPSILON;
}

bool ball_collision_convex_hull_3d_support(const BallCollisionConvexHull3D* hull, BallCollisionVec3 local_direction, BallCollisionConvexHullSupport3D* out_support) {
    if (!ball_collision_convex_hull_3d_validate(hull) || out_support == NULL ||
        ball_collision_geometry_vec3_length(local_direction) <= BALL_COLLISION_CONVEX_HULL_3D_EPSILON) return false;
    int best = 0;
    double projection = ball_collision_geometry_vec3_dot(hull->local_vertices[0], local_direction);
    for (int i = 1; i < hull->vertex_count; ++i) {
        const double candidate = ball_collision_geometry_vec3_dot(hull->local_vertices[i], local_direction);
        if (candidate > projection) { best = i; projection = candidate; }
    }
    *out_support = (BallCollisionConvexHullSupport3D){best, hull->local_vertices[best], projection};
    return isfinite(projection);
}

bool ball_collision_convex_hull_3d_write_summary(const BallCollisionConvexHull3D* hull, char* buffer, size_t buffer_size) {
    if (!ball_collision_convex_hull_3d_validate(hull) || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "convex_hull name=%s vertices=%d faces=%d centroid=(%.3f,%.3f,%.3f)m aabb_min=(%.3f,%.3f,%.3f)m aabb_max=(%.3f,%.3f,%.3f)m",
        hull->name, hull->vertex_count, hull->face_count, hull->local_centroid_m.x, hull->local_centroid_m.y, hull->local_centroid_m.z,
        hull->local_aabb.min_m.x, hull->local_aabb.min_m.y, hull->local_aabb.min_m.z,
        hull->local_aabb.max_m.x, hull->local_aabb.max_m.y, hull->local_aabb.max_m.z);
    return written >= 0 && (size_t)written < buffer_size;
}
