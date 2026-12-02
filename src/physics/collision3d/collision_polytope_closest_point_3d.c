#include "physics/collision3d/collision_polytope_closest_point_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <limits.h>
#include <math.h>

static const double BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON = 1.0e-8;

typedef struct BallPolytopeClosestFace3D {
    int vertex_count;
    BallCollisionVec3 normal;
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES];
} BallPolytopeClosestFace3D;

static bool finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 multiply(BallCollisionVec3 v, double factor) {
    return ball_collision_geometry_vec3_scale(v, factor);
}

static bool normalize_quaternion(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) ||
        length <= BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 first = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 second = ball_collision_geometry_vec3_cross(u, first);
    return add(v, add(multiply(first, 2.0*q.w), multiply(second, 2.0)));
}

static bool box_vertex(BallCollisionVec3 half, int index,
    BallCollisionVec3* out) {
    if (out == NULL || index < 0 || index >= 8) return false;
    *out = ball_collision_vec3(
        (index == 1 || index == 2 || index == 5 || index == 6) ? half.x : -half.x,
        (index == 2 || index == 3 || index == 6 || index == 7) ? half.y : -half.y,
        index >= 4 ? half.z : -half.z);
    return true;
}

static int face_count(const BallGjkShape3D* polytope) {
    if (polytope->kind == BALL_GJK_SHAPE_3D_BOX) return 6;
    if (polytope->kind == BALL_GJK_SHAPE_3D_HULL)
        return polytope->data.hull->face_count;
    if (polytope->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET &&
        polytope->data.convex_asset->face_count <= INT_MAX)
        return (int)polytope->data.convex_asset->face_count;
    return 0;
}

static bool build_face(const BallGjkShape3D* polytope, int face_index,
    BallPolytopeClosestFace3D* out) {
    static const int box_faces[6][4] = {
        {0,3,2,1}, {4,5,6,7}, {0,4,7,3},
        {1,2,6,5}, {0,1,5,4}, {3,7,6,2}
    };
    BallCollisionQuat3D q;
    BallPolytopeClosestFace3D face = {0};
    /* The sole caller validates the complete read-only shape once before
     * visiting faces. Repeating that full validation here was quadratic. */
    if (polytope == NULL || out == NULL ||
        (polytope->kind != BALL_GJK_SHAPE_3D_BOX &&
            polytope->kind != BALL_GJK_SHAPE_3D_HULL &&
            polytope->kind != BALL_GJK_SHAPE_3D_CONVEX_ASSET) ||
        !normalize_quaternion(polytope->orientation, &q) || face_index < 0 ||
        face_index >= face_count(polytope)) return false;
    if (polytope->kind == BALL_GJK_SHAPE_3D_BOX) {
        BallCollisionVec3 local_normal = {0};
        face.vertex_count = 4;
        for (int i = 0; i < 4; ++i) {
            BallCollisionVec3 local;
            if (!box_vertex(polytope->data.box_half_extents_m,
                    box_faces[face_index][i], &local)) return false;
            face.vertices[i] = add(polytope->position_m, rotate(q, local));
        }
        if (face_index == 0) local_normal.z = -1.0;
        else if (face_index == 1) local_normal.z = 1.0;
        else if (face_index == 2) local_normal.x = -1.0;
        else if (face_index == 3) local_normal.x = 1.0;
        else if (face_index == 4) local_normal.y = -1.0;
        else local_normal.y = 1.0;
        face.normal = rotate(q, local_normal);
    } else if (polytope->kind == BALL_GJK_SHAPE_3D_HULL) {
        const BallCollisionConvexHullFace3D* source =
            &polytope->data.hull->faces[face_index];
        face.vertex_count = source->vertex_count;
        face.normal = rotate(q, source->outward_normal);
        for (int i = 0; i < source->vertex_count; ++i)
            face.vertices[i] = add(polytope->position_m, rotate(q,
                polytope->data.hull->local_vertices[source->vertex_indices[i]]));
    } else {
        const BallCollisionConvexAssetFace3D* source =
            &polytope->data.convex_asset->faces[face_index];
        face.vertex_count = 3;
        face.normal = rotate(q, source->outward_normal);
        for (int i = 0; i < 3; ++i)
            face.vertices[i] = add(polytope->position_m, rotate(q,
                polytope->data.convex_asset->local_vertices[
                    source->vertex_indices[i]]));
    }
    *out = face;
    return true;
}

static BallCollisionVec3 closest_on_triangle(BallCollisionVec3 p,
    BallCollisionVec3 a, BallCollisionVec3 b, BallCollisionVec3 c) {
    const BallCollisionVec3 ab = subtract(b, a);
    const BallCollisionVec3 ac = subtract(c, a);
    const BallCollisionVec3 ap = subtract(p, a);
    const double ab_ap = ball_collision_geometry_vec3_dot(ab, ap);
    const double ac_ap = ball_collision_geometry_vec3_dot(ac, ap);
    if (ab_ap <= 0.0 && ac_ap <= 0.0) return a;
    const BallCollisionVec3 bp = subtract(p, b);
    const double ab_bp = ball_collision_geometry_vec3_dot(ab, bp);
    const double ac_bp = ball_collision_geometry_vec3_dot(ac, bp);
    if (ab_bp >= 0.0 && ac_bp <= ab_bp) return b;
    const double c_region = ab_ap*ac_bp - ab_bp*ac_ap;
    if (c_region <= 0.0 && ab_ap >= 0.0 && ab_bp <= 0.0)
        return add(a, multiply(ab, ab_ap / (ab_ap - ab_bp)));
    const BallCollisionVec3 cp = subtract(p, c);
    const double ab_cp = ball_collision_geometry_vec3_dot(ab, cp);
    const double ac_cp = ball_collision_geometry_vec3_dot(ac, cp);
    if (ac_cp >= 0.0 && ab_cp <= ac_cp) return c;
    const double b_region = ab_cp*ac_ap - ab_ap*ac_cp;
    if (b_region <= 0.0 && ac_ap >= 0.0 && ac_cp <= 0.0)
        return add(a, multiply(ac, ac_ap / (ac_ap - ac_cp)));
    const double a_region = ab_bp*ac_cp - ab_cp*ac_bp;
    if (a_region <= 0.0 && ac_bp - ab_bp >= 0.0 && ab_cp - ac_cp >= 0.0)
        return add(b, multiply(subtract(c, b),
            (ac_bp - ab_bp) / ((ac_bp - ab_bp) + (ab_cp - ac_cp))));
    const double inverse_sum = 1.0 / (a_region + b_region + c_region);
    return add(a, add(multiply(ab, b_region*inverse_sum),
        multiply(ac, c_region*inverse_sum)));
}

static double segment_distance(BallCollisionVec3 p, BallCollisionVec3 a,
    BallCollisionVec3 b) {
    const BallCollisionVec3 delta = subtract(b, a);
    const double denominator = ball_collision_geometry_vec3_dot(delta, delta);
    if (denominator <= BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON *
            BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON)
        return ball_collision_geometry_vec3_length(subtract(p, a));
    const double t = fmax(0.0, fmin(1.0,
        ball_collision_geometry_vec3_dot(subtract(p, a), delta) / denominator));
    return ball_collision_geometry_vec3_length(
        subtract(p, add(a, multiply(delta, t))));
}

static BallPolytopeClosestFeatureKind3D feature_kind(
    const BallPolytopeClosestFace3D* face, BallCollisionVec3 point) {
    double face_scale = 0.0;
    for (int i = 0; i < face->vertex_count; ++i) {
        const double edge_length = ball_collision_geometry_vec3_length(
            subtract(face->vertices[(i + 1) % face->vertex_count],
                face->vertices[i]));
        if (edge_length > face_scale) face_scale = edge_length;
    }
    const double tolerance = 1.0e-7 * (1.0 + face_scale);
    for (int i = 0; i < face->vertex_count; ++i)
        if (ball_collision_geometry_vec3_length(
                subtract(point, face->vertices[i])) <= tolerance)
            return BALL_POLYTOPE_CLOSEST_FEATURE_3D_VERTEX;
    for (int i = 0; i < face->vertex_count; ++i)
        if (segment_distance(point, face->vertices[i],
                face->vertices[(i + 1) % face->vertex_count]) <= tolerance)
            return BALL_POLYTOPE_CLOSEST_FEATURE_3D_EDGE;
    return BALL_POLYTOPE_CLOSEST_FEATURE_3D_FACE;
}

bool ball_polytope_closest_point_result_3d_validate(
    const BallPolytopeClosestPointResult3D* r) {
    return r != NULL && r->face_count > 0 &&
        r->face_count <= INT_MAX &&
        r->tested_triangle_count >= r->face_count &&
        r->closest_face_index >= 0 && r->closest_face_index < r->face_count &&
        r->closest_triangle_index >= 0 &&
        r->feature_kind >= BALL_POLYTOPE_CLOSEST_FEATURE_3D_FACE &&
        r->feature_kind <= BALL_POLYTOPE_CLOSEST_FEATURE_3D_VERTEX &&
        finite_vec3(r->closest_point_m) &&
        finite_vec3(r->closest_face_outward_normal) &&
        finite_vec3(r->direction_from_point_to_surface) &&
        isfinite(r->distance_m) && r->distance_m >= 0.0 &&
        fabs(ball_collision_geometry_vec3_length(
            r->closest_face_outward_normal) - 1.0) <= 1.0e-6 &&
        fabs(ball_collision_geometry_vec3_length(
            r->direction_from_point_to_surface) - 1.0) <= 1.0e-6;
}

bool ball_polytope_closest_point_3d(const BallGjkShape3D* polytope,
    BallCollisionVec3 point_m, BallPolytopeClosestPointResult3D* out_result) {
    BallPolytopeClosestPointResult3D result = {0};
    double best_squared_distance = DBL_MAX;
    if (out_result == NULL || !finite_vec3(point_m) || polytope == NULL ||
        !ball_gjk_shape_3d_validate(polytope) ||
        (polytope->kind != BALL_GJK_SHAPE_3D_BOX &&
            polytope->kind != BALL_GJK_SHAPE_3D_HULL &&
            polytope->kind != BALL_GJK_SHAPE_3D_CONVEX_ASSET)) return false;
    result.face_count = face_count(polytope);
    result.point_inside_polytope = true;
    result.closest_face_index = -1;
    result.closest_triangle_index = -1;
    for (int face_index = 0; face_index < result.face_count; ++face_index) {
        BallPolytopeClosestFace3D face;
        if (!build_face(polytope, face_index, &face)) return false;
        if (ball_collision_geometry_vec3_dot(
                subtract(point_m, face.vertices[0]), face.normal) >
                BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON)
            result.point_inside_polytope = false;
        for (int triangle = 0; triangle < face.vertex_count - 2; ++triangle) {
            const BallCollisionVec3 candidate = closest_on_triangle(point_m,
                face.vertices[0], face.vertices[triangle + 1],
                face.vertices[triangle + 2]);
            const BallCollisionVec3 delta = subtract(candidate, point_m);
            const double squared_distance =
                ball_collision_geometry_vec3_dot(delta, delta);
            ++result.tested_triangle_count;
            if (!isfinite(squared_distance)) return false;
            if (squared_distance < best_squared_distance) {
                best_squared_distance = squared_distance;
                result.closest_face_index = face_index;
                result.closest_triangle_index = triangle;
                result.closest_point_m = candidate;
                result.closest_face_outward_normal = face.normal;
                result.feature_kind = feature_kind(&face, candidate);
            }
        }
    }
    if (result.closest_face_index < 0 || !isfinite(best_squared_distance))
        return false;
    result.distance_m = sqrt(fmax(0.0, best_squared_distance));
    if (result.distance_m > BALL_POLYTOPE_CLOSEST_POINT_3D_EPSILON) {
        if (!ball_collision_geometry_vec3_normalize(
                subtract(result.closest_point_m, point_m),
                &result.direction_from_point_to_surface)) return false;
    } else {
        result.direction_from_point_to_surface =
            result.closest_face_outward_normal;
    }
    *out_result = result;
    return ball_polytope_closest_point_result_3d_validate(out_result);
}
