#include "physics/collision3d/collision_sphere_polytope_oracle_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <math.h>

static const double BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON = 1.0e-8;

typedef struct BallSpherePolytopeFace3D {
    int vertex_count;
    BallCollisionVec3 normal;
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES];
} BallSpherePolytopeFace3D;

static bool finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale(BallCollisionVec3 v, double factor) {
    return ball_collision_geometry_vec3_scale(v, factor);
}

static BallCollisionVec3 negate(BallCollisionVec3 v) {
    return scale(v, -1.0);
}

static bool normalize_quaternion(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) ||
        length <= BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return add(v, add(scale(uv, 2.0*q.w), scale(uuv, 2.0)));
}

static BallCollisionVec3 world_point(const BallGjkShape3D* shape,
    BallCollisionQuat3D q, BallCollisionVec3 local) {
    return add(shape->position_m, rotate(q, local));
}

static int polytope_face_count(const BallGjkShape3D* shape) {
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) return 6;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL) return shape->data.hull->face_count;
    return 0;
}

static bool box_local_vertex(BallCollisionVec3 h, int index,
    BallCollisionVec3* out) {
    if (out == NULL || index < 0 || index >= 8) return false;
    *out = ball_collision_vec3(
        (index == 1 || index == 2 || index == 5 || index == 6) ? h.x : -h.x,
        (index == 2 || index == 3 || index == 6 || index == 7) ? h.y : -h.y,
        index >= 4 ? h.z : -h.z);
    return true;
}

static bool polytope_face(const BallGjkShape3D* shape, int face_index,
    BallSpherePolytopeFace3D* out) {
    static const int box_faces[6][4] = {
        {0,3,2,1}, {4,5,6,7}, {0,4,7,3},
        {1,2,6,5}, {0,1,5,4}, {3,7,6,2}
    };
    BallCollisionQuat3D q;
    BallSpherePolytopeFace3D face = {0};
    if (shape == NULL || out == NULL || !ball_gjk_shape_3d_validate(shape) ||
        (shape->kind != BALL_GJK_SHAPE_3D_BOX &&
            shape->kind != BALL_GJK_SHAPE_3D_HULL) ||
        !normalize_quaternion(shape->orientation, &q) || face_index < 0 ||
        face_index >= polytope_face_count(shape)) return false;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        BallCollisionVec3 local_normal = ball_collision_vec3(0.0, 0.0, 0.0);
        face.vertex_count = 4;
        for (int i = 0; i < 4; ++i) {
            BallCollisionVec3 local;
            if (!box_local_vertex(shape->data.box_half_extents_m,
                    box_faces[face_index][i], &local)) return false;
            face.vertices[i] = world_point(shape, q, local);
        }
        if (face_index == 0) local_normal.z = -1.0;
        else if (face_index == 1) local_normal.z = 1.0;
        else if (face_index == 2) local_normal.x = -1.0;
        else if (face_index == 3) local_normal.x = 1.0;
        else if (face_index == 4) local_normal.y = -1.0;
        else local_normal.y = 1.0;
        face.normal = rotate(q, local_normal);
    } else {
        const BallCollisionConvexHullFace3D* source =
            &shape->data.hull->faces[face_index];
        face.vertex_count = source->vertex_count;
        face.normal = rotate(q, source->outward_normal);
        for (int i = 0; i < source->vertex_count; ++i)
            face.vertices[i] = world_point(shape, q,
                shape->data.hull->local_vertices[source->vertex_indices[i]]);
    }
    *out = face;
    return true;
}

/* Closest-point regions from Real-Time Collision Detection. This is a direct
 * point/triangle calculation and deliberately does not call support mapping. */
static BallCollisionVec3 closest_point_triangle(BallCollisionVec3 p,
    BallCollisionVec3 a, BallCollisionVec3 b, BallCollisionVec3 c) {
    const BallCollisionVec3 ab = sub(b, a);
    const BallCollisionVec3 ac = sub(c, a);
    const BallCollisionVec3 ap = sub(p, a);
    const double d1 = ball_collision_geometry_vec3_dot(ab, ap);
    const double d2 = ball_collision_geometry_vec3_dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const BallCollisionVec3 bp = sub(p, b);
    const double d3 = ball_collision_geometry_vec3_dot(ab, bp);
    const double d4 = ball_collision_geometry_vec3_dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1*d4 - d3*d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
        return add(a, scale(ab, d1 / (d1 - d3)));
    const BallCollisionVec3 cp = sub(p, c);
    const double d5 = ball_collision_geometry_vec3_dot(ab, cp);
    const double d6 = ball_collision_geometry_vec3_dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5*d2 - d1*d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
        return add(a, scale(ac, d2 / (d2 - d6)));
    const double va = d3*d6 - d5*d4;
    if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0)
        return add(b, scale(sub(c, b),
            (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    const double inverse = 1.0 / (va + vb + vc);
    return add(a, add(scale(ab, vb*inverse), scale(ac, vc*inverse)));
}

static double point_segment_distance(BallCollisionVec3 p,
    BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallCollisionVec3 ab = sub(b, a);
    const double length_squared = ball_collision_geometry_vec3_dot(ab, ab);
    if (length_squared <= BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON *
            BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON)
        return ball_collision_geometry_vec3_length(sub(p, a));
    const double raw_t = ball_collision_geometry_vec3_dot(sub(p, a), ab) /
        length_squared;
    const double t = fmax(0.0, fmin(1.0, raw_t));
    return ball_collision_geometry_vec3_length(sub(p, add(a, scale(ab, t))));
}

static BallSpherePolytopeOracleFeatureKind3D classify_feature(
    const BallSpherePolytopeFace3D* face, BallCollisionVec3 point) {
    double face_scale = 0.0;
    for (int i = 0; i < face->vertex_count; ++i) {
        const double edge_length = ball_collision_geometry_vec3_length(
            sub(face->vertices[(i + 1) % face->vertex_count],
                face->vertices[i]));
        if (edge_length > face_scale) face_scale = edge_length;
    }
    const double tolerance = 1.0e-7 * (1.0 + face_scale);
    for (int i = 0; i < face->vertex_count; ++i)
        if (ball_collision_geometry_vec3_length(
                sub(point, face->vertices[i])) <= tolerance)
            return BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX;
    for (int i = 0; i < face->vertex_count; ++i)
        if (point_segment_distance(point, face->vertices[i],
                face->vertices[(i + 1) % face->vertex_count]) <= tolerance)
            return BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE;
    return BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE;
}

const char* ball_sphere_polytope_oracle_kind_3d_name(
    BallSpherePolytopeOracleKind3D kind) {
    switch (kind) {
        case BALL_SPHERE_POLYTOPE_ORACLE_3D_SEPARATED: return "separated";
        case BALL_SPHERE_POLYTOPE_ORACLE_3D_TOUCHING: return "touching";
        case BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP: return "overlap";
        case BALL_SPHERE_POLYTOPE_ORACLE_3D_INVALID:
        default: return "invalid";
    }
}

const char* ball_sphere_polytope_oracle_feature_kind_3d_name(
    BallSpherePolytopeOracleFeatureKind3D kind) {
    switch (kind) {
        case BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE: return "face";
        case BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE: return "edge";
        case BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX: return "vertex";
        case BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_INVALID:
        default: return "invalid";
    }
}

bool ball_sphere_polytope_oracle_result_3d_validate(
    const BallSpherePolytopeOracleResult3D* r) {
    if (r == NULL || r->kind < BALL_SPHERE_POLYTOPE_ORACLE_3D_SEPARATED ||
        r->kind > BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP ||
        r->polytope_face_count <= 0 ||
        r->polytope_face_count > BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES ||
        r->tested_triangle_count < r->polytope_face_count ||
        r->closest_face_index < 0 ||
        r->closest_face_index >= r->polytope_face_count ||
        r->closest_triangle_index < 0 ||
        r->closest_feature_kind < BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE ||
        r->closest_feature_kind > BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX ||
        r->closest_point_tie_count <= 0 ||
        !finite_vec3(r->normal_from_a_to_b) ||
        !finite_vec3(r->sphere_surface_point_m) ||
        !finite_vec3(r->closest_polytope_point_m) ||
        !isfinite(r->center_to_surface_distance_m) ||
        !isfinite(r->penetration_depth_m) ||
        !isfinite(r->closest_distance_gap_m) ||
        r->center_to_surface_distance_m < 0.0 || r->penetration_depth_m < 0.0 ||
        r->closest_distance_gap_m < 0.0 ||
        fabs(ball_collision_geometry_vec3_length(r->normal_from_a_to_b) - 1.0) >
            1.0e-6) return false;
    if (r->kind != BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP)
        return !r->sphere_center_inside_polytope && r->penetration_depth_m == 0.0;
    return r->penetration_depth_m > 0.0;
}

bool ball_sphere_polytope_oracle_3d(const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b, BallSpherePolytopeOracleResult3D* out_result) {
    const BallGjkShape3D* sphere;
    const BallGjkShape3D* polytope;
    bool sphere_is_a;
    BallSpherePolytopeOracleResult3D result = {0};
    if (out_result == NULL || !ball_gjk_shape_3d_validate(shape_a) ||
        !ball_gjk_shape_3d_validate(shape_b)) return false;
    if (shape_a->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (shape_b->kind == BALL_GJK_SHAPE_3D_BOX ||
            shape_b->kind == BALL_GJK_SHAPE_3D_HULL)) {
        sphere = shape_a; polytope = shape_b; sphere_is_a = true;
    } else if (shape_b->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (shape_a->kind == BALL_GJK_SHAPE_3D_BOX ||
            shape_a->kind == BALL_GJK_SHAPE_3D_HULL)) {
        sphere = shape_b; polytope = shape_a; sphere_is_a = false;
    } else return false;

    result.sphere_is_shape_a = sphere_is_a;
    result.polytope_face_count = polytope_face_count(polytope);
    double best_distance = DBL_MAX;
    double second_distance = DBL_MAX;
    int best_face = -1;
    int best_triangle = -1;
    int tie_count = 0;
    bool inside = true;
    BallCollisionVec3 best_point = ball_collision_vec3(0.0, 0.0, 0.0);
    BallCollisionVec3 best_face_normal = ball_collision_vec3(0.0, 0.0, 0.0);
    BallSpherePolytopeOracleFeatureKind3D best_feature =
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_INVALID;
    for (int face_index = 0; face_index < result.polytope_face_count;
            ++face_index) {
        BallSpherePolytopeFace3D face;
        if (!polytope_face(polytope, face_index, &face)) return false;
        if (ball_collision_geometry_vec3_dot(sub(sphere->position_m,
                face.vertices[0]), face.normal) >
                BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON)
            inside = false;
        for (int triangle = 0; triangle < face.vertex_count - 2; ++triangle) {
            const BallCollisionVec3 candidate = closest_point_triangle(
                sphere->position_m, face.vertices[0], face.vertices[triangle + 1],
                face.vertices[triangle + 2]);
            const double distance = ball_collision_geometry_vec3_length(
                sub(candidate, sphere->position_m));
            ++result.tested_triangle_count;
            if (!isfinite(distance)) return false;
            const double comparison_tolerance =
                BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON *
                (1.0 + fmax(distance, best_distance == DBL_MAX ? 0.0 : best_distance));
            if (distance < best_distance - comparison_tolerance) {
                second_distance = best_distance;
                best_distance = distance;
                best_face = face_index;
                best_triangle = triangle;
                best_point = candidate;
                best_face_normal = face.normal;
                best_feature = classify_feature(&face, candidate);
                tie_count = 1;
            } else if (fabs(distance - best_distance) <= comparison_tolerance) {
                if (ball_collision_geometry_vec3_length(
                        sub(candidate, best_point)) > comparison_tolerance)
                    ++tie_count;
            } else if (distance < second_distance) {
                second_distance = distance;
            }
        }
    }
    if (best_face < 0 || best_triangle < 0 || !isfinite(best_distance) ||
        best_feature == BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_INVALID)
        return false;

    result.sphere_center_inside_polytope = inside;
    result.closest_face_index = best_face;
    result.closest_triangle_index = best_triangle;
    result.closest_feature_kind = best_feature;
    result.closest_point_tie_count = tie_count;
    result.center_to_surface_distance_m = best_distance;
    result.closest_distance_gap_m = isfinite(second_distance) ?
        fmax(0.0, second_distance - best_distance) : 0.0;
    result.closest_polytope_point_m = best_point;
    BallCollisionVec3 toward_surface;
    if (best_distance > BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON) {
        if (!ball_collision_geometry_vec3_normalize(
                sub(best_point, sphere->position_m), &toward_surface)) return false;
    } else {
        toward_surface = best_face_normal;
    }
    result.sphere_surface_point_m = add(sphere->position_m,
        scale(toward_surface, sphere->data.sphere_radius_m));
    BallCollisionVec3 sphere_to_polytope = inside ? negate(toward_surface) :
        toward_surface;
    result.normal_from_a_to_b = sphere_is_a ? sphere_to_polytope :
        negate(sphere_to_polytope);
    if (inside) {
        result.kind = BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP;
        result.penetration_depth_m = sphere->data.sphere_radius_m + best_distance;
    } else {
        const double signed_gap = best_distance - sphere->data.sphere_radius_m;
        if (signed_gap > BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON)
            result.kind = BALL_SPHERE_POLYTOPE_ORACLE_3D_SEPARATED;
        else if (signed_gap >= -BALL_SPHERE_POLYTOPE_ORACLE_3D_EPSILON)
            result.kind = BALL_SPHERE_POLYTOPE_ORACLE_3D_TOUCHING;
        else {
            result.kind = BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP;
            result.penetration_depth_m = -signed_gap;
        }
    }
    *out_result = result;
    return ball_sphere_polytope_oracle_result_3d_validate(out_result);
}
