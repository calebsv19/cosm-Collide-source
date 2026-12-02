#include "physics/collision3d/collision_polytope_sat_oracle_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <math.h>

static const double BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON = 1.0e-8;

typedef struct BallPolytopeSatAxis3D {
    BallCollisionVec3 direction;
    BallPolytopeSatOracleAxisKind3D kind;
    int index_a;
    int index_b;
} BallPolytopeSatAxis3D;

typedef struct BallPolytopeSatShape3D {
    BallCollisionVec3 centroid_m;
    int vertex_count;
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    int face_axis_count;
    BallCollisionVec3 face_axes[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    int edge_direction_count;
    BallCollisionVec3 edge_directions[BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS];
} BallPolytopeSatShape3D;

static bool finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 negate(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_scale(v, -1.0);
}

static bool normalize_quaternion(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) || length <= BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON)
        return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0*q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static BallCollisionVec3 transform_point(
    const BallGjkShape3D* shape, BallCollisionQuat3D q, BallCollisionVec3 local) {
    return ball_collision_geometry_vec3_add(shape->position_m, rotate(q, local));
}

static bool add_unique_direction(
    BallCollisionVec3* directions, int* count, int capacity, BallCollisionVec3 direction) {
    BallCollisionVec3 unit;
    if (directions == NULL || count == NULL || !finite_vec3(direction) ||
        !ball_collision_geometry_vec3_normalize(direction, &unit)) return false;
    for (int i = 0; i < *count; ++i)
        if (fabs(ball_collision_geometry_vec3_dot(directions[i], unit)) >=
                1.0 - BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON)
            return true;
    if (*count >= capacity) return false;
    directions[(*count)++] = unit;
    return true;
}

static bool box_local_vertex(BallCollisionVec3 half, int index, BallCollisionVec3* out) {
    if (out == NULL || index < 0 || index >= 8) return false;
    *out = ball_collision_vec3(
        (index == 1 || index == 2 || index == 5 || index == 6) ? half.x : -half.x,
        (index == 2 || index == 3 || index == 6 || index == 7) ? half.y : -half.y,
        index >= 4 ? half.z : -half.z);
    return true;
}

static bool build_shape(const BallGjkShape3D* shape, BallPolytopeSatShape3D* out) {
    BallCollisionQuat3D q;
    BallPolytopeSatShape3D built = {0};
    if (shape == NULL || out == NULL || !ball_gjk_shape_3d_validate(shape) ||
        (shape->kind != BALL_GJK_SHAPE_3D_BOX && shape->kind != BALL_GJK_SHAPE_3D_HULL) ||
        !normalize_quaternion(shape->orientation, &q)) return false;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        static const BallCollisionVec3 local_axes[3] = {
            {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
        };
        built.vertex_count = 8;
        built.centroid_m = shape->position_m;
        for (int i = 0; i < built.vertex_count; ++i) {
            BallCollisionVec3 local;
            if (!box_local_vertex(shape->data.box_half_extents_m, i, &local)) return false;
            built.vertices[i] = transform_point(shape, q, local);
        }
        for (int i = 0; i < 3; ++i) {
            const BallCollisionVec3 axis = rotate(q, local_axes[i]);
            if (!add_unique_direction(built.face_axes, &built.face_axis_count,
                    BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES, axis) ||
                !add_unique_direction(built.edge_directions,
                    &built.edge_direction_count,
                    BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS, axis))
                return false;
        }
    } else {
        const BallCollisionConvexHull3D* hull = shape->data.hull;
        built.centroid_m = transform_point(shape, q, hull->local_centroid_m);
        built.vertex_count = hull->vertex_count;
        for (int i = 0; i < hull->vertex_count; ++i)
            built.vertices[i] = transform_point(shape, q, hull->local_vertices[i]);
        for (int face_index = 0; face_index < hull->face_count; ++face_index) {
            const BallCollisionConvexHullFace3D* face = &hull->faces[face_index];
            if (!add_unique_direction(built.face_axes, &built.face_axis_count,
                    BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES,
                    rotate(q, face->outward_normal))) return false;
            for (int i = 0; i < face->vertex_count; ++i) {
                const BallCollisionVec3 a =
                    hull->local_vertices[face->vertex_indices[i]];
                const BallCollisionVec3 b = hull->local_vertices[
                    face->vertex_indices[(i + 1) % face->vertex_count]];
                if (!add_unique_direction(built.edge_directions,
                        &built.edge_direction_count,
                        BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS,
                        rotate(q, ball_collision_geometry_vec3_sub(b, a))))
                    return false;
            }
        }
    }
    if (built.vertex_count < 4 || built.face_axis_count <= 0 ||
        built.edge_direction_count <= 0) return false;
    *out = built;
    return true;
}

static bool add_axis(BallPolytopeSatAxis3D* axes, int* count,
    BallCollisionVec3 direction, BallPolytopeSatOracleAxisKind3D kind,
    int index_a, int index_b) {
    BallCollisionVec3 unit;
    if (axes == NULL || count == NULL ||
        !ball_collision_geometry_vec3_normalize(direction, &unit)) return true;
    for (int i = 0; i < *count; ++i)
        if (fabs(ball_collision_geometry_vec3_dot(axes[i].direction, unit)) >=
                1.0 - BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON)
            return true;
    if (*count >= BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES) return false;
    axes[(*count)++] = (BallPolytopeSatAxis3D){unit, kind, index_a, index_b};
    return true;
}

static void project(const BallPolytopeSatShape3D* shape,
    BallCollisionVec3 origin, BallCollisionVec3 axis,
    double* out_min, double* out_max, int* out_min_index, int* out_max_index) {
    double minimum = DBL_MAX;
    double maximum = -DBL_MAX;
    int minimum_index = -1;
    int maximum_index = -1;
    for (int i = 0; i < shape->vertex_count; ++i) {
        const double value = ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_sub(shape->vertices[i], origin), axis);
        if (value < minimum) { minimum = value; minimum_index = i; }
        if (value > maximum) { maximum = value; maximum_index = i; }
    }
    *out_min = minimum;
    *out_max = maximum;
    *out_min_index = minimum_index;
    *out_max_index = maximum_index;
}

const char* ball_polytope_sat_oracle_kind_3d_name(BallPolytopeSatOracleKind3D kind) {
    switch (kind) {
        case BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED: return "separated";
        case BALL_POLYTOPE_SAT_ORACLE_3D_TOUCHING: return "touching";
        case BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP: return "overlap";
        case BALL_POLYTOPE_SAT_ORACLE_3D_INVALID:
        default: return "invalid";
    }
}

const char* ball_polytope_sat_oracle_axis_kind_3d_name(
    BallPolytopeSatOracleAxisKind3D kind) {
    switch (kind) {
        case BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A: return "face_a";
        case BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_B: return "face_b";
        case BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE: return "edge_edge";
        case BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_INVALID:
        default: return "invalid";
    }
}

bool ball_polytope_sat_oracle_result_3d_validate(
    const BallPolytopeSatOracleResult3D* result) {
    if (result == NULL || result->kind < BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED ||
        result->kind > BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP ||
        result->vertex_count_a < 4 ||
        result->vertex_count_a > BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES ||
        result->vertex_count_b < 4 ||
        result->vertex_count_b > BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES ||
        result->face_axis_count <= 0 ||
        result->face_axis_count > 2 * BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES ||
        result->edge_direction_count_a <= 0 ||
        result->edge_direction_count_a > BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS ||
        result->edge_direction_count_b <= 0 ||
        result->edge_direction_count_b > BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS ||
        result->edge_cross_axis_count < 0 ||
        result->edge_cross_axis_count >
            BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES ||
        result->tested_axis_count < result->face_axis_count ||
        result->tested_axis_count > BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES ||
        result->tested_axis_count !=
            result->face_axis_count + result->edge_cross_axis_count ||
        !finite_vec3(result->normal_from_a_to_b) ||
        !finite_vec3(result->support_a_m) || !finite_vec3(result->support_b_m) ||
        !isfinite(result->penetration_depth_m) ||
        !isfinite(result->limiting_axis_gap_m) ||
        result->penetration_depth_m < 0.0 || result->limiting_axis_gap_m < 0.0)
        return false;
    if (result->kind != BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP)
        return result->penetration_depth_m == 0.0 &&
            result->limiting_axis_kind == BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_INVALID;
    return result->penetration_depth_m > 0.0 &&
        result->limiting_axis_kind >= BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A &&
        result->limiting_axis_kind <= BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE &&
        result->limiting_axis_tie_count >= 1 &&
        fabs(ball_collision_geometry_vec3_length(result->normal_from_a_to_b) - 1.0) <= 1.0e-6;
}

bool ball_polytope_sat_oracle_3d(const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b, BallPolytopeSatOracleResult3D* out_result) {
    BallPolytopeSatShape3D a, b;
    BallPolytopeSatAxis3D axes[BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES];
    BallPolytopeSatOracleResult3D result = {0};
    int axis_count = 0;
    if (out_result == NULL || !build_shape(shape_a, &a) || !build_shape(shape_b, &b))
        return false;
    for (int i = 0; i < a.face_axis_count; ++i)
        if (!add_axis(axes, &axis_count, a.face_axes[i],
                BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A, i, -1)) return false;
    for (int i = 0; i < b.face_axis_count; ++i)
        if (!add_axis(axes, &axis_count, b.face_axes[i],
                BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_B, -1, i)) return false;
    const int face_axis_count = axis_count;
    for (int i = 0; i < a.edge_direction_count; ++i)
        for (int j = 0; j < b.edge_direction_count; ++j)
            if (!add_axis(axes, &axis_count,
                    ball_collision_geometry_vec3_cross(
                        a.edge_directions[i], b.edge_directions[j]),
                    BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE, i, j))
                return false;
    result.vertex_count_a = a.vertex_count;
    result.vertex_count_b = b.vertex_count;
    result.face_axis_count = face_axis_count;
    result.edge_direction_count_a = a.edge_direction_count;
    result.edge_direction_count_b = b.edge_direction_count;
    result.edge_cross_axis_count = axis_count - face_axis_count;
    result.tested_axis_count = axis_count;
    if (axis_count <= 0) return false;

    const BallCollisionVec3 origin = ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_add(a.centroid_m, b.centroid_m), 0.5);
    const BallCollisionVec3 center_delta =
        ball_collision_geometry_vec3_sub(b.centroid_m, a.centroid_m);
    double best_depth = DBL_MAX;
    double second_depth = DBL_MAX;
    int best_axis = -1;
    int best_a_index = -1;
    int best_b_index = -1;
    int tie_count = 0;
    bool has_separating_axis = false;
    bool has_touching_axis = false;
    BallCollisionVec3 best_normal = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int axis_index = 0; axis_index < axis_count; ++axis_index) {
        BallCollisionVec3 n = axes[axis_index].direction;
        if (ball_collision_geometry_vec3_dot(center_delta, n) < 0.0) n = negate(n);
        double a_min, a_max, b_min, b_max;
        int a_min_index, a_max_index, b_min_index, b_max_index;
        project(&a, origin, n, &a_min, &a_max, &a_min_index, &a_max_index);
        project(&b, origin, n, &b_min, &b_max, &b_min_index, &b_max_index);
        const double a_to_b = a_max - b_min;
        const double b_to_a = b_max - a_min;
        if (a_to_b < -BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON ||
            b_to_a < -BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON) {
            has_separating_axis = true;
            continue;
        }
        const double depth = fmin(a_to_b, b_to_a);
        if (depth <= BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON) {
            has_touching_axis = true;
            continue;
        }
        const bool use_a_to_b = a_to_b < b_to_a;
        const BallCollisionVec3 candidate_normal = use_a_to_b ? n : negate(n);
        const int candidate_a_index = use_a_to_b ? a_max_index : a_min_index;
        const int candidate_b_index = use_a_to_b ? b_min_index : b_max_index;
        if (depth < best_depth - BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON) {
            second_depth = best_depth;
            best_depth = depth;
            best_axis = axis_index;
            best_normal = candidate_normal;
            best_a_index = candidate_a_index;
            best_b_index = candidate_b_index;
            tie_count = 1;
        } else if (fabs(depth - best_depth) <= BALL_POLYTOPE_SAT_ORACLE_3D_EPSILON) {
            ++tie_count;
        } else if (depth < second_depth) {
            second_depth = depth;
        }
    }
    if (has_separating_axis || has_touching_axis) {
        result.kind = has_separating_axis ? BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED :
            BALL_POLYTOPE_SAT_ORACLE_3D_TOUCHING;
        *out_result = result;
        return ball_polytope_sat_oracle_result_3d_validate(out_result);
    }
    if (best_axis < 0 || best_a_index < 0 || best_b_index < 0 || !isfinite(best_depth))
        return false;
    result.kind = BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP;
    result.limiting_axis_kind = axes[best_axis].kind;
    result.limiting_axis_index_a = axes[best_axis].index_a;
    result.limiting_axis_index_b = axes[best_axis].index_b;
    result.limiting_axis_tie_count = tie_count;
    result.normal_from_a_to_b = best_normal;
    result.penetration_depth_m = best_depth;
    result.limiting_axis_gap_m = isfinite(second_depth) ?
        fmax(0.0, second_depth - best_depth) : 0.0;
    result.support_a_m = a.vertices[best_a_index];
    result.support_b_m = b.vertices[best_b_index];
    *out_result = result;
    return ball_polytope_sat_oracle_result_3d_validate(out_result);
}
