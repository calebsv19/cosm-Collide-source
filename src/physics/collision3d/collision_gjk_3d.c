#include "physics/collision3d/collision_gjk_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"

#include <math.h>

enum { BALL_GJK_3D_SIMPLEX_CAPACITY = 4 };
static const double BALL_GJK_3D_EPSILON = 1.0e-8;

typedef struct BallGjkSimplex3D {
    BallCollisionVec3 points[BALL_GJK_3D_SIMPLEX_CAPACITY];
    int count;
} BallGjkSimplex3D;

static bool gjk_finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 gjk_negate(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_scale(v, -1.0);
}

static BallCollisionQuat3D gjk_quat_conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static bool gjk_quat_normalize(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (out == NULL || !isfinite(length) || length <= BALL_GJK_3D_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
    return true;
}

static BallCollisionVec3 gjk_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static bool gjk_shape_support_offset_3d(const BallGjkShape3D* shape,
    BallCollisionVec3 world_direction, BallCollisionVec3* out_offset) {
    BallCollisionQuat3D orientation;
    BallCollisionVec3 local_direction;
    BallCollisionVec3 local_point;
    /* Query-local helper: entry validates immutable geometry and placement.
     * No callback or mutation occurs during the support/simplex search. */
    if (out_offset == NULL ||
        ball_collision_geometry_vec3_length(world_direction) <= BALL_GJK_3D_EPSILON ||
        !gjk_quat_normalize(shape->orientation, &orientation)) return false;
    local_direction = gjk_rotate(gjk_quat_conjugate(orientation), world_direction);
    if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) {
        BallCollisionVec3 unit_direction;
        if (!ball_collision_geometry_vec3_normalize(local_direction, &unit_direction)) return false;
        local_point = ball_collision_geometry_vec3_scale(unit_direction, shape->data.sphere_radius_m);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        const BallCollisionVec3 h = shape->data.box_half_extents_m;
        local_point = ball_collision_vec3(local_direction.x >= 0.0 ? h.x : -h.x,
            local_direction.y >= 0.0 ? h.y : -h.y,
            local_direction.z >= 0.0 ? h.z : -h.z);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        BallCollisionConvexHullSupport3D support;
        if (!ball_collision_convex_hull_3d_support(shape->data.hull, local_direction, &support)) return false;
        local_point = support.local_point_m;
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        const BallCollisionConvexAsset3D* asset = shape->data.convex_asset;
        size_t best_index = 0;
        double best_dot = ball_collision_geometry_vec3_dot(
            asset->local_vertices[0], local_direction);
        bool verify_support = true;
        if (asset->neighbor_offsets != NULL && asset->neighbor_indices != NULL &&
            asset->neighbor_index_count > 0) {
            for (;;) {
                size_t next_index = best_index;
                double next_dot = best_dot;
                bool plateau = false;
                for (size_t i = asset->neighbor_offsets[best_index];
                     i < asset->neighbor_offsets[best_index + 1u]; ++i) {
                    const size_t neighbor = asset->neighbor_indices[i];
                    const double candidate = ball_collision_geometry_vec3_dot(
                        asset->local_vertices[neighbor], local_direction);
                    plateau |= fabs(candidate - best_dot) <= 1e-15;
                    if (candidate > next_dot + 1e-15) {
                        next_dot = candidate;
                        next_index = neighbor;
                    }
                }
                if (next_index == best_index) {
                    verify_support = plateau;
                    break;
                }
                best_index = next_index;
                best_dot = next_dot;
            }
        }
        if (verify_support) {
            /* An admitted triangulation can strand the walk on a flat
             * neighborhood. Verify the extreme while retaining an equally
             * good walk witness for stable simplex and contact ties. */
            const size_t walk_index = best_index;
            const double walk_dot = best_dot;
            for (size_t i = 0; i < asset->vertex_count; ++i) {
                const double candidate = ball_collision_geometry_vec3_dot(
                    asset->local_vertices[i], local_direction);
                if (candidate > best_dot) {
                    best_dot = candidate;
                    best_index = i;
                }
            }
            if (best_dot <= walk_dot + 1e-15) best_index = walk_index;
        }
        local_point = asset->local_vertices[best_index];
    } else if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        local_point = shape->data.triangle_vertices_m[0];
        double best_dot = ball_collision_geometry_vec3_dot(local_point, local_direction);
        for (int i = 1; i < 3; ++i) {
            const double candidate = ball_collision_geometry_vec3_dot(
                shape->data.triangle_vertices_m[i], local_direction);
            if (candidate > best_dot) { best_dot = candidate; local_point = shape->data.triangle_vertices_m[i]; }
        }
    } else return false;
    *out_offset = gjk_rotate(orientation, local_point);
    return gjk_finite_vec3(*out_offset);
}

bool ball_gjk_shape_support_3d(const BallGjkShape3D* shape,
    BallCollisionVec3 world_direction, BallCollisionVec3* out_point) {
    BallCollisionVec3 offset;
    if (out_point == NULL || !ball_gjk_shape_3d_validate(shape) ||
        !gjk_shape_support_offset_3d(shape, world_direction, &offset)) return false;
    *out_point = ball_collision_geometry_vec3_add(shape->position_m, offset);
    return gjk_finite_vec3(*out_point);
}

static bool gjk_minkowski_support_after_validation(const BallGjkShape3D* a, const BallGjkShape3D* b, BallCollisionVec3 direction, BallCollisionVec3* out) {
    BallCollisionVec3 offset_a;
    BallCollisionVec3 offset_b;
    if (out == NULL || !gjk_shape_support_offset_3d(a, direction, &offset_a) ||
        !gjk_shape_support_offset_3d(b, gjk_negate(direction), &offset_b)) return false;
    /* Preserve relative-geometry precision under large common translations.
     * Building two world points and subtracting them loses low bits before the
     * common origin can cancel. */
    *out = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_sub(a->position_m, b->position_m),
        ball_collision_geometry_vec3_sub(offset_a, offset_b));
    return gjk_finite_vec3(*out);
}

bool ball_gjk_minkowski_support_3d(const BallGjkShape3D* a,
    const BallGjkShape3D* b, BallCollisionVec3 direction, BallCollisionVec3* out) {
    if (!out || !ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b)) return false;
    return gjk_minkowski_support_after_validation(a, b, direction, out);
}

static bool gjk_simplex_has_point(const BallGjkSimplex3D* simplex, BallCollisionVec3 point) {
    if (simplex == NULL) return false;
    for (int i = 0; i < simplex->count; ++i) {
        if (ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(simplex->points[i], point)) <= BALL_GJK_3D_EPSILON) return true;
    }
    return false;
}

static bool gjk_touching_direction(const BallGjkShape3D* a, const BallGjkShape3D* b, BallCollisionVec3 direction) {
    BallCollisionVec3 support;
    const double length = ball_collision_geometry_vec3_length(direction);
    return length > BALL_GJK_3D_EPSILON && gjk_minkowski_support_after_validation(a, b, direction, &support) &&
        fabs(ball_collision_geometry_vec3_dot(support, direction)) <= BALL_GJK_3D_EPSILON * length;
}

static bool gjk_axis_touching(const BallGjkShape3D* a, const BallGjkShape3D* b) {
    BallCollisionVec3 directions[4] = {
        ball_collision_vec3(1.0, 0.0, 0.0), ball_collision_vec3(0.0, 1.0, 0.0),
        ball_collision_vec3(0.0, 0.0, 1.0), ball_collision_geometry_vec3_sub(b->position_m, a->position_m)
    };
    for (int i = 0; i < 4; ++i) {
        if (gjk_touching_direction(a, b, directions[i])) return true;
    }
    const BallGjkShape3D* shapes[2] = {a, b};
    for (int s = 0; s < 2; ++s) {
        BallCollisionQuat3D orientation;
        if (!gjk_quat_normalize(shapes[s]->orientation, &orientation)) return false;
        if (shapes[s]->kind == BALL_GJK_SHAPE_3D_BOX) {
            const BallCollisionVec3 axes[3] = {{1,0,0},{0,1,0},{0,0,1}};
            for (int axis = 0; axis < 3; ++axis)
                if (gjk_touching_direction(a, b, gjk_rotate(orientation, axes[axis]))) return true;
        } else if (shapes[s]->kind == BALL_GJK_SHAPE_3D_HULL) {
            for (int f = 0; f < shapes[s]->data.hull->face_count; ++f) {
                if (gjk_touching_direction(a, b, gjk_rotate(orientation, shapes[s]->data.hull->faces[f].outward_normal))) return true;
            }
        } else if (shapes[s]->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
            for (size_t f = 0; f < shapes[s]->data.convex_asset->face_count; ++f) {
                if (gjk_touching_direction(a, b, gjk_rotate(orientation,
                        shapes[s]->data.convex_asset->faces[f].outward_normal))) return true;
            }
        } else if (shapes[s]->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
            const BallCollisionVec3 ta = shapes[s]->data.triangle_vertices_m[0];
            const BallCollisionVec3 tb = shapes[s]->data.triangle_vertices_m[1];
            const BallCollisionVec3 tc = shapes[s]->data.triangle_vertices_m[2];
            if (gjk_touching_direction(shapes[0], shapes[1],
                    gjk_rotate(orientation, ball_collision_geometry_vec3_cross(
                        ball_collision_geometry_vec3_sub(tb, ta),
                        ball_collision_geometry_vec3_sub(tc, ta))))) return true;
        }
    }
    return false;
}

static bool gjk_sphere_polytope_recovery(const BallGjkShape3D* a,
    const BallGjkShape3D* b, int iterations, const BallGjkSimplex3D* simplex,
    BallCollisionVec3 direction, BallGjkResult3D* out_result) {
    const BallGjkShape3D* sphere = NULL;
    const BallGjkShape3D* polytope = NULL;
    BallPolytopeClosestPointResult3D closest;
    BallGjkIntersectionKind3D kind;
    if (a->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (b->kind == BALL_GJK_SHAPE_3D_BOX || b->kind == BALL_GJK_SHAPE_3D_HULL ||
            b->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = a; polytope = b;
    } else if (b->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (a->kind == BALL_GJK_SHAPE_3D_BOX || a->kind == BALL_GJK_SHAPE_3D_HULL ||
            a->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = b; polytope = a;
    } else return false;
    if (!ball_polytope_closest_point_3d(polytope, sphere->position_m, &closest))
        return false;
    if (closest.point_inside_polytope) {
        kind = BALL_GJK_INTERSECTION_3D_OVERLAP;
    } else {
        const double gap = closest.distance_m - sphere->data.sphere_radius_m;
        if (gap > BALL_GJK_3D_EPSILON)
            kind = BALL_GJK_INTERSECTION_3D_SEPARATED;
        else if (gap >= -BALL_GJK_3D_EPSILON)
            kind = BALL_GJK_INTERSECTION_3D_TOUCHING;
        else kind = BALL_GJK_INTERSECTION_3D_OVERLAP;
    }
    *out_result = (BallGjkResult3D){
        kind, iterations, simplex->count, direction, true
    };
    return ball_gjk_result_3d_validate(out_result);
}

static bool gjk_line(BallGjkSimplex3D* simplex, BallCollisionVec3* direction) {
    const BallCollisionVec3 a = simplex->points[1];
    const BallCollisionVec3 b = simplex->points[0];
    const BallCollisionVec3 ao = gjk_negate(a);
    const BallCollisionVec3 ab = ball_collision_geometry_vec3_sub(b, a);
    if (ball_collision_geometry_vec3_dot(ab, ao) > 0.0) {
        *direction = ball_collision_geometry_vec3_cross(ball_collision_geometry_vec3_cross(ab, ao), ab);
    } else {
        simplex->points[0] = a;
        simplex->count = 1;
        *direction = ao;
    }
    return false;
}

static bool gjk_triangle(BallGjkSimplex3D* simplex, BallCollisionVec3* direction) {
    const BallCollisionVec3 a = simplex->points[2];
    const BallCollisionVec3 b = simplex->points[1];
    const BallCollisionVec3 c = simplex->points[0];
    const BallCollisionVec3 ao = gjk_negate(a);
    const BallCollisionVec3 ab = ball_collision_geometry_vec3_sub(b, a);
    const BallCollisionVec3 ac = ball_collision_geometry_vec3_sub(c, a);
    const BallCollisionVec3 abc = ball_collision_geometry_vec3_cross(ab, ac);
    /* cross(ABC, AC) points outside the AC edge, away from B.  The previous
     * code used cross(AC, ABC), which reverses this half-space and can retain
     * a simplex on the wrong side of the origin. */
    const BallCollisionVec3 ac_out = ball_collision_geometry_vec3_cross(abc, ac);
    if (ball_collision_geometry_vec3_dot(ac_out, ao) > 0.0) {
        if (ball_collision_geometry_vec3_dot(ac, ao) > 0.0) {
            simplex->points[0] = c;
            simplex->points[1] = a;
            simplex->count = 2;
        } else {
            simplex->points[0] = b;
            simplex->points[1] = a;
            simplex->count = 2;
        }
        return gjk_line(simplex, direction);
    }
    const BallCollisionVec3 ab_out = ball_collision_geometry_vec3_cross(ab, abc);
    if (ball_collision_geometry_vec3_dot(ab_out, ao) > 0.0) {
        simplex->points[0] = b; simplex->points[1] = a; simplex->count = 2;
        return gjk_line(simplex, direction);
    }
    if (ball_collision_geometry_vec3_dot(abc, ao) > 0.0) *direction = abc;
    else { simplex->points[0] = b; simplex->points[1] = c; simplex->points[2] = a; *direction = gjk_negate(abc); }
    return false;
}

static bool gjk_tetrahedron_reduce_face(BallGjkSimplex3D* simplex,
    BallCollisionVec3* direction, BallCollisionVec3 a, BallCollisionVec3 b,
    BallCollisionVec3 c, BallCollisionVec3 opposite) {
    const BallCollisionVec3 ao = gjk_negate(a);
    BallCollisionVec3 normal = ball_collision_geometry_vec3_cross(
        ball_collision_geometry_vec3_sub(b, a),
        ball_collision_geometry_vec3_sub(c, a));
    const bool flipped = ball_collision_geometry_vec3_dot(normal,
        ball_collision_geometry_vec3_sub(opposite, a)) > 0.0;
    if (flipped) normal = gjk_negate(normal);
    if (ball_collision_geometry_vec3_dot(normal, ao) <= 0.0) return false;
    /* Preserve the outward face winding before handing the reduced simplex
     * back to the triangle region solver. */
    if (flipped) {
        simplex->points[0] = b;
        simplex->points[1] = c;
    } else {
        simplex->points[0] = c;
        simplex->points[1] = b;
    }
    simplex->points[2] = a;
    simplex->count = 3;
    (void)gjk_triangle(simplex, direction);
    return true;
}

static bool gjk_tetrahedron(BallGjkSimplex3D* simplex, BallCollisionVec3* direction) {
    const BallCollisionVec3 a = simplex->points[3];
    const BallCollisionVec3 b = simplex->points[2];
    const BallCollisionVec3 c = simplex->points[1];
    const BallCollisionVec3 d = simplex->points[0];
    if (gjk_tetrahedron_reduce_face(simplex, direction, a, b, c, d))
        return false;
    if (gjk_tetrahedron_reduce_face(simplex, direction, a, c, d, b))
        return false;
    if (gjk_tetrahedron_reduce_face(simplex, direction, a, d, b, c))
        return false;
    return true;
}

static bool gjk_handle_simplex(BallGjkSimplex3D* simplex, BallCollisionVec3* direction) {
    if (simplex->count == 2) return gjk_line(simplex, direction);
    if (simplex->count == 3) return gjk_triangle(simplex, direction);
    if (simplex->count == 4) return gjk_tetrahedron(simplex, direction);
    *direction = gjk_negate(simplex->points[0]);
    return false;
}

BallGjkShape3D ball_gjk_shape_3d_sphere(BallCollisionVec3 position_m, double radius_m) {
    return (BallGjkShape3D){BALL_GJK_SHAPE_3D_SPHERE, position_m, ball_collision_quat3d_identity(), {.sphere_radius_m = radius_m}};
}

BallGjkShape3D ball_gjk_shape_3d_box(BallCollisionVec3 position_m, BallCollisionQuat3D orientation, BallCollisionVec3 half_extents_m) {
    return (BallGjkShape3D){BALL_GJK_SHAPE_3D_BOX, position_m, orientation, {.box_half_extents_m = half_extents_m}};
}

BallGjkShape3D ball_gjk_shape_3d_hull(const BallCollisionConvexHull3D* hull, BallCollisionVec3 position_m, BallCollisionQuat3D orientation) {
    return (BallGjkShape3D){BALL_GJK_SHAPE_3D_HULL, position_m, orientation, {.hull = hull}};
}

BallGjkShape3D ball_gjk_shape_3d_convex_asset(
    const BallCollisionConvexAsset3D* asset, BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation) {
    return (BallGjkShape3D){BALL_GJK_SHAPE_3D_CONVEX_ASSET, position_m,
        orientation, {.convex_asset = asset}};
}

BallGjkShape3D ball_gjk_shape_3d_triangle(
    BallCollisionVec3 a, BallCollisionVec3 b, BallCollisionVec3 c) {
    BallGjkShape3D shape = {BALL_GJK_SHAPE_3D_TRIANGLE,
        {0,0,0}, {1,0,0,0}, {0}};
    shape.data.triangle_vertices_m[0] = a;
    shape.data.triangle_vertices_m[1] = b;
    shape.data.triangle_vertices_m[2] = c;
    return shape;
}

bool ball_gjk_shape_3d_validate(const BallGjkShape3D* shape) {
    BallCollisionQuat3D normalized;
    if (shape == NULL || !gjk_finite_vec3(shape->position_m) || !gjk_quat_normalize(shape->orientation, &normalized)) return false;
    if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) return isfinite(shape->data.sphere_radius_m) && shape->data.sphere_radius_m > 0.0;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) return gjk_finite_vec3(shape->data.box_half_extents_m) && shape->data.box_half_extents_m.x > 0.0 && shape->data.box_half_extents_m.y > 0.0 && shape->data.box_half_extents_m.z > 0.0;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL)
        return ball_collision_convex_hull_3d_validate(shape->data.hull);
    if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        const BallCollisionVec3 a = shape->data.triangle_vertices_m[0];
        const BallCollisionVec3 b = shape->data.triangle_vertices_m[1];
        const BallCollisionVec3 c = shape->data.triangle_vertices_m[2];
        return gjk_finite_vec3(a) && gjk_finite_vec3(b) && gjk_finite_vec3(c) &&
            ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_cross(
                ball_collision_geometry_vec3_sub(b, a),
                ball_collision_geometry_vec3_sub(c, a))) > BALL_GJK_3D_EPSILON;
    }
    if (shape->kind != BALL_GJK_SHAPE_3D_CONVEX_ASSET) return false;
    const BallCollisionConvexAsset3D* asset = shape->data.convex_asset;
    if (asset == NULL || asset->vertex_count < 4 || asset->face_count < 4 ||
        asset->local_vertices == NULL || asset->faces == NULL ||
        !(asset->volume_m3 > 0.0) || !isfinite(asset->volume_m3) ||
        !gjk_finite_vec3(asset->local_aabb.min_m) ||
        !gjk_finite_vec3(asset->local_aabb.max_m)) return false;
    for (size_t i = 0; i < asset->vertex_count; ++i)
        if (!gjk_finite_vec3(asset->local_vertices[i])) return false;
    return true;
}

bool ball_gjk_shape_3d_characteristic_length_m(
    const BallGjkShape3D* shape, double* out_length_m) {
    if (out_length_m == NULL || !ball_gjk_shape_3d_validate(shape)) return false;
    double length_m = 0.0;
    if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) {
        length_m = 2.0 * shape->data.sphere_radius_m;
    } else if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        const BallCollisionVec3 h = shape->data.box_half_extents_m;
        length_m = 2.0 * fmin(h.x, fmin(h.y, h.z));
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        const BallCollisionAabb3D aabb = shape->data.hull->local_aabb;
        const BallCollisionVec3 span = ball_collision_geometry_vec3_sub(aabb.max_m, aabb.min_m);
        length_m = fmin(span.x, fmin(span.y, span.z));
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        const BallCollisionAabb3D aabb = shape->data.convex_asset->local_aabb;
        const BallCollisionVec3 span = ball_collision_geometry_vec3_sub(aabb.max_m, aabb.min_m);
        length_m = fmin(span.x, fmin(span.y, span.z));
    } else if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        const BallCollisionVec3 a = shape->data.triangle_vertices_m[0];
        const BallCollisionVec3 b = shape->data.triangle_vertices_m[1];
        const BallCollisionVec3 c = shape->data.triangle_vertices_m[2];
        length_m = fmin(ball_collision_geometry_vec3_length(
                ball_collision_geometry_vec3_sub(b, a)),
            fmin(ball_collision_geometry_vec3_length(
                    ball_collision_geometry_vec3_sub(c, b)),
                ball_collision_geometry_vec3_length(
                    ball_collision_geometry_vec3_sub(a, c))));
    }
    if (!(length_m > 0.0) || !isfinite(length_m)) return false;
    *out_length_m = length_m;
    return true;
}

const char* ball_gjk_intersection_kind_3d_name(BallGjkIntersectionKind3D kind) {
    switch (kind) {
        case BALL_GJK_INTERSECTION_3D_SEPARATED: return "separated";
        case BALL_GJK_INTERSECTION_3D_TOUCHING: return "touching";
        case BALL_GJK_INTERSECTION_3D_OVERLAP: return "overlap";
        case BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT: return "iteration_limit";
        case BALL_GJK_INTERSECTION_3D_INVALID:
        default: return "invalid";
    }
}

bool ball_gjk_result_3d_validate(const BallGjkResult3D* result) {
    return result != NULL &&
        result->kind >= BALL_GJK_INTERSECTION_3D_SEPARATED &&
        result->kind <= BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT &&
        result->iterations > 0 &&
        result->iterations <= BALL_GJK_3D_MAX_ITERATION_LIMIT &&
        result->simplex_count > 0 &&
        result->simplex_count <= BALL_GJK_3D_SIMPLEX_CAPACITY &&
        gjk_finite_vec3(result->last_direction) &&
        (!result->analytic_recovery_used ||
            result->kind != BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT);
}

bool ball_gjk_intersect_3d(const BallGjkShape3D* a, const BallGjkShape3D* b, int iteration_limit, BallGjkResult3D* out_result) {
    BallGjkSimplex3D simplex = {0};
    BallCollisionVec3 direction;
    BallCollisionVec3 support;
    BallGjkResult3D result = {
        BALL_GJK_INTERSECTION_3D_INVALID, 0, 0, {0}, false
    };
    if (out_result == NULL || !ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b)) return false;
    if (iteration_limit <= 0) iteration_limit = BALL_GJK_3D_DEFAULT_ITERATION_LIMIT;
    else if (iteration_limit > BALL_GJK_3D_MAX_ITERATION_LIMIT)
        iteration_limit = BALL_GJK_3D_MAX_ITERATION_LIMIT;
    direction = ball_collision_geometry_vec3_sub(a->position_m, b->position_m);
    if (ball_collision_geometry_vec3_length(direction) <= BALL_GJK_3D_EPSILON) direction = ball_collision_vec3(1.0, 0.0, 0.0);
    if (!gjk_minkowski_support_after_validation(a, b, direction, &support)) return false;
    simplex.points[0] = support; simplex.count = 1; direction = gjk_negate(support);
    for (int iteration = 1; iteration <= iteration_limit; ++iteration) {
        if (iteration >
                BALL_GJK_3D_SPHERE_POLYTOPE_RECOVERY_AFTER_ITERATIONS &&
            iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
            gjk_sphere_polytope_recovery(a, b, iteration, &simplex,
                direction, &result)) {
            *out_result = result;
            return true;
        }
        const double direction_length = ball_collision_geometry_vec3_length(direction);
        if (!isfinite(direction_length)) return false;
        if (direction_length <= BALL_GJK_3D_EPSILON) {
            /* The origin can lie on a lower-dimensional simplex both when
             * surfaces merely touch and when one Minkowski segment crosses
             * the origin during a real overlap (notably aligned boxes). */
            if (iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
                gjk_sphere_polytope_recovery(a, b, iteration, &simplex,
                    direction, &result)) {
                *out_result = result;
                return true;
            }
            result = (BallGjkResult3D){gjk_axis_touching(a, b) ? BALL_GJK_INTERSECTION_3D_TOUCHING :
                (iteration_limit < 4 ? BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT : BALL_GJK_INTERSECTION_3D_OVERLAP),
                iteration, simplex.count, direction, false};
            *out_result = result; return ball_gjk_result_3d_validate(out_result);
        }
        if (!gjk_minkowski_support_after_validation(a, b, direction, &support)) return false;
        const double projection = ball_collision_geometry_vec3_dot(support, direction);
        const double projection_tolerance = BALL_GJK_3D_EPSILON * direction_length;
        if (projection < -projection_tolerance) {
            result = (BallGjkResult3D){
                BALL_GJK_INTERSECTION_3D_SEPARATED, iteration, simplex.count,
                direction, false};
            *out_result = result; return ball_gjk_result_3d_validate(out_result);
        }
        if (fabs(projection) <= projection_tolerance) {
            if (iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
                gjk_sphere_polytope_recovery(a, b, iteration, &simplex,
                    direction, &result)) {
                *out_result = result;
                return true;
            }
            result = (BallGjkResult3D){
                BALL_GJK_INTERSECTION_3D_TOUCHING, iteration, simplex.count,
                direction, false};
            *out_result = result; return ball_gjk_result_3d_validate(out_result);
        }
        if (gjk_simplex_has_point(&simplex, support)) {
            /* A repeated support point cannot expand a simplex that has not
             * enclosed the origin.  Treat an intentionally under-budget query
             * as limited; otherwise this is a separated stalled search.  The
             * former conservative-overlap fallback produced false contacts. */
            if (iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
                gjk_sphere_polytope_recovery(a, b, iteration, &simplex,
                    direction, &result)) {
                *out_result = result;
                return true;
            }
            result = (BallGjkResult3D){gjk_axis_touching(a, b) ? BALL_GJK_INTERSECTION_3D_TOUCHING :
                (iteration_limit < 4 ? BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT : BALL_GJK_INTERSECTION_3D_SEPARATED),
                iteration, simplex.count, direction, false};
            *out_result = result; return ball_gjk_result_3d_validate(out_result);
        }
        simplex.points[simplex.count++] = support;
        if (gjk_handle_simplex(&simplex, &direction)) {
            if (iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
                gjk_sphere_polytope_recovery(a, b, iteration, &simplex,
                    direction, &result)) {
                *out_result = result;
                return true;
            }
            result = (BallGjkResult3D){
                gjk_axis_touching(a, b) ? BALL_GJK_INTERSECTION_3D_TOUCHING :
                    BALL_GJK_INTERSECTION_3D_OVERLAP,
                iteration, simplex.count, direction, false};
            *out_result = result; return ball_gjk_result_3d_validate(out_result);
        }
    }
    if (iteration_limit >= BALL_GJK_3D_DEFAULT_ITERATION_LIMIT &&
        gjk_sphere_polytope_recovery(a, b, iteration_limit, &simplex,
            direction, &result)) {
        *out_result = result;
        return true;
    }
    result = (BallGjkResult3D){
        gjk_axis_touching(a, b) ? BALL_GJK_INTERSECTION_3D_TOUCHING :
            BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT,
        iteration_limit, simplex.count, direction, false};
    *out_result = result;
    return ball_gjk_result_3d_validate(out_result);
}
