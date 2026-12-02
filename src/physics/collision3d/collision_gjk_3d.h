#ifndef BALL_BOUNCE_COLLISION_GJK_3D_H
#define BALL_BOUNCE_COLLISION_GJK_3D_H

#include "physics/collision3d/collision_convex_hull_3d.h"
#include "physics/collision3d/collision_convex_asset_3d.h"

enum {
    BALL_GJK_3D_DEFAULT_ITERATION_LIMIT = 32,
    BALL_GJK_3D_MAX_ITERATION_LIMIT = 128,
    BALL_GJK_3D_SPHERE_POLYTOPE_RECOVERY_AFTER_ITERATIONS = 16
};

typedef enum BallGjkShapeKind3D {
    BALL_GJK_SHAPE_3D_INVALID = 0,
    BALL_GJK_SHAPE_3D_SPHERE = 1,
    BALL_GJK_SHAPE_3D_BOX = 2,
    BALL_GJK_SHAPE_3D_HULL = 3,
    BALL_GJK_SHAPE_3D_CONVEX_ASSET = 4,
    BALL_GJK_SHAPE_3D_TRIANGLE = 5
} BallGjkShapeKind3D;

typedef struct BallGjkShape3D {
    BallGjkShapeKind3D kind;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    union {
        double sphere_radius_m;
        BallCollisionVec3 box_half_extents_m;
        const BallCollisionConvexHull3D* hull;
        const BallCollisionConvexAsset3D* convex_asset;
        BallCollisionVec3 triangle_vertices_m[3];
    } data;
} BallGjkShape3D;

typedef enum BallGjkIntersectionKind3D {
    BALL_GJK_INTERSECTION_3D_INVALID = 0,
    BALL_GJK_INTERSECTION_3D_SEPARATED = 1,
    BALL_GJK_INTERSECTION_3D_TOUCHING = 2,
    BALL_GJK_INTERSECTION_3D_OVERLAP = 3,
    BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT = 4
} BallGjkIntersectionKind3D;

typedef struct BallGjkResult3D {
    BallGjkIntersectionKind3D kind;
    int iterations;
    int simplex_count;
    BallCollisionVec3 last_direction;
    bool analytic_recovery_used;
} BallGjkResult3D;

BallGjkShape3D ball_gjk_shape_3d_sphere(
    BallCollisionVec3 position_m,
    double radius_m);
BallGjkShape3D ball_gjk_shape_3d_box(
    BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation,
    BallCollisionVec3 half_extents_m);
BallGjkShape3D ball_gjk_shape_3d_hull(
    const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation);
BallGjkShape3D ball_gjk_shape_3d_convex_asset(
    const BallCollisionConvexAsset3D* asset,
    BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation);
BallGjkShape3D ball_gjk_shape_3d_triangle(
    BallCollisionVec3 a_m, BallCollisionVec3 b_m, BallCollisionVec3 c_m);

bool ball_gjk_shape_3d_validate(const BallGjkShape3D* shape);
/* Smallest full local span, in meters. This conservative characteristic
 * length lets pair-owned tolerances follow the smaller contact feature scale. */
bool ball_gjk_shape_3d_characteristic_length_m(
    const BallGjkShape3D* shape,
    double* out_length_m);
bool ball_gjk_shape_support_3d(
    const BallGjkShape3D* shape,
    BallCollisionVec3 world_direction,
    BallCollisionVec3* out_point);
bool ball_gjk_minkowski_support_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    BallCollisionVec3 direction,
    BallCollisionVec3* out_point);
const char* ball_gjk_intersection_kind_3d_name(BallGjkIntersectionKind3D kind);
bool ball_gjk_result_3d_validate(const BallGjkResult3D* result);

bool ball_gjk_intersect_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    int iteration_limit,
    BallGjkResult3D* out_result);

#endif
