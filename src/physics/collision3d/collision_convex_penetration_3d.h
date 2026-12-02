#ifndef BALL_BOUNCE_COLLISION_CONVEX_PENETRATION_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_PENETRATION_3D_H

#include "physics/collision3d/collision_gjk_3d.h"

typedef enum BallConvexPenetrationKind3D {
    BALL_CONVEX_PENETRATION_3D_INVALID = 0,
    BALL_CONVEX_PENETRATION_3D_SEPARATED = 1,
    BALL_CONVEX_PENETRATION_3D_TOUCHING = 2,
    BALL_CONVEX_PENETRATION_3D_OVERLAP = 3,
    BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT = 4
} BallConvexPenetrationKind3D;

enum { BALL_CONVEX_PENETRATION_3D_COMPLETE_AXIS_LIMIT = 150000 };

typedef struct BallConvexPenetrationResult3D {
    BallConvexPenetrationKind3D kind;
    BallGjkIntersectionKind3D gjk_kind;
    int gjk_iterations;
    int gjk_simplex_count;
    bool gjk_analytic_recovery_used;
    int tested_direction_count;
    /* Full compact-polytope SAT is authoritative; GJK remains diagnostic. */
    bool polytope_sat_used;
    BallCollisionVec3 normal_from_a_to_b;
    double penetration_depth_m;
    BallCollisionVec3 support_a_m;
    BallCollisionVec3 support_b_m;
    BallCollisionVec3 solver_point_m;
} BallConvexPenetrationResult3D;

const char* ball_convex_penetration_kind_3d_name(BallConvexPenetrationKind3D kind);
bool ball_convex_penetration_result_3d_validate(
    const BallConvexPenetrationResult3D* result);
bool ball_convex_penetration_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    int direction_limit,
    BallConvexPenetrationResult3D* out_result);

typedef struct BallConvexTriangleContact3D {
    bool hit;
    BallCollisionVec3 normal_from_solid_to_triangle;
    BallCollisionVec3 point_on_triangle_m;
    double penetration_depth_m;
} BallConvexTriangleContact3D;

/* Finite-triangle contact for compact convex polytopes. A successful query
 * with hit=false has a separating axis. */
bool ball_convex_triangle_contact_3d(const BallGjkShape3D* solid,
    const BallGjkShape3D* triangle, BallConvexTriangleContact3D* out);

#endif
