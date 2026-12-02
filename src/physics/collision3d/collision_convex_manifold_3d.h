#ifndef BALL_BOUNCE_COLLISION_CONVEX_MANIFOLD_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_MANIFOLD_3D_H

#include <stdbool.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"

enum { BALL_CONVEX_MANIFOLD_3D_MAX_POINTS = 4 };

typedef enum BallConvexManifoldFeatureKind3D {
    BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID = 0,
    BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A = 1,
    BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B = 2,
    BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE = 3,
    BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK = 4
} BallConvexManifoldFeatureKind3D;

typedef struct BallConvexManifoldPoint3D {
    BallCollisionVec3 point_m;
    double penetration_depth_m;
    unsigned int feature_id;
} BallConvexManifoldPoint3D;

typedef struct BallConvexSupportManifold3D {
    int point_count;
    BallCollisionVec3 normal_from_a_to_b;
    BallConvexManifoldFeatureKind3D feature_kind;
    int reference_face_index;
    int incident_face_index;
    BallConvexManifoldPoint3D points[BALL_CONVEX_MANIFOLD_3D_MAX_POINTS];
    /* Compatibility mirror for the existing point-solver call sites. */
    BallCollisionVec3 points_m[BALL_CONVEX_MANIFOLD_3D_MAX_POINTS];
} BallConvexSupportManifold3D;

const char* ball_convex_manifold_feature_kind_3d_name(BallConvexManifoldFeatureKind3D kind);
bool ball_convex_manifold_3d_validate(const BallConvexSupportManifold3D* manifold);

/* Builds a bounded feature manifold. Face contacts clip the incident face
 * against the reference face side planes; edge contacts use closest points on
 * the selected edge pair; curved/degenerate cases retain one support point. */
bool ball_convex_support_manifold_3d(
    const BallGjkShape3D* shape_a, const BallGjkShape3D* shape_b,
    const BallConvexPenetrationResult3D* penetration,
    BallConvexSupportManifold3D* out_manifold);

/* Geometry-only clip of opposing, coplanar support faces. Requires a positive
 * area patch; never substitutes an edge or support-point fallback. */
bool ball_convex_face_contact_patch_3d(const BallGjkShape3D* a,
    const BallGjkShape3D* b,BallCollisionVec3 normal_from_a_to_b,
    BallConvexSupportManifold3D* out_manifold);

#endif
