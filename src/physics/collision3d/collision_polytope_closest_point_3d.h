#ifndef BALL_BOUNCE_COLLISION_POLYTOPE_CLOSEST_POINT_3D_H
#define BALL_BOUNCE_COLLISION_POLYTOPE_CLOSEST_POINT_3D_H

#include "physics/collision3d/collision_gjk_3d.h"

typedef enum BallPolytopeClosestFeatureKind3D {
    BALL_POLYTOPE_CLOSEST_FEATURE_3D_INVALID = 0,
    BALL_POLYTOPE_CLOSEST_FEATURE_3D_FACE,
    BALL_POLYTOPE_CLOSEST_FEATURE_3D_EDGE,
    BALL_POLYTOPE_CLOSEST_FEATURE_3D_VERTEX
} BallPolytopeClosestFeatureKind3D;

typedef struct BallPolytopeClosestPointResult3D {
    bool point_inside_polytope;
    int face_count;
    int tested_triangle_count;
    int closest_face_index;
    int closest_triangle_index;
    BallPolytopeClosestFeatureKind3D feature_kind;
    BallCollisionVec3 closest_point_m;
    BallCollisionVec3 closest_face_outward_normal;
    BallCollisionVec3 direction_from_point_to_surface;
    double distance_m;
} BallPolytopeClosestPointResult3D;

bool ball_polytope_closest_point_result_3d_validate(
    const BallPolytopeClosestPointResult3D* result);
bool ball_polytope_closest_point_3d(
    const BallGjkShape3D* polytope,
    BallCollisionVec3 point_m,
    BallPolytopeClosestPointResult3D* out_result);

#endif
