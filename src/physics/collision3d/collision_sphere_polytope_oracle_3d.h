#ifndef BALL_BOUNCE_COLLISION_SPHERE_POLYTOPE_ORACLE_3D_H
#define BALL_BOUNCE_COLLISION_SPHERE_POLYTOPE_ORACLE_3D_H

#include "physics/collision3d/collision_gjk_3d.h"

typedef enum BallSpherePolytopeOracleKind3D {
    BALL_SPHERE_POLYTOPE_ORACLE_3D_INVALID = 0,
    BALL_SPHERE_POLYTOPE_ORACLE_3D_SEPARATED,
    BALL_SPHERE_POLYTOPE_ORACLE_3D_TOUCHING,
    BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP
} BallSpherePolytopeOracleKind3D;

typedef enum BallSpherePolytopeOracleFeatureKind3D {
    BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_INVALID = 0,
    BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE,
    BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE,
    BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX
} BallSpherePolytopeOracleFeatureKind3D;

typedef struct BallSpherePolytopeOracleResult3D {
    BallSpherePolytopeOracleKind3D kind;
    bool sphere_is_shape_a;
    bool sphere_center_inside_polytope;
    int polytope_face_count;
    int tested_triangle_count;
    int closest_face_index;
    int closest_triangle_index;
    BallSpherePolytopeOracleFeatureKind3D closest_feature_kind;
    int closest_point_tie_count;
    BallCollisionVec3 normal_from_a_to_b;
    double center_to_surface_distance_m;
    double penetration_depth_m;
    double closest_distance_gap_m;
    BallCollisionVec3 sphere_surface_point_m;
    BallCollisionVec3 closest_polytope_point_m;
} BallSpherePolytopeOracleResult3D;

const char* ball_sphere_polytope_oracle_kind_3d_name(
    BallSpherePolytopeOracleKind3D kind);
const char* ball_sphere_polytope_oracle_feature_kind_3d_name(
    BallSpherePolytopeOracleFeatureKind3D kind);
bool ball_sphere_polytope_oracle_result_3d_validate(
    const BallSpherePolytopeOracleResult3D* result);
bool ball_sphere_polytope_oracle_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    BallSpherePolytopeOracleResult3D* out_result);

#endif
