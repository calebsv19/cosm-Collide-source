#ifndef BALL_BOUNCE_COLLISION_POLYTOPE_SAT_ORACLE_3D_H
#define BALL_BOUNCE_COLLISION_POLYTOPE_SAT_ORACLE_3D_H

#include "physics/collision3d/collision_gjk_3d.h"

enum {
    BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS = 64,
    BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES =
        2 * BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES +
        BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS *
        BALL_POLYTOPE_SAT_ORACLE_3D_MAX_EDGE_DIRECTIONS
};

typedef enum BallPolytopeSatOracleKind3D {
    BALL_POLYTOPE_SAT_ORACLE_3D_INVALID = 0,
    BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED,
    BALL_POLYTOPE_SAT_ORACLE_3D_TOUCHING,
    BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP
} BallPolytopeSatOracleKind3D;

typedef enum BallPolytopeSatOracleAxisKind3D {
    BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_INVALID = 0,
    BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A,
    BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_B,
    BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE
} BallPolytopeSatOracleAxisKind3D;

typedef struct BallPolytopeSatOracleResult3D {
    BallPolytopeSatOracleKind3D kind;
    int vertex_count_a;
    int vertex_count_b;
    int face_axis_count;
    int edge_direction_count_a;
    int edge_direction_count_b;
    int edge_cross_axis_count;
    int tested_axis_count;
    BallPolytopeSatOracleAxisKind3D limiting_axis_kind;
    int limiting_axis_index_a;
    int limiting_axis_index_b;
    int limiting_axis_tie_count;
    BallCollisionVec3 normal_from_a_to_b;
    double penetration_depth_m;
    double limiting_axis_gap_m;
    BallCollisionVec3 support_a_m;
    BallCollisionVec3 support_b_m;
} BallPolytopeSatOracleResult3D;

const char* ball_polytope_sat_oracle_kind_3d_name(
    BallPolytopeSatOracleKind3D kind);
const char* ball_polytope_sat_oracle_axis_kind_3d_name(
    BallPolytopeSatOracleAxisKind3D kind);
bool ball_polytope_sat_oracle_result_3d_validate(
    const BallPolytopeSatOracleResult3D* result);
bool ball_polytope_sat_oracle_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    BallPolytopeSatOracleResult3D* out_result);

#endif
