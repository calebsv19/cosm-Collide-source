#ifndef BALL_BOUNCE_COLLISION_POLYTOPE_MANIFOLD_ORACLE_3D_H
#define BALL_BOUNCE_COLLISION_POLYTOPE_MANIFOLD_ORACLE_3D_H

#include <stdbool.h>

#include "physics/collision3d/collision_polytope_sat_oracle_3d.h"

enum {
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES = 24,
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_REDUCED_POINTS = 4
};

typedef enum BallPolytopeManifoldOracleKind3D {
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_INVALID = 0,
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_A,
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_B,
    BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE
} BallPolytopeManifoldOracleKind3D;

typedef struct BallPolytopeManifoldOraclePoint3D {
    BallCollisionVec3 point_m;
    double penetration_depth_m;
} BallPolytopeManifoldOraclePoint3D;

typedef struct BallPolytopeManifoldOracleResult3D {
    BallPolytopeManifoldOracleKind3D kind;
    BallCollisionVec3 normal_from_a_to_b;
    int reference_face_index;
    int incident_face_index;
    int reference_vertex_count;
    int incident_vertex_count;
    int candidate_count;
    BallPolytopeManifoldOraclePoint3D
        candidates[BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES];
    int reduced_point_count;
    BallPolytopeManifoldOraclePoint3D
        reduced_points[BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_REDUCED_POINTS];
    BallCollisionVec3 candidate_centroid_m;
    BallCollisionVec3 reduced_centroid_m;
    double candidate_area_m2;
    double reduced_area_m2;
    int edge_index_a;
    int edge_index_b;
    BallCollisionVec3 edge_witness_a_m;
    BallCollisionVec3 edge_witness_b_m;
} BallPolytopeManifoldOracleResult3D;

const char* ball_polytope_manifold_oracle_kind_3d_name(
    BallPolytopeManifoldOracleKind3D kind);
bool ball_polytope_manifold_oracle_result_3d_validate(
    const BallPolytopeManifoldOracleResult3D* result);

/* Independent diagnostic oracle for polytope contact geometry. Face contacts
 * are projected into a reference-plane basis and clipped in 2D. Edge contacts
 * independently enumerate supporting edge segments. This module is not used
 * by the production collision path. */
bool ball_polytope_manifold_oracle_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    const BallPolytopeSatOracleResult3D* sat,
    BallPolytopeManifoldOracleResult3D* out_result);

#endif
