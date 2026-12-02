#ifndef BALL_COLLISION_SOURCE_GEOMETRY_ORACLE_3D_H
#define BALL_COLLISION_SOURCE_GEOMETRY_ORACLE_3D_H
#include "physics/collision3d/collision_static_mesh_bvh_3d.h"
/* Read-only oracle, conditional on an embedded oriented closed source boundary.
 * Topology validation alone does NOT certify absence of self intersections.
 * Nodes and triangles consume the same caller-owned finite work budget. */
typedef struct BallSourceGeometryBudget3D {
    size_t remaining, used;
    int failure; /* 0 none, 1 work, 2 ambiguous rays, 3 invalid oriented winding */
    int failure_oracle; /* caller label: 0 source, n+1 proxy child n */
    int observed_winding;
    BallCollisionVec3 failure_point_m;
} BallSourceGeometryBudget3D;
typedef struct BallSourceGeometryOracle3D {
    BallCollisionStaticMesh3D bvh;
    double numeric_margin_m;
    int debug_id;
    BallCollisionAabb3D kernel_box;
    BallCollisionVec3 kernel_center;
    double kernel_radius_m, kernel_scale;
    bool kernel_box_valid, kernel_ball_valid, kernel_hull_valid;
    bool convex; /* Independently checked support planes, only for bounded small meshes. */
} BallSourceGeometryOracle3D;
typedef struct BallSourceGeometryPoint3D {
    double signed_distance_m; /* negative inside; zero within numeric margin */
    BallCollisionVec3 closest_point_m;
    size_t closest_triangle;
    bool inside;
} BallSourceGeometryPoint3D;
bool ball_source_geometry_oracle_3d_build(const BallCollisionMeshSource3D *source,
    double numeric_margin_m, BallSourceGeometryOracle3D *out);
void ball_source_geometry_oracle_3d_free(BallSourceGeometryOracle3D *oracle);
bool ball_source_geometry_oracle_3d_point(const BallSourceGeometryOracle3D *oracle,
    BallCollisionVec3 point, BallSourceGeometryBudget3D *budget,
    BallSourceGeometryPoint3D *out);
/* min child signed distance is a conservative 1-Lipschitz upper field for a
 * union, and is exact outside the union. It is NOT its internal boundary SDF. */
bool ball_source_geometry_oracle_3d_union(const BallSourceGeometryOracle3D *children,
    size_t count, BallCollisionVec3 point, BallSourceGeometryBudget3D *budget,
    double *out_signed_upper_m);
/* Sufficient inclusion of a convex query cell in the verified source kernel.
 * The source remains conditional on an embedded oriented closed boundary.
 * False containment is not a query failure. */
bool ball_source_geometry_oracle_3d_contains(const BallSourceGeometryOracle3D *oracle,
    const BallCollisionVec3 *points,size_t count,BallSourceGeometryBudget3D *budget,bool *out);
/* A convex hull of the input points is covered through witnesses in one
 * verified convex source kernel; this is stronger than sampled distances. */
bool ball_source_geometry_oracle_3d_convex_covers(const BallSourceGeometryOracle3D *oracle,
    const BallCollisionVec3 *points,size_t count,double tolerance_m,
    BallSourceGeometryBudget3D *budget,bool *out);
bool ball_source_geometry_oracle_3d_triangle_covers(const BallSourceGeometryOracle3D *oracle,
    size_t triangle,const BallCollisionVec3 points[3],double tolerance_m,
    BallSourceGeometryBudget3D *budget,bool *out);
bool ball_source_geometry_oracle_3d_boundary_in_open_box(const BallSourceGeometryOracle3D *oracle,
    BallCollisionAabb3D bounds,BallSourceGeometryBudget3D *budget,bool *out);
#endif
