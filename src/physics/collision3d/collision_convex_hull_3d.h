#ifndef BALL_BOUNCE_COLLISION_CONVEX_HULL_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_HULL_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_shapes_3d.h"

enum {
    BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES = 16,
    BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES = 16,
    BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES = 8
};

typedef struct BallCollisionConvexHullFace3D {
    int vertex_count;
    int vertex_indices[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES];
    BallCollisionVec3 outward_normal;
} BallCollisionConvexHullFace3D;

typedef struct BallCollisionConvexHull3D {
    const char* name;
    int vertex_count;
    BallCollisionVec3 local_vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    int face_count;
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    BallCollisionVec3 local_centroid_m;
    BallCollisionAabb3D local_aabb;
} BallCollisionConvexHull3D;

typedef struct BallCollisionConvexHullSupport3D {
    int vertex_index;
    BallCollisionVec3 local_point_m;
    double projection_m;
} BallCollisionConvexHullSupport3D;

BallCollisionConvexHull3D ball_collision_convex_hull_3d_zero(void);

bool ball_collision_convex_hull_3d_init(
    BallCollisionConvexHull3D* out_hull,
    const char* name,
    const BallCollisionVec3* local_vertices,
    int vertex_count,
    const BallCollisionConvexHullFace3D* faces,
    int face_count);

bool ball_collision_convex_hull_3d_wedge_fixture(BallCollisionConvexHull3D* out_hull);
bool ball_collision_convex_hull_3d_beveled_box_fixture(BallCollisionConvexHull3D* out_hull);

bool ball_collision_convex_hull_3d_validate(const BallCollisionConvexHull3D* hull);
bool ball_collision_convex_hull_3d_support(
    const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 local_direction,
    BallCollisionConvexHullSupport3D* out_support);
bool ball_collision_convex_hull_3d_write_summary(
    const BallCollisionConvexHull3D* hull,
    char* buffer,
    size_t buffer_size);

#endif
