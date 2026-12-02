#ifndef BALL_BOUNCE_COLLISION_SHAPES_3D_H
#define BALL_BOUNCE_COLLISION_SHAPES_3D_H

#include <stdbool.h>

typedef struct BallCollisionVec3 {
    double x;
    double y;
    double z;
} BallCollisionVec3;

typedef struct BallCollisionQuat3D {
    double w;
    double x;
    double y;
    double z;
} BallCollisionQuat3D;

typedef enum BallCollisionShapeKind3D {
    BALL_COLLISION_SHAPE_3D_INVALID = 0,
    BALL_COLLISION_SHAPE_3D_SPHERE = 1,
    BALL_COLLISION_SHAPE_3D_BOX = 2,
    BALL_COLLISION_SHAPE_3D_PLANE = 3
} BallCollisionShapeKind3D;

typedef struct BallCollisionAabb3D {
    BallCollisionVec3 min_m;
    BallCollisionVec3 max_m;
} BallCollisionAabb3D;

typedef struct BallCollisionShape3D {
    BallCollisionShapeKind3D kind;
    BallCollisionVec3 offset_m;
    union {
        struct {
            double radius_m;
        } sphere;
        struct {
            BallCollisionVec3 half_extents_m;
        } box;
        struct {
            BallCollisionVec3 normal;
            double offset_m;
        } plane;
    } data;
} BallCollisionShape3D;

BallCollisionVec3 ball_collision_vec3(double x, double y, double z);
BallCollisionQuat3D ball_collision_quat3d_identity(void);

BallCollisionShape3D ball_collision_shape_3d_sphere(double radius_m);
BallCollisionShape3D ball_collision_shape_3d_box(BallCollisionVec3 half_extents_m);
BallCollisionShape3D ball_collision_shape_3d_plane(BallCollisionVec3 normal, double offset_m);

const char* ball_collision_shape_kind_3d_name(BallCollisionShapeKind3D kind);

bool ball_collision_shape_3d_validate(const BallCollisionShape3D* shape);
bool ball_collision_shape_3d_aabb(const BallCollisionShape3D* shape, BallCollisionAabb3D* out_aabb);
bool ball_collision_aabb_3d_validate(const BallCollisionAabb3D* aabb);

#endif
