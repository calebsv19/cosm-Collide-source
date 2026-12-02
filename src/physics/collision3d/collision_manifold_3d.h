#ifndef BALL_BOUNCE_COLLISION_MANIFOLD_3D_H
#define BALL_BOUNCE_COLLISION_MANIFOLD_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_shapes_3d.h"

enum {
    BALL_CONTACT_MAX_POINTS_3D = 4
};

typedef struct BallContactManifold3D {
    int body_a_id;
    int body_b_id;
    BallCollisionShapeKind3D shape_a_kind;
    BallCollisionShapeKind3D shape_b_kind;
    const char* source_kind;
    BallCollisionVec3 normal_from_a_to_b;
    double penetration_depth_m;
    int contact_point_count;
    BallCollisionVec3 contact_points_m[BALL_CONTACT_MAX_POINTS_3D];
} BallContactManifold3D;

BallContactManifold3D ball_contact_manifold_3d_zero(void);

bool ball_contact_manifold_3d_init(
    BallContactManifold3D* out_manifold,
    int body_a_id,
    int body_b_id,
    BallCollisionShapeKind3D shape_a_kind,
    BallCollisionShapeKind3D shape_b_kind,
    const char* source_kind,
    BallCollisionVec3 normal_from_a_to_b,
    double penetration_depth_m,
    const BallCollisionVec3* contact_points_m,
    int contact_point_count);

bool ball_contact_manifold_3d_validate(const BallContactManifold3D* manifold);
bool ball_contact_manifold_3d_write_summary(
    const BallContactManifold3D* manifold,
    char* buffer,
    size_t buffer_size);

#endif
