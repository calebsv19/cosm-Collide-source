#ifndef BALL_BOUNCE_COLLISION_MANIFOLD_2D_H
#define BALL_BOUNCE_COLLISION_MANIFOLD_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_shapes_2d.h"

enum {
    BALL_CONTACT_MAX_POINTS_2D = 2
};

typedef struct BallContactManifold2D {
    int body_a_id;
    int body_b_id;
    BallCollisionShapeKind2D shape_a_kind;
    BallCollisionShapeKind2D shape_b_kind;
    BallCollisionVec2 normal_from_a_to_b;
    double penetration_depth_m;
    int contact_point_count;
    BallCollisionVec2 contact_points_m[BALL_CONTACT_MAX_POINTS_2D];
} BallContactManifold2D;

BallContactManifold2D ball_contact_manifold_zero(void);

bool ball_contact_manifold_init(
    BallContactManifold2D* out_manifold,
    int body_a_id,
    int body_b_id,
    BallCollisionShapeKind2D shape_a_kind,
    BallCollisionShapeKind2D shape_b_kind,
    BallCollisionVec2 normal_from_a_to_b,
    double penetration_depth_m,
    const BallCollisionVec2* contact_points_m,
    int contact_point_count);

bool ball_contact_manifold_validate(const BallContactManifold2D* manifold);
bool ball_contact_manifold_write_summary(const BallContactManifold2D* manifold, char* buffer, size_t buffer_size);

#endif
