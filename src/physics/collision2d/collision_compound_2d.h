#ifndef BALL_BOUNCE_COLLISION_COMPOUND_2D_H
#define BALL_BOUNCE_COLLISION_COMPOUND_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_shapes_2d.h"

enum {
    BALL_COLLISION_COMPOUND_MAX_PARTS = 8
};

typedef struct BallCollisionCompoundPart2D {
    BallCollisionShape2D shape;
} BallCollisionCompoundPart2D;

typedef struct BallCollisionCompoundShape2D {
    int part_count;
    BallCollisionCompoundPart2D parts[BALL_COLLISION_COMPOUND_MAX_PARTS];
} BallCollisionCompoundShape2D;

typedef struct BallCollisionCompoundMassProperties2D {
    double density_kg_per_m2;
    double total_area_m2;
    double total_mass_kg;
    BallCollisionVec2 center_of_mass_m;
    double inertia_kg_m2;
    double inverse_mass;
    double inverse_inertia;
    BallCollisionAabb2D local_aabb;
} BallCollisionCompoundMassProperties2D;

BallCollisionCompoundShape2D ball_collision_compound_shape_zero(void);
bool ball_collision_compound_shape_init(
    BallCollisionCompoundShape2D* out_shape,
    const BallCollisionShape2D* parts,
    int part_count);
bool ball_collision_compound_shape_tumbler_fixture(BallCollisionCompoundShape2D* out_shape);

bool ball_collision_compound_shape_validate(const BallCollisionCompoundShape2D* shape);
bool ball_collision_compound_shape_compute_aabb(
    const BallCollisionCompoundShape2D* shape,
    BallCollisionAabb2D* out_aabb);
bool ball_collision_compound_shape_compute_mass_properties(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    BallCollisionCompoundMassProperties2D* out_properties);
bool ball_collision_compound_shape_write_summary(
    const BallCollisionCompoundShape2D* shape,
    char* buffer,
    size_t buffer_size);
bool ball_collision_compound_shape_write_physical_summary(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size);

#endif
