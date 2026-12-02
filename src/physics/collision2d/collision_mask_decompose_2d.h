#ifndef BALL_BOUNCE_COLLISION_MASK_DECOMPOSE_2D_H
#define BALL_BOUNCE_COLLISION_MASK_DECOMPOSE_2D_H

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_mask_fixture_2d.h"
#include "physics/collision2d/collision_shapes_2d.h"

#include <stdbool.h>
#include <stddef.h>

enum {
    BALL_COLLISION_MASK_DECOMPOSE_MAX_PARTS = 8,
    BALL_COLLISION_MASK_DECOMPOSE_MAX_PART_VERTICES = 8
};

typedef struct BallCollisionMaskDecomposePart2D {
    int vertex_count;
    BallCollisionVec2 vertices[BALL_COLLISION_MASK_DECOMPOSE_MAX_PART_VERTICES];
    double area_m2;
} BallCollisionMaskDecomposePart2D;

typedef struct BallCollisionMaskDecomposition2D {
    const char* fixture_name;
    int source_vertex_count;
    double source_area_m2;
    int part_count;
    BallCollisionMaskDecomposePart2D parts[BALL_COLLISION_MASK_DECOMPOSE_MAX_PARTS];
    double combined_area_m2;
    double coverage;
} BallCollisionMaskDecomposition2D;

bool ball_collision_mask_decompose_fixture(
    const BallCollisionMaskFixture2D* fixture,
    BallCollisionMaskDecomposition2D* out_decomposition);
bool ball_collision_mask_decompose_named(
    const char* fixture_name,
    BallCollisionMaskDecomposition2D* out_decomposition);
bool ball_collision_mask_decomposition_validate(
    const BallCollisionMaskDecomposition2D* decomposition);
bool ball_collision_mask_decomposition_to_compound_shape(
    const BallCollisionMaskDecomposition2D* decomposition,
    BallCollisionCompoundShape2D* out_shape);
bool ball_collision_mask_decomposition_write_summary(
    const BallCollisionMaskDecomposition2D* decomposition,
    char* buffer,
    size_t buffer_size);
bool ball_collision_mask_decomposition_write_curated_summary(
    const char* set_name,
    char* buffer,
    size_t buffer_size);
bool ball_collision_mask_decomposition_write_compound_summary(
    const BallCollisionMaskDecomposition2D* decomposition,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size);
bool ball_collision_mask_decomposition_write_curated_compound_summary(
    const char* set_name,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size);

#endif
