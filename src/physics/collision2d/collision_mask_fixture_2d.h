#ifndef BALL_BOUNCE_COLLISION_MASK_FIXTURE_2D_H
#define BALL_BOUNCE_COLLISION_MASK_FIXTURE_2D_H

#include "physics/collision2d/collision_shapes_2d.h"

#include <stdbool.h>
#include <stddef.h>

enum {
    BALL_COLLISION_MASK_FIXTURE_MAX_WIDTH = 16,
    BALL_COLLISION_MASK_FIXTURE_MAX_HEIGHT = 16,
    BALL_COLLISION_MASK_FIXTURE_MAX_OUTLINE_VERTICES = 16
};

typedef struct BallCollisionMaskFixture2D {
    const char* name;
    int width_cells;
    int height_cells;
    double cell_size_m;
    BallCollisionVec2 local_origin_m;
    char cells[BALL_COLLISION_MASK_FIXTURE_MAX_HEIGHT][BALL_COLLISION_MASK_FIXTURE_MAX_WIDTH + 1];
    int outline_vertex_count;
    bool outline_closed;
    BallCollisionVec2 outline_vertices[BALL_COLLISION_MASK_FIXTURE_MAX_OUTLINE_VERTICES];
} BallCollisionMaskFixture2D;

bool ball_collision_mask_fixture_init(
    BallCollisionMaskFixture2D* out_fixture,
    const char* name,
    int width_cells,
    int height_cells,
    double cell_size_m,
    BallCollisionVec2 local_origin_m,
    const char* const* rows,
    const BallCollisionVec2* outline_vertices,
    int outline_vertex_count,
    bool outline_closed);
bool ball_collision_mask_fixture_mask_notch_v1(BallCollisionMaskFixture2D* out_fixture);
bool ball_collision_mask_fixture_mask_stair_v1(BallCollisionMaskFixture2D* out_fixture);
bool ball_collision_mask_fixture_mask_t_v1(BallCollisionMaskFixture2D* out_fixture);
bool ball_collision_mask_fixture_named(const char* name, BallCollisionMaskFixture2D* out_fixture);
int ball_collision_mask_fixture_curated_count(void);
const char* ball_collision_mask_fixture_curated_name(int index);

bool ball_collision_mask_fixture_validate(const BallCollisionMaskFixture2D* fixture);
int ball_collision_mask_fixture_filled_cell_count(const BallCollisionMaskFixture2D* fixture);
int ball_collision_mask_fixture_empty_cell_count(const BallCollisionMaskFixture2D* fixture);
bool ball_collision_mask_fixture_outline_aabb(
    const BallCollisionMaskFixture2D* fixture,
    BallCollisionAabb2D* out_aabb);
bool ball_collision_mask_fixture_write_fixture_summary(
    const BallCollisionMaskFixture2D* fixture,
    char* buffer,
    size_t buffer_size);
bool ball_collision_mask_fixture_write_outline_summary(
    const BallCollisionMaskFixture2D* fixture,
    char* buffer,
    size_t buffer_size);
bool ball_collision_mask_fixture_write_curated_summary(
    const char* set_name,
    char* buffer,
    size_t buffer_size);

#endif
