#ifndef BALL_BOUNCE_RIGID_WORLD_2D_H
#define BALL_BOUNCE_RIGID_WORLD_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid2d/rigid_body_2d.h"

enum {
    BALL_RIGID_WORLD_MAX_BODIES = 16
};

struct WorldState;

typedef struct BallRigidWorld2D {
    int body_count;
    int body_capacity;
    BallRigidBody2D bodies[BALL_RIGID_WORLD_MAX_BODIES];
} BallRigidWorld2D;

bool ball_rigid_world_init(BallRigidWorld2D* world, int body_capacity);
void ball_rigid_world_clear(BallRigidWorld2D* world);
void ball_rigid_world_free(BallRigidWorld2D* world);

bool ball_rigid_world_add_body(BallRigidWorld2D* world, const BallRigidBody2D* body);
bool ball_rigid_world_load_from_world_state(BallRigidWorld2D* world, const struct WorldState* source);
bool ball_rigid_world_validate(const BallRigidWorld2D* world);
bool ball_rigid_world_write_summary(const BallRigidWorld2D* world, char* buffer, size_t buffer_size);

#endif
