#ifndef BALL_BOUNCE_WALL_RESPONSE_BRIDGE_2D_H
#define BALL_BOUNCE_WALL_RESPONSE_BRIDGE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

enum {
    BALL_WALL_RESPONSE_BRIDGE_WALL_BODY_ID_BASE = 1000
};

typedef struct BallWallResponseBridge2D {
    int wall_index;
    BallContactManifold2D manifold;
    BallRigidBody2D circle_body;
    BallRigidBody2D wall_body;
    BallRigidSolverConfig2D solver_config;
} BallWallResponseBridge2D;

bool ball_wall_response_bridge_prepare(
    BallWallResponseBridge2D* out_bridge,
    const BallState* ball,
    int ball_body_id,
    int wall_index,
    double room_width_m,
    double room_height_m,
    double restitution,
    double wall_tangent_damping);

bool ball_wall_response_bridge_write_summary(
    const BallWallResponseBridge2D* bridge,
    char* buffer,
    size_t buffer_size);

#endif
