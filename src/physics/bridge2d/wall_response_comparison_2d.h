#ifndef BALL_BOUNCE_WALL_RESPONSE_COMPARISON_2D_H
#define BALL_BOUNCE_WALL_RESPONSE_COMPARISON_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/bridge2d/wall_response_bridge_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

typedef struct BallWallResponseComparison2D {
    int wall_index;
    BallWallResponseBridge2D bridge;
    BallState old_response_ball;
    BallRigidBody2D solver_circle_body;
    BallRigidSolverResult2D solver_result;
} BallWallResponseComparison2D;

bool ball_wall_response_comparison_prepare(
    BallWallResponseComparison2D* out_comparison,
    const BallState* ball,
    int ball_body_id,
    int wall_index,
    double room_width_m,
    double room_height_m,
    double restitution,
    double wall_tangent_damping);

bool ball_wall_response_comparison_write_summary(
    const BallWallResponseComparison2D* comparison,
    char* buffer,
    size_t buffer_size);

#endif
