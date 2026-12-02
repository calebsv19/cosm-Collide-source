#include "physics/bridge2d/wall_response_comparison_2d.h"

#include <math.h>
#include <stdio.h>

static bool ball_wall_response_comparison_apply_old_wall(
    BallState* ball,
    int wall_index,
    double room_width_m,
    double room_height_m,
    double restitution,
    double wall_tangent_damping) {
    if (ball == NULL ||
        wall_index < 0 ||
        wall_index >= BALL_ROOM_WALL_COUNT ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0 ||
        !isfinite(restitution) ||
        restitution < 0.0 ||
        !isfinite(wall_tangent_damping) ||
        wall_tangent_damping < 0.0 ||
        wall_tangent_damping > 1.0 ||
        !isfinite(ball->radius_m) ||
        ball->radius_m <= 0.0) {
        return false;
    }

    switch (wall_index) {
        case BALL_ROOM_WALL_LEFT:
            ball->position_x_m = ball->radius_m;
            ball->velocity_x_mps = -ball->velocity_x_mps * restitution;
            ball->velocity_y_mps = ball->velocity_y_mps * wall_tangent_damping;
            return true;
        case BALL_ROOM_WALL_RIGHT:
            ball->position_x_m = room_width_m - ball->radius_m;
            ball->velocity_x_mps = -ball->velocity_x_mps * restitution;
            ball->velocity_y_mps = ball->velocity_y_mps * wall_tangent_damping;
            return true;
        case BALL_ROOM_WALL_FLOOR:
            ball->position_y_m = ball->radius_m;
            ball->velocity_y_mps = -ball->velocity_y_mps * restitution;
            ball->velocity_x_mps = ball->velocity_x_mps * wall_tangent_damping;
            return true;
        case BALL_ROOM_WALL_CEILING:
            ball->position_y_m = room_height_m - ball->radius_m;
            ball->velocity_y_mps = -ball->velocity_y_mps * restitution;
            ball->velocity_x_mps = ball->velocity_x_mps * wall_tangent_damping;
            return true;
        default:
            return false;
    }
}

static double ball_wall_response_comparison_clean_zero(double value) {
    return fabs(value) < 0.0005 ? 0.0 : value;
}

bool ball_wall_response_comparison_prepare(
    BallWallResponseComparison2D* out_comparison,
    const BallState* ball,
    int ball_body_id,
    int wall_index,
    double room_width_m,
    double room_height_m,
    double restitution,
    double wall_tangent_damping) {
    if (out_comparison == NULL || ball == NULL) {
        return false;
    }

    BallWallResponseBridge2D bridge = {0};
    if (!ball_wall_response_bridge_prepare(
            &bridge,
            ball,
            ball_body_id,
            wall_index,
            room_width_m,
            room_height_m,
            restitution,
            wall_tangent_damping)) {
        return false;
    }

    BallState old_response_ball = *ball;
    if (!ball_wall_response_comparison_apply_old_wall(
            &old_response_ball,
            wall_index,
            room_width_m,
            room_height_m,
            restitution,
            wall_tangent_damping)) {
        return false;
    }

    BallRigidBody2D solver_circle_body = bridge.circle_body;
    BallRigidBody2D solver_wall_body = bridge.wall_body;
    BallRigidSolverResult2D solver_result = {0};
    if (!ball_rigid_solver_apply_contact(
            &solver_circle_body,
            &solver_wall_body,
            &bridge.manifold,
            bridge.solver_config,
            &solver_result)) {
        return false;
    }

    BallWallResponseComparison2D comparison = {0};
    comparison.wall_index = wall_index;
    comparison.bridge = bridge;
    comparison.old_response_ball = old_response_ball;
    comparison.solver_circle_body = solver_circle_body;
    comparison.solver_result = solver_result;

    *out_comparison = comparison;
    return true;
}

bool ball_wall_response_comparison_write_summary(
    const BallWallResponseComparison2D* comparison,
    char* buffer,
    size_t buffer_size) {
    if (comparison == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        comparison->wall_index < 0 ||
        comparison->wall_index >= BALL_ROOM_WALL_COUNT ||
        !ball_rigid_body_validate(&comparison->solver_circle_body) ||
        !isfinite(comparison->old_response_ball.position_x_m) ||
        !isfinite(comparison->old_response_ball.position_y_m) ||
        !isfinite(comparison->old_response_ball.velocity_x_mps) ||
        !isfinite(comparison->old_response_ball.velocity_y_mps)) {
        return false;
    }

    const double delta_pos_x_m = ball_wall_response_comparison_clean_zero(
        comparison->solver_circle_body.position_m.x - comparison->old_response_ball.position_x_m);
    const double delta_pos_y_m = ball_wall_response_comparison_clean_zero(
        comparison->solver_circle_body.position_m.y - comparison->old_response_ball.position_y_m);
    const double delta_vel_x_mps = ball_wall_response_comparison_clean_zero(
        comparison->solver_circle_body.velocity_mps.x - comparison->old_response_ball.velocity_x_mps);
    const double delta_vel_y_mps = ball_wall_response_comparison_clean_zero(
        comparison->solver_circle_body.velocity_mps.y - comparison->old_response_ball.velocity_y_mps);

    const int written = snprintf(
        buffer,
        buffer_size,
        "wall_compare wall=%d old_pos=(%.3f,%.3f)m old_vel=(%.3f,%.3f)m/s solver_pos=(%.3f,%.3f)m solver_vel=(%.3f,%.3f)m/s delta_pos=(%.3f,%.3f)m delta_vel=(%.3f,%.3f)m/s impulse=%.3fkg_mps correction_depth=%.3fm mutates_runtime=0",
        comparison->wall_index,
        comparison->old_response_ball.position_x_m,
        comparison->old_response_ball.position_y_m,
        comparison->old_response_ball.velocity_x_mps,
        comparison->old_response_ball.velocity_y_mps,
        comparison->solver_circle_body.position_m.x,
        comparison->solver_circle_body.position_m.y,
        comparison->solver_circle_body.velocity_mps.x,
        comparison->solver_circle_body.velocity_mps.y,
        delta_pos_x_m,
        delta_pos_y_m,
        delta_vel_x_mps,
        delta_vel_y_mps,
        comparison->solver_result.normal_impulse_kg_mps,
        comparison->solver_result.correction_depth_m);

    return written >= 0 && (size_t)written < buffer_size;
}
