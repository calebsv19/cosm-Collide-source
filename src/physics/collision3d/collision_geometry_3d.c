#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>

BallCollisionVec3 ball_collision_geometry_vec3_add(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z);
}

BallCollisionVec3 ball_collision_geometry_vec3_sub(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z);
}

BallCollisionVec3 ball_collision_geometry_vec3_scale(BallCollisionVec3 value, double scale) {
    return ball_collision_vec3(value.x * scale, value.y * scale, value.z * scale);
}

double ball_collision_geometry_vec3_dot(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}

BallCollisionVec3 ball_collision_geometry_vec3_cross(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(
        lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.z * rhs.x - lhs.x * rhs.z,
        lhs.x * rhs.y - lhs.y * rhs.x);
}

double ball_collision_geometry_vec3_length(BallCollisionVec3 value) {
    return sqrt(ball_collision_geometry_vec3_dot(value, value));
}

bool ball_collision_geometry_vec3_normalize(BallCollisionVec3 value, BallCollisionVec3* out_normalized) {
    if (out_normalized == NULL) {
        return false;
    }
    const double length = ball_collision_geometry_vec3_length(value);
    if (!isfinite(length) || length <= 0.0) {
        return false;
    }
    *out_normalized = ball_collision_geometry_vec3_scale(value, 1.0 / length);
    return true;
}

bool ball_collision_geometry_vec3_write(BallCollisionVec3 value, char* buffer, size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(buffer, buffer_size, "(%.3f,%.3f,%.3f)", value.x, value.y, value.z);
    return written >= 0 && (size_t)written < buffer_size;
}
