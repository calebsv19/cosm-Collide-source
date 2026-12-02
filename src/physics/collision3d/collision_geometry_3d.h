#ifndef BALL_BOUNCE_COLLISION_GEOMETRY_3D_H
#define BALL_BOUNCE_COLLISION_GEOMETRY_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_shapes_3d.h"

BallCollisionVec3 ball_collision_geometry_vec3_add(BallCollisionVec3 lhs, BallCollisionVec3 rhs);
BallCollisionVec3 ball_collision_geometry_vec3_sub(BallCollisionVec3 lhs, BallCollisionVec3 rhs);
BallCollisionVec3 ball_collision_geometry_vec3_scale(BallCollisionVec3 value, double scale);
double ball_collision_geometry_vec3_dot(BallCollisionVec3 lhs, BallCollisionVec3 rhs);
BallCollisionVec3 ball_collision_geometry_vec3_cross(BallCollisionVec3 lhs, BallCollisionVec3 rhs);
double ball_collision_geometry_vec3_length(BallCollisionVec3 value);
bool ball_collision_geometry_vec3_normalize(BallCollisionVec3 value, BallCollisionVec3* out_normalized);

bool ball_collision_geometry_vec3_write(BallCollisionVec3 value, char* buffer, size_t buffer_size);

#endif
