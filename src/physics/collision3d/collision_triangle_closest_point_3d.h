#ifndef BALL_COLLISION_TRIANGLE_CLOSEST_POINT_3D_H
#define BALL_COLLISION_TRIANGLE_CLOSEST_POINT_3D_H

#include "physics/collision3d/collision_geometry_3d.h"

/* The caller supplies a finite, nondegenerate triangle. */
static inline BallCollisionVec3
ball_collision_triangle_closest_point_3d(BallCollisionVec3 p,
                                          BallCollisionVec3 a,
                                          BallCollisionVec3 b,
                                          BallCollisionVec3 c) {
  const BallCollisionVec3 ab = ball_collision_geometry_vec3_sub(b, a);
  const BallCollisionVec3 ac = ball_collision_geometry_vec3_sub(c, a);
  const BallCollisionVec3 ap = ball_collision_geometry_vec3_sub(p, a);
  const double d1 = ball_collision_geometry_vec3_dot(ab, ap);
  const double d2 = ball_collision_geometry_vec3_dot(ac, ap);
  if (d1 <= 0 && d2 <= 0)
    return a;
  const BallCollisionVec3 bp = ball_collision_geometry_vec3_sub(p, b);
  const double d3 = ball_collision_geometry_vec3_dot(ab, bp);
  const double d4 = ball_collision_geometry_vec3_dot(ac, bp);
  if (d3 >= 0 && d4 <= d3)
    return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0)
    return ball_collision_geometry_vec3_add(
        a, ball_collision_geometry_vec3_scale(ab, d1 / (d1 - d3)));
  const BallCollisionVec3 cp = ball_collision_geometry_vec3_sub(p, c);
  const double d5 = ball_collision_geometry_vec3_dot(ab, cp);
  const double d6 = ball_collision_geometry_vec3_dot(ac, cp);
  if (d6 >= 0 && d5 <= d6)
    return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0)
    return ball_collision_geometry_vec3_add(
        a, ball_collision_geometry_vec3_scale(ac, d2 / (d2 - d6)));
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const BallCollisionVec3 bc = ball_collision_geometry_vec3_sub(c, b);
    return ball_collision_geometry_vec3_add(
        b, ball_collision_geometry_vec3_scale(
               bc, (d4 - d3) / ((d4 - d3) + (d5 - d6))));
  }
  const double inverse = 1.0 / (va + vb + vc);
  return ball_collision_geometry_vec3_add(
      a, ball_collision_geometry_vec3_add(
             ball_collision_geometry_vec3_scale(ab, vb * inverse),
             ball_collision_geometry_vec3_scale(ac, vc * inverse)));
}

#endif
