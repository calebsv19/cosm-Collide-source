#ifndef BALL_COLLISION_SOURCE_CAPACITY_3D_H
#define BALL_COLLISION_SOURCE_CAPACITY_3D_H
/* Bounded high-detail source intake. These allocation limits do not change
 * geometry tolerances, partition capacity or certificate work/cell budgets. */
enum {
  BALL_COLLISION_SOURCE_PROFILE_MAX_VERTICES = 131072,
  BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES = 262144
};
#define BALL_COLLISION_SOURCE_PROFILE_MAX_BYTES (64u * 1024u * 1024u)
#endif
