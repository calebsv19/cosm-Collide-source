#ifndef BALL_BOUNCE_RIGID_CONTACT_PERSISTENCE_3D_H
#define BALL_BOUNCE_RIGID_CONTACT_PERSISTENCE_3D_H

#include <stdbool.h>

#include "physics/collision3d/collision_shapes_3d.h"

typedef struct BallRigid3DContactPersistence {
    bool active;
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 normal_from_a_to_b;
    int consecutive_frames;
    int reused_normal_frames;
} BallRigid3DContactPersistence;

/* Keeps an aligned pair normal stable during one uninterrupted contact run.
 * The caller owns all contact generation and clears cache on separation. */
bool ball_rigid3d_contact_persistence_select_normal(
    BallRigid3DContactPersistence* cache, int body_a_id, int body_b_id,
    BallCollisionVec3 generated_normal_from_a_to_b, double minimum_alignment,
    BallCollisionVec3* out_normal, bool* out_reused);
void ball_rigid3d_contact_persistence_clear(BallRigid3DContactPersistence* cache);

#endif
