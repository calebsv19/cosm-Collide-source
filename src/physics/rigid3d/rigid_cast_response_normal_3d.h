#ifndef BALL_RIGID_CAST_RESPONSE_NORMAL_3D_H
#define BALL_RIGID_CAST_RESPONSE_NORMAL_3D_H
#include "physics/collision3d/collision_gjk_3d.h"
/* Certifies a unique pair of opposing convex support faces near contact.
 * False is unresolved, never permission to use a distance-witness normal. */
bool ball_rigid_cast_response_normal_3d(const BallGjkShape3D *a,
    const BallGjkShape3D *b,double contact_margin_m,
    BallCollisionVec3 *out_normal,double *out_support_gap_m);
#endif
