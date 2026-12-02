#ifndef BALL_RIGID_COMPOUND_BODY_VALIDATED_3D_H
#define BALL_RIGID_COMPOUND_BODY_VALIDATED_3D_H
#include "physics/rigid3d/rigid_compound_body_3d.h"
/* Internal read-only query helper. Caller MUST have validated this full body
 * immediately before the query. Neither its body state nor referenced geometry
 * may change until all child lookups finish. Child shape validation remains
 * active. External callers use ball_rigid3d_compound_body_child_shape instead. */
bool ball_rigid3d_compound_body_child_shape_after_validation(
    const BallRigid3DCompoundBody *body, size_t child_index, BallGjkShape3D *out);
#endif
