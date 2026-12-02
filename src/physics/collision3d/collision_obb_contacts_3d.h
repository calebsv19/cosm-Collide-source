#ifndef BALL_BOUNCE_COLLISION_OBB_CONTACTS_3D_H
#define BALL_BOUNCE_COLLISION_OBB_CONTACTS_3D_H

#include "physics/collision3d/collision_manifold_3d.h"

typedef enum BallOrientedBoxContactFeature3D {
    BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_INVALID = 0,
    BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_A = 1,
    BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_B = 2,
    BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_EDGE_EDGE = 3
} BallOrientedBoxContactFeature3D;

typedef struct BallOrientedBoxContactResult3D {
    BallContactManifold3D manifold;
    BallOrientedBoxContactFeature3D feature;
    int tested_axis_count;
} BallOrientedBoxContactResult3D;

const char* ball_oriented_box_contact_feature_3d_name(BallOrientedBoxContactFeature3D feature);

/* Returns -1 for invalid input, 0 for separated boxes, and 1 for a manifold. */
int ball_contact_oriented_box_box_3d(
    int body_a_id,
    const BallCollisionShape3D* shape_a,
    BallCollisionVec3 center_a_m,
    BallCollisionQuat3D orientation_a,
    int body_b_id,
    const BallCollisionShape3D* shape_b,
    BallCollisionVec3 center_b_m,
    BallCollisionQuat3D orientation_b,
    BallOrientedBoxContactResult3D* out_result);

#endif
