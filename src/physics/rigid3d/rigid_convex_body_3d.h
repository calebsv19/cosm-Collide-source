#ifndef BALL_BOUNCE_RIGID_CONVEX_BODY_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_BODY_3D_H

#include "physics/collision3d/collision_gjk_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"

/* App-local bridge: physics state is centered on the validated hull centroid;
 * support mapping remains the hull's actual vertices, never the body proxy. */
typedef struct BallRigid3DConvexBody {
    BallRigidBody3D body;
    const BallCollisionConvexHull3D* hull;
} BallRigid3DConvexBody;

bool ball_rigid3d_convex_body_init_dynamic(
    BallRigid3DConvexBody* out_body, int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 center_of_mass_m, BallCollisionVec3 velocity_mps, double mass_kg,
    BallRigidBodyMaterial3D material);
bool ball_rigid3d_convex_body_init_static(
    BallRigid3DConvexBody* out_body, int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 center_of_mass_m, BallCollisionQuat3D orientation, BallRigidBodyMaterial3D material);
bool ball_rigid3d_convex_body_validate(const BallRigid3DConvexBody* body);
bool ball_rigid3d_body_gjk_shape(
    const BallRigidBody3D* body,
    const BallCollisionConvexHull3D* optional_hull,
    BallGjkShape3D* out_shape);
bool ball_rigid3d_convex_body_gjk_shape(const BallRigid3DConvexBody* body, BallGjkShape3D* out_shape);

#endif
