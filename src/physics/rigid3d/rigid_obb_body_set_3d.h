#ifndef BALL_BOUNCE_RIGID_OBB_BODY_SET_3D_H
#define BALL_BOUNCE_RIGID_OBB_BODY_SET_3D_H

#include "physics/rigid3d/rigid_obb_pair_solver_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"

enum { BALL_RIGID3D_OBB_BODY_SET_CAPACITY = 3 };

typedef struct BallRigid3DObbBodySet3D {
    int frame;
    int body_count;
    int solver_passes_per_frame;
    int initial_separated_pairs;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    BallRigid3DRotatingDynamicBoxRuntimeState bodies[BALL_RIGID3D_OBB_BODY_SET_CAPACITY];
    int candidate_pairs;
    int manifold_pairs;
    int response_events;
    int angular_response_events;
    int containment_violations;
    BallRigid3DObbPairSolveResult latest_pair_result;
} BallRigid3DObbBodySet3D;

bool ball_rigid3d_obb_body_set_init_three_box(BallRigid3DObbBodySet3D* out_set);
bool ball_rigid3d_obb_body_set_init_three_box_profile(
    const char* profile_name,
    BallRigid3DObbBodySet3D* out_set);
bool ball_rigid3d_obb_body_set_step(BallRigid3DObbBodySet3D* set);

#endif
