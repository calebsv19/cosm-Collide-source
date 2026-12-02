#ifndef BALL_BOUNCE_RIGID_MULTI_BOX_ORIENTED_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_MULTI_BOX_ORIENTED_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_obb_body_set_3d.h"

typedef struct BallRigid3DMultiBoxOrientedRuntimeSummary {
    const char* profile_name;
    const char* coordinate_system;
    int frames;
    int body_count;
    int solver_passes_per_frame;
    int candidate_pairs;
    int manifold_pairs;
    int response_events;
    int angular_response_events;
    int containment_violations;
    int final_inside_bounds;
    BallRigid3DObbPairSolveResult latest_pair_result;
    BallRigidBody3D final_bodies[BALL_RIGID3D_OBB_BODY_SET_CAPACITY];
} BallRigid3DMultiBoxOrientedRuntimeSummary;

bool ball_rigid3d_multi_box_oriented_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMultiBoxOrientedRuntimeSummary* out_summary);
bool ball_rigid3d_multi_box_oriented_runtime_summary_write(
    const BallRigid3DMultiBoxOrientedRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
