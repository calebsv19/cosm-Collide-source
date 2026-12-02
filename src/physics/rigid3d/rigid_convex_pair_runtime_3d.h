#ifndef BALL_BOUNCE_RIGID_CONVEX_PAIR_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_PAIR_RUNTIME_3D_H

#include <stddef.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

typedef struct BallRigid3DConvexPairRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallRigid3DConvexBody body_a;
    BallRigid3DConvexBody body_b;
    int contact_frames;
    int response_events;
    int angular_response_events;
    int two_point_manifold_frames;
    int manifold_builds;
    int face_manifold_builds;
    int edge_manifold_builds;
    int fallback_manifold_builds;
    int max_manifold_point_count;
    int contact_visual_frames_remaining;
    int contact_run_count;
    int max_consecutive_contact_frames;
    int current_consecutive_contact_frames;
    int warm_started_frames;
    int friction_response_frames;
    int sticking_points;
    int sliding_points;
    int friction_clamped_points;
    int exact_cache_matches;
    int anchor_cache_matches;
    double max_linear_speed_mps;
    double max_angular_speed_radps;
    BallConvexPenetrationResult3D latest_contact;
    BallConvexSupportManifold3D latest_manifold;
    BallRigid3DConvexManifoldSolverResult latest_response;
    BallRigid3DContactCache contact_cache;
} BallRigid3DConvexPairRuntimeState;

typedef struct BallRigid3DConvexPairRuntimeSummary {
    const char* profile_name;
    const char* coordinate_system;
    int frames;
    int contact_frames;
    int response_events;
    int angular_response_events;
    int manifold_builds;
    int face_manifold_builds;
    int edge_manifold_builds;
    int fallback_manifold_builds;
    int max_manifold_point_count;
    int contact_run_count;
    int max_consecutive_contact_frames;
    int warm_started_frames;
    int friction_response_frames;
    int sticking_points;
    int sliding_points;
    int friction_clamped_points;
    int exact_cache_matches;
    int anchor_cache_matches;
    double max_linear_speed_mps;
    double max_angular_speed_radps;
    BallCollisionVec3 final_a_position_m;
    BallCollisionVec3 final_b_position_m;
} BallRigid3DConvexPairRuntimeSummary;

bool ball_rigid3d_convex_pair_runtime_state_init(const char* profile_name, BallRigid3DConvexPairRuntimeState* out_state);
bool ball_rigid3d_convex_pair_runtime_state_step(BallRigid3DConvexPairRuntimeState* state);
bool ball_rigid3d_convex_pair_runtime_summary_init(const char* profile_name, BallRigid3DConvexPairRuntimeSummary* out_summary);
bool ball_rigid3d_convex_pair_runtime_summary_write(const BallRigid3DConvexPairRuntimeSummary* summary, char* buffer, size_t buffer_size);

#endif
