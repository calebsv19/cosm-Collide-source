#ifndef BALL_BOUNCE_RIGID_BOX_STATIC_CONVEX_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_BOX_STATIC_CONVEX_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"
#include "physics/rigid3d/rigid_contact_point_solver_3d.h"

typedef struct BallRigid3DBoxStaticConvexRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    BallCollisionVec3 gravity_mps2;
    int frame;
    double dt_s;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    BallRigidBody3D dynamic_box;
    BallCollisionConvexHull3D static_hull;
    BallCollisionVec3 static_hull_position_m;
    BallCollisionQuat3D static_hull_orientation;
    int convex_contact_frames;
    int convex_response_events;
    int wall_response_events;
    int containment_violations;
    int slope_contact_frames;
    int non_slope_contact_frames;
    int angular_response_events;
    double max_linear_speed_mps;
    double max_angular_speed_radps;
    const char* first_contact_feature;
    BallCollisionVec3 expected_slope_normal_from_box;
    BallRigid3DStaticContactResult latest_response;
    BallConvexPenetrationResult3D latest_contact;
} BallRigid3DBoxStaticConvexRuntimeState;

typedef struct BallRigid3DBoxStaticConvexRuntimeSummary {
    const char* profile_name;
    const char* coordinate_system;
    int frames;
    int convex_contact_frames;
    int convex_response_events;
    int wall_response_events;
    int containment_violations;
    int slope_contact_frames;
    int non_slope_contact_frames;
    int angular_response_events;
    double max_linear_speed_mps;
    double max_angular_speed_radps;
    const char* first_contact_feature;
    int final_inside_bounds;
    BallCollisionVec3 final_position_m;
    BallCollisionVec3 final_velocity_mps;
    BallRigid3DStaticContactResult latest_response;
    BallConvexPenetrationResult3D latest_contact;
} BallRigid3DBoxStaticConvexRuntimeSummary;

bool ball_rigid3d_box_static_convex_runtime_state_init(const char* profile_name, BallRigid3DBoxStaticConvexRuntimeState* out_state);
bool ball_rigid3d_box_static_convex_runtime_state_step(BallRigid3DBoxStaticConvexRuntimeState* state);
bool ball_rigid3d_box_static_convex_runtime_summary_init(const char* profile_name, BallRigid3DBoxStaticConvexRuntimeSummary* out_summary);
bool ball_rigid3d_box_static_convex_runtime_summary_write(const BallRigid3DBoxStaticConvexRuntimeSummary* summary, char* buffer, size_t buffer_size);

#endif
