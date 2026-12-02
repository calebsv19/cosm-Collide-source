#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_VISUAL_COMPARE_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_VISUAL_COMPARE_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_runtime_3d.h"

enum {
    BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT = 4,
    BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES = 90,
    BALL_RIGID3D_CCD_VISUAL_COMPARE_RESULT_FRAMES = 180,
    BALL_RIGID3D_CCD_VISUAL_COMPARE_LOOP_FRAMES =
        BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES +
        BALL_RIGID3D_CCD_VISUAL_COMPARE_RESULT_FRAMES
};

typedef enum BallRigid3DCcdVisualCompareFixture {
    BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL = 0,
    BALL_RIGID3D_CCD_VISUAL_COMPARE_WEDGE
} BallRigid3DCcdVisualCompareFixture;

typedef struct BallRigid3DCcdVisualCompareLane {
    BallRigid3DCcdVisualCompareFixture fixture;
    bool ccd_enabled;
    BallRigidBody3D dynamic_body;
    BallRigidBody3D static_body;
    BallCollisionConvexHull3D static_hull;
    BallRigid3DContactCache contact_cache;
    BallRigid3DConvexCcdRuntimeConfig config;
    BallRigid3DConvexCcdRuntimeResult result;
    BallCollisionVec3 start_position_m;
    BallCollisionVec3 endpoint_position_m;
    double dt_s;
    bool event_executed;
    bool ccd_caught;
    bool discrete_tunneled;
    bool angular_response;
} BallRigid3DCcdVisualCompareLane;

typedef struct BallRigid3DCcdVisualCompareState {
    const char* profile_name;
    unsigned long display_frame;
    int loop_frame;
    int completed_cycles;
    int comparison_events;
    int ccd_caught_events;
    int discrete_tunneling_events;
    int wedge_angular_events;
    int failures;
    BallRigid3DCcdVisualCompareLane lanes[
        BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT];
} BallRigid3DCcdVisualCompareState;

bool ball_rigid3d_ccd_visual_compare_state_init(
    const char* profile_name,
    BallRigid3DCcdVisualCompareState* out_state);
bool ball_rigid3d_ccd_visual_compare_state_validate(
    const BallRigid3DCcdVisualCompareState* state);
bool ball_rigid3d_ccd_visual_compare_state_step(
    BallRigid3DCcdVisualCompareState* state);
double ball_rigid3d_ccd_visual_compare_preview_fraction(
    const BallRigid3DCcdVisualCompareState* state);
BallCollisionVec3 ball_rigid3d_ccd_visual_compare_display_position(
    const BallRigid3DCcdVisualCompareState* state,
    int lane_index);
bool ball_rigid3d_ccd_visual_compare_summary_write(
    const BallRigid3DCcdVisualCompareState* state,
    char* buffer,
    size_t buffer_size);

#endif
