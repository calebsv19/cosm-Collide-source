#ifndef BALL_BOUNCE_SIM_RENDER3D_TRANSFORM_CANARY_H
#define BALL_BOUNCE_SIM_RENDER3D_TRANSFORM_CANARY_H

#include "physics/rigid3d/rigid_compound_scene_transform_fixture_3d.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BALL_RENDER3D_TRANSFORM_CANARY_SCHEMA \
    "ball_render3d_transform_canary_v1"

enum {
    BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT = 4,
    BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX = 720,
    BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX = 480
};

typedef struct BallRender3DTransformCanarySample {
    size_t fixture_frame_index;
    uint64_t tick;
    double time_s;
    int body_id;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    int center_x_px;
    int center_y_px;
    uint64_t pixel_digest;
    char image_path[512];
} BallRender3DTransformCanarySample;

typedef struct BallRender3DTransformCanaryReport {
    char schema[64];
    uint64_t fixture_digest;
    size_t body_index;
    int body_id;
    size_t sample_count;
    BallRender3DTransformCanarySample
        samples[BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT];
    double maximum_world_displacement_m;
    double maximum_screen_displacement_px;
    uint64_t report_digest;
} BallRender3DTransformCanaryReport;

bool ball_bounce_sim_render3d_transform_canary(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index, const char* output_directory,
    BallRender3DTransformCanaryReport* output);
bool ball_bounce_sim_render3d_transform_canary_report_validate(
    const BallRender3DTransformCanaryReport* report);
bool ball_bounce_sim_render3d_transform_canary_report_write(
    const BallRender3DTransformCanaryReport* report, const char* path);

#endif
