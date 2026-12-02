#ifndef BALL_BOUNCE_SIM_RENDER3D_SOURCE_MESH_CANARY_H
#define BALL_BOUNCE_SIM_RENDER3D_SOURCE_MESH_CANARY_H

#include "artifacts/compound_scene_source_mesh_binding_3d.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BALL_RENDER3D_SOURCE_MESH_CANARY_SCHEMA \
    "ball_render3d_source_mesh_canary_v1"

enum {
    BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT = 4,
    BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX = 720,
    BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX = 480
};

typedef struct BallRender3DSourceMeshCanarySample {
    size_t fixture_frame_index;
    uint64_t tick;
    double time_s;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    int center_x_px;
    int center_y_px;
    int mesh_min_x_px;
    int mesh_min_y_px;
    int mesh_max_x_px;
    int mesh_max_y_px;
    size_t covered_pixel_count;
    uint64_t pixel_digest;
    char image_path[512];
} BallRender3DSourceMeshCanarySample;

typedef struct BallRender3DSourceMeshCanaryReport {
    char schema[64];
    uint64_t fixture_digest;
    uint64_t binding_digest;
    char source_asset_id[64];
    char source_sha256[65];
    size_t body_index;
    int body_id;
    size_t vertex_count;
    size_t triangle_count;
    size_t sample_count;
    BallRender3DSourceMeshCanarySample
        samples[BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT];
    double maximum_world_displacement_m;
    double maximum_screen_displacement_px;
    double maximum_orientation_delta_rad;
    uint64_t report_digest;
} BallRender3DSourceMeshCanaryReport;

bool ball_bounce_sim_render3d_source_mesh_canary(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const char* source_mesh_path, const char* output_directory,
    BallRender3DSourceMeshCanaryReport* output);
bool ball_bounce_sim_render3d_source_mesh_canary_report_validate(
    const BallRender3DSourceMeshCanaryReport* report);
bool ball_bounce_sim_render3d_source_mesh_canary_report_write(
    const BallRender3DSourceMeshCanaryReport* report, const char* path);

#endif
