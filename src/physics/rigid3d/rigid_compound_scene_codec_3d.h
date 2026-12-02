#ifndef BALL_RIGID_COMPOUND_SCENE_CODEC_3D_H
#define BALL_RIGID_COMPOUND_SCENE_CODEC_3D_H

#include "physics/rigid3d/rigid_compound_scene_descriptor_3d.h"
#include "physics/rigid3d/rigid_compound_scene_result_3d.h"

#define BALL_RIGID_COMPOUND_SCENE_RESULT_SCHEMA_3D \
    "ball_rigid_compound_scene_result_v1"

enum {
    BALL_RIGID_COMPOUND_SCENE_CODEC_VERSION_3D = 1,
    BALL_RIGID_COMPOUND_SCENE_REQUEST_TEXT_CAPACITY_3D = 32768,
    BALL_RIGID_COMPOUND_SCENE_RESULT_TEXT_CAPACITY_3D = 524288
};

typedef enum BallRigidCompoundSceneCodecFailure3D {
    BALL_RIGID_COMPOUND_SCENE_CODEC_FAILURE_3D_NONE = 0,
    BALL_RIGID_COMPOUND_SCENE_CODEC_FAILURE_3D_INPUT,
    BALL_RIGID_COMPOUND_SCENE_CODEC_FAILURE_3D_SCHEMA,
    BALL_RIGID_COMPOUND_SCENE_CODEC_FAILURE_3D_PAYLOAD,
    BALL_RIGID_COMPOUND_SCENE_CODEC_FAILURE_3D_IO
} BallRigidCompoundSceneCodecFailure3D;

bool ball_rigid_compound_scene_request_3d_format(
    const BallRigidCompoundSceneRequest3D* request, char* output,
    size_t output_size);
bool ball_rigid_compound_scene_request_3d_parse(
    const char* text, BallRigidCompoundSceneRequest3D* output,
    BallRigidCompoundSceneCodecFailure3D* failure);
bool ball_rigid_compound_scene_request_3d_write(
    const BallRigidCompoundSceneRequest3D* request, const char* path);
bool ball_rigid_compound_scene_request_3d_read(
    const char* path, BallRigidCompoundSceneRequest3D* output,
    BallRigidCompoundSceneCodecFailure3D* failure);

bool ball_rigid_compound_scene_result_3d_format(
    const BallRigidCompoundSceneResult3D* result, char* output,
    size_t output_size);
bool ball_rigid_compound_scene_result_3d_parse(
    const char* text, BallRigidCompoundSceneResult3D* output,
    BallRigidCompoundSceneCodecFailure3D* failure);
bool ball_rigid_compound_scene_result_3d_write(
    const BallRigidCompoundSceneResult3D* result, const char* path);
bool ball_rigid_compound_scene_result_3d_read(
    const char* path, BallRigidCompoundSceneResult3D* output,
    BallRigidCompoundSceneCodecFailure3D* failure);

const char* ball_rigid_compound_scene_codec_failure_3d_name(
    BallRigidCompoundSceneCodecFailure3D failure);

#endif
