#ifndef BALL_RIGID_COMPOUND_SCENE_DESCRIPTOR_3D_H
#define BALL_RIGID_COMPOUND_SCENE_DESCRIPTOR_3D_H

#include <stdbool.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_generated_scene_descriptor_3d.h"

#define BALL_RIGID_COMPOUND_SCENE_REQUEST_SCHEMA_3D "ball_rigid_compound_scene_run_v1"

typedef enum BallRigidCompoundSceneRequestFailure3D {
    BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_NONE = 0,
    BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_INPUT,
    BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_SCHEMA,
    BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_SCOPE,
    BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_DESCRIPTOR
} BallRigidCompoundSceneRequestFailure3D;

typedef struct BallRigidCompoundSceneRequest3D {
    char schema[48];
    uint32_t schema_version;
    uint64_t request_digest;
    BallRigidGeneratedSceneDescriptor3D resolved_pair;
} BallRigidCompoundSceneRequest3D;

bool ball_rigid_compound_scene_request_3d_from_generated(
    const BallRigidGeneratedSceneDescriptor3D* source,
    BallRigidCompoundSceneRequest3D* output);
bool ball_rigid_compound_scene_request_3d_validate(
    const BallRigidCompoundSceneRequest3D* request,
    BallRigidCompoundSceneRequestFailure3D* failure);
uint64_t ball_rigid_compound_scene_request_3d_digest(
    const BallRigidCompoundSceneRequest3D* request);
const char* ball_rigid_compound_scene_request_failure_3d_name(
    BallRigidCompoundSceneRequestFailure3D failure);

#endif
