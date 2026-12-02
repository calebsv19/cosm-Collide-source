#ifndef BALL_RIGID_COMPOUND_SCENE_RESULT_3D_H
#define BALL_RIGID_COMPOUND_SCENE_RESULT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"

enum { BALL_RIGID_COMPOUND_SCENE_BODY_COUNT_3D = 2 };

typedef struct BallRigidCompoundSceneTransform3D {
    int body_id;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 linear_velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
} BallRigidCompoundSceneTransform3D;

typedef struct BallRigidCompoundSceneFrame3D {
    uint64_t tick;
    BallRigidCompoundSceneTransform3D bodies[BALL_RIGID_COMPOUND_SCENE_BODY_COUNT_3D];
    bool contact_active;
    uint64_t target_children_mask;
    double penetration_depth_m;
    double normal_impulse_kg_mps;
    double position_correction_m;
} BallRigidCompoundSceneFrame3D;

typedef struct BallRigidCompoundSceneResult3D {
    uint64_t request_digest;
    uint64_t oracle_execution_digest;
    uint64_t result_digest;
    bool accepted;
    BallRigidGeneratedSceneBehaviorClass3D behavior;
    BallRigidGeneratedSceneExecutionFailure3D failure;
    BallRigidGeneratedSceneExecutionEvidence3D evidence;
    BallRigidCollisionContactEpisodeSummary3D episodes;
    size_t frame_count;
    BallRigidCompoundSceneFrame3D* frames;
} BallRigidCompoundSceneResult3D;

void ball_rigid_compound_scene_result_3d_init(BallRigidCompoundSceneResult3D* result);
void ball_rigid_compound_scene_result_3d_free(BallRigidCompoundSceneResult3D* result);
bool ball_rigid_compound_scene_result_3d_validate(const BallRigidCompoundSceneResult3D* result);
uint64_t ball_rigid_compound_scene_result_3d_digest(const BallRigidCompoundSceneResult3D* result);

#endif
