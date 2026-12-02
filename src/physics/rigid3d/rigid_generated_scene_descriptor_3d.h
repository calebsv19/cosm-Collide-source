#ifndef BALL_RIGID_GENERATED_SCENE_DESCRIPTOR_3D_H
#define BALL_RIGID_GENERATED_SCENE_DESCRIPTOR_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/collision3d/collision_representation_set_3d.h"

#define BALL_RIGID_GENERATED_SCENE_SCHEMA_3D \
    "ball_rigid_generated_scene_3d_v1"
#define BALL_RIGID_GENERATED_SCENE_GENERATOR_3D \
    "ball_rigid_seeded_pair_generator_3d_v1"
#define BALL_RIGID_GENERATED_SCENE_PRNG_3D "splitmix64_v1"

enum {
    BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D = 2,
    BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D = 5,
    BALL_RIGID_GENERATED_SCENE_GENERATOR_VERSION_3D = 1,
    BALL_RIGID_GENERATED_SCENE_MAX_ATTEMPTS_3D = 8,
    BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D = 720,
    BALL_RIGID_GENERATED_SCENE_SEPARATION_HOLD_TICKS_3D = 24,
    BALL_RIGID_GENERATED_SCENE_EPISODE_CAPACITY_3D = 8,
    BALL_RIGID_GENERATED_SCENE_BODY_ID_BASE_3D = 4101
};

typedef enum BallRigidGeneratedSceneBehaviorClass3D {
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SEPARATED_MISS = 0,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_MULTI_EPISODE_RESPONSE,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_CONTINUING_CONTACT_AT_HORIZON,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_CAPACITY_FAILURE,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE
} BallRigidGeneratedSceneBehaviorClass3D;

typedef enum BallRigidGeneratedSceneFailure3D {
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_NONE = 0,
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_INPUT,
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_CATALOG,
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_ATTEMPT_CAPACITY,
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_INITIAL_SEPARATION,
    BALL_RIGID_GENERATED_SCENE_FAILURE_3D_DESCRIPTOR
} BallRigidGeneratedSceneFailure3D;

typedef struct BallRigidGeneratedSceneShape3D {
    BallCollisionRepresentationFixtureId3D fixture_id;
    BallCollisionRepresentationRole3D representation_role;
    char calibration_id[32];
    char source_asset_id[64];
    char manifest_sha256[65];
    char source_sha256[65];
    uint64_t geometry_hash;
    uint64_t body_hash;
    double bounding_radius_m;
} BallRigidGeneratedSceneShape3D;

typedef struct BallRigidGeneratedSceneCatalog3D {
    BallCollisionRepresentationRole3D representation_role;
    size_t shape_count;
    BallRigidGeneratedSceneShape3D
        shapes[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D];
} BallRigidGeneratedSceneCatalog3D;

typedef struct BallRigidGeneratedSceneBodyDescriptor3D {
    int body_id;
    BallRigidGeneratedSceneShape3D shape;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 linear_velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    double mass_kg;
    double restitution;
    double friction;
} BallRigidGeneratedSceneBodyDescriptor3D;

typedef struct BallRigidGeneratedSceneDescriptor3D {
    char schema[48];
    char generator_id[64];
    char prng_id[32];
    uint32_t generator_version;
    uint64_t seed;
    uint64_t generator_final_state;
    uint64_t descriptor_digest;
    BallCollisionRepresentationRole3D representation_role;
    uint32_t attempts_used;
    uint32_t maximum_attempts;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t separation_hold_ticks;
    uint32_t episode_capacity;
    double initial_gap_m;
    double initial_closing_speed_mps;
    BallRigidGeneratedSceneBodyDescriptor3D
        bodies[BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D];
} BallRigidGeneratedSceneDescriptor3D;

bool ball_rigid_generated_scene_catalog_3d_build(
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneCatalog3D* output);
bool ball_rigid_generated_scene_catalog_3d_validate(
    const BallRigidGeneratedSceneCatalog3D* catalog);
bool ball_rigid_generated_scene_descriptor_3d_validate(
    const BallRigidGeneratedSceneDescriptor3D* descriptor);
uint64_t ball_rigid_generated_scene_descriptor_3d_digest(
    const BallRigidGeneratedSceneDescriptor3D* descriptor);
const char* ball_rigid_generated_scene_behavior_class_3d_name(
    BallRigidGeneratedSceneBehaviorClass3D behavior);
const char* ball_rigid_generated_scene_failure_3d_name(
    BallRigidGeneratedSceneFailure3D failure);
const char* ball_rigid_generated_scene_role_3d_name(
    BallCollisionRepresentationRole3D role);

#endif
