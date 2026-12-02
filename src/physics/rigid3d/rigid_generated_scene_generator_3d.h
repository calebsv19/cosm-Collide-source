#ifndef BALL_RIGID_GENERATED_SCENE_GENERATOR_3D_H
#define BALL_RIGID_GENERATED_SCENE_GENERATOR_3D_H

#include "physics/rigid3d/rigid_generated_scene_descriptor_3d.h"

typedef struct BallRigidGeneratedScenePrng3D {
    uint64_t state;
} BallRigidGeneratedScenePrng3D;

typedef struct BallRigidGeneratedSceneGeneratorConfig3D {
    uint64_t seed;
    BallCollisionRepresentationRole3D representation_role;
    uint32_t maximum_attempts;
} BallRigidGeneratedSceneGeneratorConfig3D;

BallRigidGeneratedSceneGeneratorConfig3D
ball_rigid_generated_scene_generator_default_config_3d(
    uint64_t seed, BallCollisionRepresentationRole3D role);
void ball_rigid_generated_scene_prng_3d_seed(
    BallRigidGeneratedScenePrng3D* prng, uint64_t seed);
uint64_t ball_rigid_generated_scene_prng_3d_next_u64(
    BallRigidGeneratedScenePrng3D* prng);
double ball_rigid_generated_scene_prng_3d_unit(
    BallRigidGeneratedScenePrng3D* prng);
bool ball_rigid_generated_scene_generate_3d(
    const BallRigidGeneratedSceneGeneratorConfig3D* config,
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallRigidGeneratedSceneDescriptor3D* output,
    BallRigidGeneratedSceneFailure3D* failure);

#endif
