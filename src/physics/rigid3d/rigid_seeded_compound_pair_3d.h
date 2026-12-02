#ifndef BALL_RIGID_SEEDED_COMPOUND_PAIR_3D_H
#define BALL_RIGID_SEEDED_COMPOUND_PAIR_3D_H

#include <stdbool.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_generated_scene_descriptor_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

#define BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D "seeded_compound_pair_v1"
#define BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D "seeded_compound_pair_room_v1"
#define BALL_RIGID_SEEDED_COMPOUND_PAIR_MAX_PENETRATION_M_3D 0.20

enum { BALL_RIGID_SEEDED_COMPOUND_PAIR_ADMISSION_ATTEMPTS_3D = 16 };
enum { BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_WALL_COUNT_3D = 6,
       BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_BODY_COUNT_3D = 8,
       BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_WALL_BODY_ID_BASE_3D = 4300 };

typedef struct BallRigidSeededCompoundPairState3D {
    char asset_root[1024];
    uint64_t seed;
    uint64_t next_seed;
    uint64_t descriptor_digest;
    uint64_t execution_digest;
    unsigned long frame;
    unsigned admission_attempts;
    double fixed_dt_s;
    BallCollisionRepresentationArtifact3D
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D];
    const BallCollisionRepresentationArtifact3D*
        artifact_pointers[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D];
    BallRigidGeneratedSceneCatalog3D catalog;
    BallRigidGeneratedSceneDescriptor3D descriptor;
    BallCollisionConvexAsset3D room_convex[3];
    BallCollisionCompoundAsset3D room_compound[3];
    BallRigid3DCompoundBody bodies[BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_BODY_COUNT_3D];
    BallRigid3DCompoundConstraintWorld world;
    BallRigid3DCompoundWorldConfig world_config;
    BallRigid3DCompoundWorldStepResult latest_step;
    double initial_kinetic_energy_j;
    double maximum_kinetic_energy_j;
    double maximum_penetration_m;
    double maximum_position_correction_m;
    double maximum_linear_response_mps;
    double maximum_angular_response_radps;
    uint64_t contacted_child_masks[BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D];
    unsigned long contact_frames;
    unsigned long response_frames;
    bool initial_separation_verified;
    bool response_verified;
    bool provenance_verified;
    bool finite_state;
    bool capacity_pressure;
    bool room_contained;
    bool room_enabled;
    bool initialized;
} BallRigidSeededCompoundPairState3D;

bool ball_rigid_seeded_compound_pair_3d_profile(const char* profile_name);
bool ball_rigid_seeded_compound_pair_3d_init(const char* asset_root,
    uint64_t seed, BallRigidSeededCompoundPairState3D* state);
bool ball_rigid_seeded_compound_pair_3d_init_for_profile(const char* asset_root,
    const char* profile_name, uint64_t seed,
    BallRigidSeededCompoundPairState3D* state);
bool ball_rigid_seeded_compound_pair_3d_reset(
    BallRigidSeededCompoundPairState3D* state, uint64_t seed);
bool ball_rigid_seeded_compound_pair_3d_step(
    BallRigidSeededCompoundPairState3D* state);
bool ball_rigid_seeded_compound_pair_3d_validate(
    const BallRigidSeededCompoundPairState3D* state);
uint64_t ball_rigid_seeded_compound_pair_3d_state_digest(
    const BallRigidSeededCompoundPairState3D* state);
void ball_rigid_seeded_compound_pair_3d_free(
    BallRigidSeededCompoundPairState3D* state);

#endif
