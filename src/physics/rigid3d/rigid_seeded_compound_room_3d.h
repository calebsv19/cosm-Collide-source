#ifndef BALL_RIGID_SEEDED_COMPOUND_ROOM_3D_H
#define BALL_RIGID_SEEDED_COMPOUND_ROOM_3D_H

#include <stdbool.h>
#include <stdint.h>

#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
#include "physics/rigid3d/rigid_support_patch_3d.h"

#define BALL_RIGID_SEEDED_COMPOUND_ROOM_PROFILE_3D \
    "seeded_compound_room_v1"
#define BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_PROFILE_3D \
    "seeded_compound_gravity_room_v1"
#define BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_Z_UP_PROFILE_3D \
    "seeded_compound_gravity_room_z_up_v2"
#define BALL_RIGID_SEEDED_COMPOUND_ROOM_SCHEMA_3D \
    "ball_rigid_seeded_compound_room_3d_v1"
#define BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_SCHEMA_3D \
    "ball_rigid_seeded_compound_gravity_room_3d_v1"
#define BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_Z_UP_SCHEMA_3D \
    "ball_rigid_seeded_compound_gravity_room_z_up_3d_v2"
#define BALL_RIGID_SEEDED_COMPOUND_ROOM_MAX_PENETRATION_M_3D 0.26

enum {
    BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_COUNT_3D = 6,
    BALL_RIGID_SEEDED_COMPOUND_ROOM_BODY_COUNT_3D = 7,
    BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D = 4201,
    BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_BODY_ID_BASE_3D = 4210,
    BALL_RIGID_SEEDED_COMPOUND_GRAVITY_SLEEP_CANDIDATE_TICKS_3D = 240,
    BALL_RIGID_SEEDED_COMPOUND_GRAVITY_SLEEP_HOLD_TICKS_3D = 480
};

typedef enum BallRigidSeededCompoundRoomMode3D {
    BALL_RIGID_SEEDED_COMPOUND_ROOM_FREE_FLIGHT_3D = 0,
    BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_3D = 1,
    BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_Z_UP_3D = 2
} BallRigidSeededCompoundRoomMode3D;

typedef struct BallRigidSeededCompoundRoomState3D {
    char asset_root[1024];
    uint64_t seed;
    uint64_t next_seed;
    uint64_t descriptor_digest;
    unsigned long frame;
    double fixed_dt_s;
    BallRigidSeededCompoundRoomMode3D mode;
    const char* coordinate_system;
    BallCollisionVec3 gravity_mps2;
    BallCollisionRepresentationFixtureId3D fixture_id;
    const char* calibration_id;
    BallCollisionRepresentationArtifact3D artifact;
    const BallCollisionCompoundAsset3D* dynamic_compound;
    BallCollisionConvexAsset3D room_convex[3];
    BallCollisionCompoundAsset3D room_compound[3];
    BallRigid3DCompoundBody
        bodies[BALL_RIGID_SEEDED_COMPOUND_ROOM_BODY_COUNT_3D];
    BallRigid3DCompoundConstraintWorld world;
    BallRigid3DCompoundWorldConfig world_config;
    BallRigid3DCompoundWorldStepResult latest_step;
    BallCollisionVec3 initial_position_m;
    BallCollisionQuat3D initial_orientation;
    BallCollisionVec3 initial_velocity_mps;
    BallCollisionVec3 initial_angular_velocity_radps;
    double initial_kinetic_energy_j;
    double maximum_kinetic_energy_j;
    double maximum_penetration_m;
    double maximum_position_correction_m;
    double maximum_linear_response_mps;
    double maximum_angular_response_radps;
    uint64_t contacted_wall_mask;
    uint64_t contacted_child_mask;
    unsigned long contact_frames;
    unsigned long response_frames;
    BallRigid3DSupportPatch support_patch;
    unsigned long first_floor_contact_tick;
    unsigned long support_candidate_ticks;
    unsigned long sleeping_hold_ticks;
    unsigned long sleep_entered_tick;
    double maximum_settled_linear_speed_mps;
    double maximum_settled_angular_speed_radps;
    bool floor_contact;
    bool direct_floor_support;
    bool sleeping;
    bool finite_state;
    bool initially_separated;
    bool room_contained;
    bool capacity_pressure;
    bool initialized;
} BallRigidSeededCompoundRoomState3D;

bool ball_rigid_seeded_compound_room_3d_profile(const char* profile_name);
bool ball_rigid_seeded_compound_room_3d_init(
    const char* asset_root,
    uint64_t seed,
    BallRigidSeededCompoundRoomState3D* state);
bool ball_rigid_seeded_compound_room_3d_init_for_profile(
    const char* asset_root,
    const char* profile_name,
    uint64_t seed,
    BallRigidSeededCompoundRoomState3D* state);
bool ball_rigid_seeded_compound_room_3d_reset(
    BallRigidSeededCompoundRoomState3D* state,
    uint64_t seed);
bool ball_rigid_seeded_compound_room_3d_set_initial_body(
    BallRigidSeededCompoundRoomState3D*, const BallRigidBody3D*);
bool ball_rigid_seeded_compound_room_3d_step(
    BallRigidSeededCompoundRoomState3D* state);
bool ball_rigid_seeded_compound_room_3d_validate(
    const BallRigidSeededCompoundRoomState3D* state);
uint64_t ball_rigid_seeded_compound_room_3d_state_digest(
    const BallRigidSeededCompoundRoomState3D* state);
void ball_rigid_seeded_compound_room_3d_free(
    BallRigidSeededCompoundRoomState3D* state);

#endif
