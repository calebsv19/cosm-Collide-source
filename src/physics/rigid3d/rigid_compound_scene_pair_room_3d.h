#ifndef BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_3D_H
#define BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_compound_scene_execution_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

#define BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SCHEMA_3D \
    "ball_rigid_compound_scene_pair_room_v1"
#define BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ID_3D \
    "phase43_pair_room_2_dynamic_6_static_v1"
#define BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_ID_3D \
    "phase43_pair_room_8x2_v1"

enum {
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_DYNAMIC_COUNT_3D = 2,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D = 6,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_BODY_COUNT_3D = 8,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SEED_COUNT_3D = 8,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ROLE_COUNT_3D = 2,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CELL_COUNT_3D = 16,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D = 4300
};

typedef struct BallRigidCompoundScenePairRoomWall3D {
    int body_id;
    BallCollisionVec3 center_m;
    BallCollisionVec3 half_extent_m;
    double restitution;
    double friction;
} BallRigidCompoundScenePairRoomWall3D;

typedef struct BallRigidCompoundScenePairRoomSpec3D {
    char schema[64];
    uint32_t schema_version;
    char room_id[64];
    uint32_t wall_count;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    BallCollisionVec3 dynamic_translation_m;
    BallRigidCompoundScenePairRoomWall3D
        walls[BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D];
    uint64_t spec_digest;
} BallRigidCompoundScenePairRoomSpec3D;

typedef enum BallRigidCompoundScenePairRoomFailure3D {
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONE = 0,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_INPUT,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_SPEC,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_ARTIFACT,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_INITIAL_CLEARANCE,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_BODY,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_WORLD,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONFINITE,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_CAPACITY,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_ACCOUNTING
} BallRigidCompoundScenePairRoomFailure3D;

typedef struct BallRigidCompoundScenePairRoomTransform3D {
    int body_id;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 linear_velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
} BallRigidCompoundScenePairRoomTransform3D;

typedef struct BallRigidCompoundScenePairRoomFrame3D {
    uint64_t tick;
    BallRigidCompoundScenePairRoomTransform3D
        bodies[BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_DYNAMIC_COUNT_3D];
    bool dynamic_pair_contact;
    uint8_t static_wall_contact_mask;
    uint64_t dynamic_child_masks[
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_DYNAMIC_COUNT_3D];
    size_t retained_contacts;
} BallRigidCompoundScenePairRoomFrame3D;

typedef struct BallRigidCompoundScenePairRoomResult3D {
    uint64_t pair_request_digest;
    uint64_t room_spec_digest;
    uint64_t result_digest;
    bool accepted;
    BallRigidCompoundScenePairRoomFailure3D failure;
    bool exact_initial_clearance;
    bool finite_state;
    bool capacity_pressure;
    bool contact_provenance_complete;
    uint32_t ticks_executed;
    uint64_t tested_body_pairs;
    uint64_t static_static_skips;
    size_t maximum_retained_contacts;
    size_t maximum_constraints_solved;
    uint64_t dynamic_child_masks[
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_DYNAMIC_COUNT_3D];
    uint8_t contacted_static_wall_mask;
    double maximum_penetration_m;
    double maximum_position_correction_m;
    double maximum_normal_impulse_kg_mps;
    size_t frame_count;
    BallRigidCompoundScenePairRoomFrame3D* frames;
} BallRigidCompoundScenePairRoomResult3D;

typedef enum BallRigidCompoundScenePairRoomCorpusClass3D {
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_ACCEPTED_3D = 0,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_INPUT_3D,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_EXECUTION_3D,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_DETERMINISM_3D,
    BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CLASS_COUNT_3D
} BallRigidCompoundScenePairRoomCorpusClass3D;

typedef struct BallRigidCompoundScenePairRoomCorpusRoleInput3D {
    const BallRigidGeneratedSceneCatalog3D* catalog;
    const BallCollisionRepresentationArtifact3D* const* artifacts;
} BallRigidCompoundScenePairRoomCorpusRoleInput3D;

typedef struct BallRigidCompoundScenePairRoomCorpusCell3D {
    uint64_t seed;
    BallCollisionRepresentationRole3D representation_role;
    BallRigidCompoundScenePairRoomCorpusClass3D classification;
    uint64_t pair_request_digest;
    uint64_t baseline_result_digest;
    uint64_t repeat_result_digest;
    uint64_t reversed_result_digest;
    BallRigidCompoundScenePairRoomFailure3D failure;
    uint32_t ticks_executed;
    uint64_t tested_body_pairs;
    uint64_t static_static_skips;
    size_t maximum_retained_contacts;
    uint8_t contacted_static_wall_mask;
    uint64_t profile_cpu_ns;
} BallRigidCompoundScenePairRoomCorpusCell3D;

typedef struct BallRigidCompoundScenePairRoomCorpusManifest3D {
    char schema[64];
    uint32_t schema_version;
    char corpus_id[64];
    uint64_t room_spec_digest;
    size_t cell_count;
    size_t classification_counts[
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CLASS_COUNT_3D];
    uint64_t total_work_ticks;
    size_t maximum_retained_contacts;
    uint64_t manifest_digest;
    BallRigidCompoundScenePairRoomCorpusCell3D
        cells[BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CELL_COUNT_3D];
} BallRigidCompoundScenePairRoomCorpusManifest3D;

bool ball_rigid_compound_scene_pair_room_default_spec_3d(
    BallRigidCompoundScenePairRoomSpec3D* output);
bool ball_rigid_compound_scene_pair_room_wall_contact_proof_spec_3d(
    BallRigidCompoundScenePairRoomSpec3D* output);
bool ball_rigid_compound_scene_pair_room_spec_3d_validate(
    const BallRigidCompoundScenePairRoomSpec3D* spec);
uint64_t ball_rigid_compound_scene_pair_room_spec_3d_digest(
    const BallRigidCompoundScenePairRoomSpec3D* spec);
void ball_rigid_compound_scene_pair_room_result_3d_init(
    BallRigidCompoundScenePairRoomResult3D* result);
void ball_rigid_compound_scene_pair_room_result_3d_free(
    BallRigidCompoundScenePairRoomResult3D* result);
bool ball_rigid_compound_scene_pair_room_result_3d_validate(
    const BallRigidCompoundScenePairRoomResult3D* result);
/* Sole caller-thread incremental owner; source assets outlive it. */
typedef struct BallRigidCompoundScenePairRoomOwner3D BallRigidCompoundScenePairRoomOwner3D;
void ball_rigid_compound_scene_pair_room_owner_destroy_3d(BallRigidCompoundScenePairRoomOwner3D*);
bool ball_rigid_compound_scene_pair_room_owner_create_3d(
    const BallRigidCompoundSceneRequest3D*, const BallRigidCompoundScenePairRoomSpec3D*,
    const BallCollisionRepresentationArtifact3D* const[5], bool,
    BallRigidCompoundScenePairRoomOwner3D**, BallRigidCompoundScenePairRoomFailure3D*);
bool ball_rigid_compound_scene_pair_room_owner_step_3d(BallRigidCompoundScenePairRoomOwner3D*);
bool ball_rigid_compound_scene_pair_room_owner_copy_frame_3d(
    const BallRigidCompoundScenePairRoomOwner3D*, BallRigidCompoundScenePairRoomFrame3D*);
/* Ephemeral read, only on the owning thread; consumers publish copied records. */
const BallRigid3DCompoundWorldStepResult* ball_rigid_compound_scene_pair_room_owner_contacts_3d(
    const BallRigidCompoundScenePairRoomOwner3D*);
bool ball_rigid_compound_scene_pair_room_owner_copy_result_3d(
    const BallRigidCompoundScenePairRoomOwner3D*, BallRigidCompoundScenePairRoomResult3D*);
bool ball_rigid_compound_scene_pair_room_execute_3d(
    const BallRigidCompoundSceneRequest3D* pair_request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    bool reverse_registration, BallRigidCompoundScenePairRoomResult3D* output);
bool ball_rigid_compound_scene_pair_room_corpus_run_3d(
    const BallRigidCompoundScenePairRoomCorpusRoleInput3D roles[
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ROLE_COUNT_3D],
    BallRigidCompoundScenePairRoomCorpusManifest3D* output);
bool ball_rigid_compound_scene_pair_room_corpus_manifest_3d_validate(
    const BallRigidCompoundScenePairRoomCorpusManifest3D* manifest);
uint64_t ball_rigid_compound_scene_pair_room_corpus_manifest_3d_digest(
    const BallRigidCompoundScenePairRoomCorpusManifest3D* manifest);
const char* ball_rigid_compound_scene_pair_room_failure_3d_name(
    BallRigidCompoundScenePairRoomFailure3D failure);
const char* ball_rigid_compound_scene_pair_room_corpus_class_3d_name(
    BallRigidCompoundScenePairRoomCorpusClass3D classification);

#endif
