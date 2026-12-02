#ifndef BALL_COLLISION_EXPERIMENT_H
#define BALL_COLLISION_EXPERIMENT_H
#include "session/collision_session.h"
#include "core_scene.h"

#define BALL_EXPERIMENT_SCHEMA "ball_collision_experiment_v1"
#define BALL_CHECKPOINT_SCHEMA "ball_collision_checkpoint_v1"
#define BALL_RESULT_SCHEMA "ball_collision_result_v1"
#define BALL_EXPERIMENT_SOLVER "native_compound_gravity_room_fixed_v1"
#define BALL_CHECKPOINT_METHOD "deterministic_reconstruction_v1"
enum { BALL_DOCUMENT_LIMIT = 65536, BALL_CHECKPOINT_MAX_TICKS = 14400, BALL_EXPERIMENT_ASSETS = 3 };
typedef struct BallExperimentAsset {
    char relative_path[256], sha256[65];
} BallExperimentAsset;
typedef struct BallExperimentBody {
    char object_id[64], geometry_ref[256];
    BallRigidBody3D initial;
} BallExperimentBody;
/* Authored values only. No resource-root, runtime pointers or solver cache. */
typedef struct BallCollisionExperiment {
    CoreSceneRootContract scene;
    char title[128], profile[64], coordinate_system[64], solver_policy[64], provenance[64];
    char generation_engine_sha256[65];
    uint64_t seed, generation_descriptor_digest;
    double fixed_dt_s;
    BallCollisionVec3 gravity_mps2;
    BallExperimentAsset assets[BALL_EXPERIMENT_ASSETS];
    BallExperimentBody bodies[BALL_SESSION_BODIES];
} BallCollisionExperiment;

BallSessionError ball_collision_experiment_default(const char *root, uint64_t seed,
                                                   BallCollisionExperiment *);
BallSessionError ball_collision_experiment_validate(const BallCollisionExperiment *);
BallSessionError ball_collision_experiment_identity(const BallCollisionExperiment *,
                                                    char sha256[65]);
BallSessionError ball_collision_experiment_create_session(const char *root,
                                                          const BallCollisionExperiment *,
                                                          BallCollisionSession **);
BallSessionError ball_collision_session_experiment(const BallCollisionSession *,
                                                   BallCollisionExperiment *);
/* Paused, expected revision, strong replacement; changed input publishes tick 0. */
BallSessionError ball_collision_session_edit(BallCollisionSession *, uint64_t expected_revision,
                                             const BallCollisionExperiment *);
BallSessionError ball_collision_experiment_write(const char *path, const BallCollisionExperiment *);
BallSessionError ball_collision_experiment_read(const char *path, BallCollisionExperiment *);
BallSessionError ball_collision_session_save_experiment(BallCollisionSession *, const char *path);
BallSessionError ball_collision_session_write_result(const BallCollisionSession *,
                                                     const char *path);
BallSessionError ball_collision_result_validate_current(const BallCollisionSession *,
                                                        const char *path);
BallSessionError ball_collision_session_save_checkpoint(const BallCollisionSession *,
                                                        const char *path);
/* Validate copied checkpoint bytes against the current exact owner without
 * reconstructing thousands of ticks on the desktop executor. */
BallSessionError ball_collision_checkpoint_validate_current(const BallCollisionSession *, const char *path);
/* Kind of the bytes admitted by the last load into this owner. */
bool ball_collision_document_loaded_authored(const BallCollisionSession *);
/* Load creates a new owner. Replace preserves the old owner on any failure. */
BallSessionError ball_collision_document_load(const char *root, const char *path,
                                              BallCollisionSession **);
BallSessionError ball_collision_document_replace(BallCollisionSession *, uint64_t expected_revision,
                                                 const char *path);
BallSessionError ball_collision_experiment_migrate(const char *project_root,
                                                   const char *resource_root,
                                                   uint64_t explicit_seed,
                                                   BallCollisionExperiment *);
const char *ball_collision_session_engine_identity(void);
#endif
