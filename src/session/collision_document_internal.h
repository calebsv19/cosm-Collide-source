#ifndef BALL_COLLISION_DOCUMENT_INTERNAL_H
#define BALL_COLLISION_DOCUMENT_INTERNAL_H
#include "session/collision_session_internal.h"
#include "cJSON.h"

typedef struct BallCheckpointRecord {
    BallCollisionExperiment experiment;
    CoreSimLoopState loop;
    BallSessionStatus status;
    uint64_t revision;
    bool dirty;
    char input_sha256[65], engine_sha256[65], state_sha256[65];
} BallCheckpointRecord;
bool ball_doc_keys(const cJSON *, const char *const *, size_t);
bool ball_doc_string(const cJSON *, const char *, char *, size_t);
cJSON *ball_doc_u64(uint64_t);
bool ball_doc_read_u64(const cJSON *, uint64_t *);
cJSON *ball_doc_double(double);
bool ball_doc_read_double(const cJSON *, double *);
cJSON *ball_doc_vec(BallCollisionVec3);
bool ball_doc_read_vec(const cJSON *, BallCollisionVec3 *);
cJSON *ball_doc_body(const BallRigidBody3D *);
bool ball_doc_read_body(const cJSON *, BallRigidBody3D *);
cJSON *ball_doc_experiment(const BallCollisionExperiment *);
BallSessionError ball_doc_parse_experiment(const cJSON *, BallCollisionExperiment *);
BallSessionError ball_doc_parse_authored(const cJSON *, BallCollisionExperiment *);
BallSessionError ball_doc_load_json(const char *, cJSON **);
BallSessionError ball_doc_write_json(const char *, const cJSON *);
BallSessionError ball_doc_hash(const cJSON *, char[65]);
BallSessionError ball_experiment_from_domain(const BallRigidSeededCompoundRoomState3D *,
                                             BallCollisionExperiment *);
BallSessionError ball_session_state_fingerprint(const BallCollisionSession *, char[65]);
cJSON *ball_doc_checkpoint(const BallCheckpointRecord *);
BallSessionError ball_doc_parse_checkpoint(const cJSON *, BallCheckpointRecord *);
void ball_session_replace_owned(BallCollisionSession *, BallCollisionSession *);
#endif
