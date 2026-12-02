#ifndef BALL_COLLISION_SESSION_INTERNAL_H
#define BALL_COLLISION_SESSION_INTERNAL_H
#include "session/collision_session.h"
#include "physics/rigid3d/rigid_seeded_compound_room_3d.h"
#include "core_sim.h"
#include "session/collision_experiment.h"
struct BallCollisionSession {
    BallRigidSeededCompoundRoomState3D* domain;
    BallSessionSnapshot* committed;
    BallSessionSnapshot* staging;
    CoreSimLoopState loop;
    BallSessionStatus status;
    uint64_t run_revision;
    BallCollisionExperiment* experiment;
    char input_sha256[65];
    bool document_dirty;
    bool loaded_authored_document;
#ifdef BALL_SESSION_TESTING
    int injected_failure;
    unsigned long injected_failure_after_tick;
#endif
};
bool ball_session_snapshot_build(const BallRigidSeededCompoundRoomState3D*,
                                uint64_t revision, double time_s,
                                const BallSessionSnapshot* previous,
                                BallSessionSnapshot* output);
#endif
