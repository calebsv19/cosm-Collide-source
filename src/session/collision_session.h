#ifndef BALL_COLLISION_SESSION_H
#define BALL_COLLISION_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_COLLISION_SESSION_PROFILE "seeded_compound_gravity_room_z_up_v2"
enum { BALL_SESSION_BODIES = 7, BALL_SESSION_TRIANGLES = 2048,
       BALL_SESSION_CONTACTS = 3584, BALL_SESSION_MAX_TICKS = 24 };
#define BALL_SESSION_FIXED_DT (1.0 / 240.0)
#define BALL_SESSION_MAX_FRAME_DT 0.10

typedef enum BallSessionError {
    BALL_SESSION_OK = 0, BALL_SESSION_INVALID_ARGUMENT,
    BALL_SESSION_UNSUPPORTED_PROFILE, BALL_SESSION_ALLOCATION,
    BALL_SESSION_INITIALIZATION, BALL_SESSION_SOLVER_FAILED,
    BALL_SESSION_CAPACITY, BALL_SESSION_PUBLICATION_FAILED,
    BALL_SESSION_FAULTED, BALL_SESSION_IO, BALL_SESSION_CORRUPT,
    BALL_SESSION_UNSUPPORTED_DOCUMENT, BALL_SESSION_DEPENDENCY_MISSING,
    BALL_SESSION_DEPENDENCY_CHANGED, BALL_SESSION_STALE_REVISION,
    BALL_SESSION_EDIT_REQUIRES_PAUSE, BALL_SESSION_ENGINE_MISMATCH,
    BALL_SESSION_RECONSTRUCTION_MISMATCH, BALL_SESSION_LIMIT, BALL_SESSION_STALE_RESULT
} BallSessionError;
typedef struct BallCollisionSession BallCollisionSession;
typedef struct BallSessionConfig {
    const char* asset_root;
    const char* profile;
    uint64_t seed;
} BallSessionConfig;
typedef struct BallSessionTriangle {
    BallCollisionVec3 vertices[3];
    uint32_t child;
    uint32_t feature_edge_bits;
    bool active;
} BallSessionTriangle;
typedef struct BallSessionContact {
    int body_a_id, body_b_id;
    size_t child_a, child_b;
    uint64_t feature_key;
    BallCollisionVec3 point_m, normal_from_a_to_b;
    double penetration_m;
} BallSessionContact;
/* Plain values only: copied readback has no pointers or aliases to owned state.
 * This is evaluated frame data, not a portable authored document/checkpoint. */
typedef struct BallSessionSnapshot {
    uint64_t revision, tick, seed, next_seed, descriptor_digest, state_digest, contact_sample_tick;
    double simulation_time_s, fixed_dt_s;
    char input_sha256[65], engine_sha256[65];
    bool document_dirty;
    char profile[64], coordinate_system[64], calibration_id[32];
    size_t body_count, child_count, triangle_count, contact_count;
    BallRigidBody3D bodies[BALL_SESSION_BODIES];
    BallSessionTriangle triangles[BALL_SESSION_TRIANGLES];
    BallSessionContact contacts[BALL_SESSION_CONTACTS];
    size_t tested_pairs, tested_child_pairs, raw_contacts, retained_contacts;
    size_t dropped_contacts, constraints_solved, manifold_points;
    size_t constraints_high_water, contacts_high_water;
    double maximum_penetration_m, maximum_position_correction_m;
    double maximum_kinetic_energy_j;
    uint64_t contacted_wall_mask, contacted_child_mask;
    unsigned long contact_ticks, response_ticks, first_floor_contact_tick;
    unsigned long support_candidate_ticks, sleeping_hold_ticks, sleep_entered_tick;
    bool finite_state, room_contained, direct_floor_support, floor_contact, sleeping;
} BallSessionSnapshot;
typedef struct BallSessionStatus {
    bool faulted, paused;
    BallSessionError fault;
    uint32_t failed_pass_id;
    int solver_failure;
    uint64_t attempted_tick, frame, input_clamp_count, tick_clamp_count;
    uint32_t ticks_executed, passes_executed;
    bool input_clamped, tick_clamped, single_step_consumed;
    double accumulator_s;
} BallSessionStatus;
typedef struct BallSessionCapabilities {
    double fixed_dt_s, max_frame_dt_s;
    size_t bodies, max_solver_bodies, max_pairs, max_constraints;
    size_t max_contacts, max_triangles;
    uint32_t max_ticks_per_frame;
    bool live_execution, recorded_playback, copied_readback;
} BallSessionCapabilities;

BallSessionError ball_collision_session_create(const BallSessionConfig*, BallCollisionSession**);
BallSessionError ball_collision_session_validate(const BallCollisionSession*);
/* Successful reset is paused, clears time, accumulator, pending step and faults.
 * Failed reset preserves both prior session and published snapshot. */
BallSessionError ball_collision_session_reset(BallCollisionSession*, uint64_t seed);
BallSessionError ball_collision_session_set_paused(BallCollisionSession*, bool paused);
BallSessionError ball_collision_session_request_single_step(BallCollisionSession*);
BallSessionError ball_collision_session_advance(BallCollisionSession*, double frame_dt_s);
BallSessionError ball_collision_session_step(BallCollisionSession*);
BallSessionError ball_collision_session_readback(const BallCollisionSession*, BallSessionSnapshot*);
BallSessionError ball_collision_session_status(const BallCollisionSession*, BallSessionStatus*);
/* First publication revision of the current run. Stable while ticking, and
 * local to the session lifetime, including across replay and document open. */
uint64_t ball_collision_session_run_revision(const BallCollisionSession*);
BallSessionCapabilities ball_collision_session_capabilities(void);
const char* ball_collision_session_error_name(BallSessionError);
void ball_collision_session_destroy(BallCollisionSession*);

#endif
