#include "session/collision_document_internal.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static BallSessionError usable(const BallCollisionSession* s) {
    if (!s || !s->domain || !s->committed || !s->staging)
        return BALL_SESSION_INVALID_ARGUMENT;
    return s->status.faulted ? BALL_SESSION_FAULTED : BALL_SESSION_OK;
}
static bool fail(BallCollisionSession* s, BallSessionError error,
                 uint32_t pass, const CoreSimTickContext* tick,
                 CoreSimPassOutcome* out) {
    s->status.faulted = true;
    s->status.fault = error;
    s->status.failed_pass_id = pass;
    s->status.attempted_tick = tick->tick_index + 1;
    s->status.solver_failure = s->domain->latest_step.failure;
    out->status = CORE_SIM_STATUS_PASS_FAILED;
    out->message = ball_collision_session_error_name(error);
    return false;
}
/* One real domain operation owns gravity/integration, contact solve and sleep.
 * Do not split descriptive sub-stages into pretend independent solvers. */
static bool solve_pass(void* context, const CoreSimTickContext* tick,
                       CoreSimPassOutcome* out) {
    BallCollisionSession* s = context;
    if (s->committed->revision == UINT64_MAX || s->loop.frame_index == UINT64_MAX)
        return fail(s, BALL_SESSION_LIMIT, 1, tick, out);
    if (!ball_rigid_seeded_compound_room_3d_step(s->domain)) {
        const bool capacity = s->domain->capacity_pressure ||
            s->domain->latest_step.capacity_pressure ||
            s->domain->latest_step.failure == BALL_RIGID3D_COMPOUND_WORLD_FAILURE_PAIR_CAPACITY ||
            s->domain->latest_step.failure == BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY;
        return fail(s, capacity ? BALL_SESSION_CAPACITY : BALL_SESSION_SOLVER_FAILED, 1, tick, out);
    }
#ifdef BALL_SESSION_TESTING
    /* Test-only rejection after a real native tick mutated the domain. */
    if (s->injected_failure == 2 &&
        (!s->injected_failure_after_tick || s->domain->frame == s->injected_failure_after_tick)) {
        s->domain->capacity_pressure = true;
        s->domain->latest_step.failure = BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY;
    }
#endif
    return true;
}
static bool publish_pass(void* context, const CoreSimTickContext* tick,
                         CoreSimPassOutcome* out) {
    BallCollisionSession* s = context;
    if (s->domain->capacity_pressure)
        return fail(s, BALL_SESSION_CAPACITY, 2, tick, out);
#ifdef BALL_SESSION_TESTING
    if (s->injected_failure == 1 &&
        (!s->injected_failure_after_tick || s->domain->frame == s->injected_failure_after_tick))
        return fail(s, BALL_SESSION_PUBLICATION_FAILED, 2, tick, out);
#endif
    if (s->domain->frame != tick->tick_index + 1 ||
        !ball_session_snapshot_build(s->domain, s->committed->revision + 1,
            tick->simulation_time_seconds + tick->dt_seconds, s->committed, s->staging))
        return fail(s, BALL_SESSION_PUBLICATION_FAILED, 2, tick, out);
    BallSessionSnapshot* old = s->committed;
    s->committed = s->staging;
    s->staging = old;
    return true;
}
static const CoreSimPassDescriptor passes[] = {
    {1, "native_compound_gravity_solve", solve_pass},
    {2, "validate_and_publish_snapshot", publish_pass}
};

BallSessionError ball_collision_session_create(const BallSessionConfig* c,
                                               BallCollisionSession** output) {
    if (!output) return BALL_SESSION_INVALID_ARGUMENT;
    *output = NULL;
    if (!c || !c->asset_root || !c->asset_root[0] || !c->profile)
        return BALL_SESSION_INVALID_ARGUMENT;
    if (strcmp(c->profile, BALL_COLLISION_SESSION_PROFILE))
        return BALL_SESSION_UNSUPPORTED_PROFILE;
    if (strlen(c->asset_root) >= sizeof(((BallRigidSeededCompoundRoomState3D*)0)->asset_root))
        return BALL_SESSION_INVALID_ARGUMENT;
    BallCollisionSession* s = calloc(1, sizeof(*s));
    if (!s) return BALL_SESSION_ALLOCATION;
    s->experiment = calloc(1, sizeof(*s->experiment));
    s->document_dirty = true;
    s->domain = calloc(1, sizeof(*s->domain));
    s->committed = calloc(1, sizeof(*s->committed));
    s->staging = calloc(1, sizeof(*s->staging));
    if (!s->domain || !s->committed || !s->staging || !s->experiment) {
        ball_collision_session_destroy(s); return BALL_SESSION_ALLOCATION;
    }
    const CoreSimStepPolicy policy = {BALL_SESSION_FIXED_DT, BALL_SESSION_MAX_TICKS, false};
    core_sim_loop_init(&s->loop, &policy);
    s->status.paused = true;
    if (!ball_rigid_seeded_compound_room_3d_init_for_profile(c->asset_root, c->profile, c->seed, s->domain)) {
        ball_collision_session_destroy(s); return BALL_SESSION_INITIALIZATION;
    }
    BallSessionError document_error = ball_experiment_from_domain(s->domain, s->experiment);
    if (!document_error) document_error = ball_collision_experiment_identity(s->experiment, s->input_sha256);
    if (document_error) { ball_collision_session_destroy(s); return document_error; }
    if (!ball_session_snapshot_build(s->domain, 1, 0, NULL, s->committed)) {
        ball_collision_session_destroy(s); return BALL_SESSION_CAPACITY;
    }
    s->run_revision = s->committed->revision;
    *output = s;
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_validate(const BallCollisionSession* s) {
    BallSessionError e = usable(s);
    if (e != BALL_SESSION_OK) return e;
    return ball_rigid_seeded_compound_room_3d_validate(s->domain) &&
        s->committed->tick == s->loop.tick_index ? BALL_SESSION_OK : BALL_SESSION_SOLVER_FAILED;
}
BallSessionError ball_collision_session_reset(BallCollisionSession* s, uint64_t seed) {
    if (!s || !s->domain) return BALL_SESSION_INVALID_ARGUMENT;
    if (s->committed->revision == UINT64_MAX) return BALL_SESSION_LIMIT;
    const BallSessionConfig config = {s->domain->asset_root, BALL_COLLISION_SESSION_PROFILE, seed};
    BallCollisionSession* replacement = NULL;
    BallSessionError e = seed == s->experiment->seed
        ? ball_collision_experiment_create_session(s->domain->asset_root, s->experiment, &replacement)
        : ball_collision_session_create(&config, &replacement);
    if (e != BALL_SESSION_OK) return e;
    if (seed != s->experiment->seed) {
        replacement->experiment->scene = s->experiment->scene;
        memcpy(replacement->experiment->title, s->experiment->title, sizeof(s->experiment->title));
        e = ball_collision_experiment_identity(replacement->experiment, replacement->input_sha256);
        if (e) { ball_collision_session_destroy(replacement); return e; }
    }
    replacement->document_dirty = seed == s->experiment->seed ? s->document_dirty : true;
    replacement->committed->revision = s->committed->revision + 1;
    ball_session_replace_owned(s, replacement);
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_set_paused(BallCollisionSession* s, bool paused) {
    BallSessionError e = usable(s); if (e) return e;
    core_sim_loop_set_paused(&s->loop, paused);
    s->status.paused = paused;
    s->status.accumulator_s = s->loop.accumulator_seconds;
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_request_single_step(BallCollisionSession* s) {
    BallSessionError e = usable(s); if (e) return e;
    if (!s->loop.paused) return BALL_SESSION_INVALID_ARGUMENT;
    core_sim_loop_request_single_step(&s->loop);
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_advance(BallCollisionSession* s, double dt) {
    BallSessionError e = usable(s); if (e) return e;
    if (!isfinite(dt) || dt < 0) return BALL_SESSION_INVALID_ARGUMENT;
    if (s->loop.frame_index == UINT64_MAX) return BALL_SESSION_LIMIT;
    s->status.input_clamped = dt > BALL_SESSION_MAX_FRAME_DT;
    if (s->status.input_clamped) { dt = BALL_SESSION_MAX_FRAME_DT; ++s->status.input_clamp_count; }
    const CoreSimPassOrder order = {passes, 2};
    const CoreSimFrameRequest request = {dt, s, &order};
    const CoreSimFrameOutcome outcome = core_sim_loop_advance(&s->loop, &request);
    s->status.frame = s->loop.frame_index;
    s->status.ticks_executed = outcome.ticks_executed;
    s->status.passes_executed = outcome.passes_executed;
    s->status.tick_clamped = outcome.max_tick_clamp_hit;
    s->status.tick_clamp_count += outcome.max_tick_clamp_hit ? 1u : 0u;
    s->status.single_step_consumed = outcome.single_step_consumed;
    s->status.accumulator_s = s->loop.accumulator_seconds;
    if (s->status.faulted) {
        e = s->status.fault;
        core_sim_loop_set_paused(&s->loop, true);
        s->loop.single_step_requested = false;
        s->status.paused = true;
        s->status.accumulator_s = 0;
        return e;
    }
    return outcome.status == CORE_SIM_STATUS_OK ? BALL_SESSION_OK : BALL_SESSION_SOLVER_FAILED;
}
BallSessionError ball_collision_session_step(BallCollisionSession* s) {
    BallSessionError e = ball_collision_session_set_paused(s, true);
    if (e) return e;
    e = ball_collision_session_request_single_step(s);
    return e ? e : ball_collision_session_advance(s, 0);
}
BallSessionError ball_collision_session_readback(const BallCollisionSession* s, BallSessionSnapshot* out) {
    if (!s || !s->committed || !out) return BALL_SESSION_INVALID_ARGUMENT;
    memcpy(out, s->committed, sizeof(*out));
    memcpy(out->input_sha256, s->input_sha256, sizeof(out->input_sha256));
    snprintf(out->engine_sha256, sizeof(out->engine_sha256), "%s", ball_collision_session_engine_identity());
    out->document_dirty = s->document_dirty;
    return BALL_SESSION_OK; /* Last valid snapshot remains readable after fault. */
}
uint64_t ball_collision_session_run_revision(const BallCollisionSession* s) {
    return s ? s->run_revision : 0;
}
BallSessionError ball_collision_session_status(const BallCollisionSession* s, BallSessionStatus* out) {
    if (!s || !out) return BALL_SESSION_INVALID_ARGUMENT;
    *out = s->status; return BALL_SESSION_OK;
}
BallSessionCapabilities ball_collision_session_capabilities(void) {
    const BallSessionCapabilities c = {BALL_SESSION_FIXED_DT, BALL_SESSION_MAX_FRAME_DT,
        BALL_SESSION_BODIES, BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES,
        BALL_RIGID3D_COMPOUND_WORLD_MAX_PAIRS, BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS,
        BALL_SESSION_CONTACTS, BALL_SESSION_TRIANGLES, BALL_SESSION_MAX_TICKS, true, false, true};
    return c;
}
const char* ball_collision_session_error_name(BallSessionError e) {
    switch (e) {
        case BALL_SESSION_OK: return "ok";
        case BALL_SESSION_INVALID_ARGUMENT: return "invalid_argument";
        case BALL_SESSION_UNSUPPORTED_PROFILE: return "unsupported_profile";
        case BALL_SESSION_ALLOCATION: return "allocation_failed";
        case BALL_SESSION_INITIALIZATION: return "initialization_failed";
        case BALL_SESSION_SOLVER_FAILED: return "solver_failed";
        case BALL_SESSION_CAPACITY: return "capacity_exceeded";
        case BALL_SESSION_PUBLICATION_FAILED: return "publication_failed";
        case BALL_SESSION_FAULTED: return "faulted_reset_required";
        case BALL_SESSION_IO: return "io_failed";
        case BALL_SESSION_CORRUPT: return "corrupt_document";
        case BALL_SESSION_UNSUPPORTED_DOCUMENT: return "unsupported_document";
        case BALL_SESSION_DEPENDENCY_MISSING: return "dependency_missing";
        case BALL_SESSION_DEPENDENCY_CHANGED: return "dependency_changed";
        case BALL_SESSION_STALE_REVISION: return "stale_revision";
        case BALL_SESSION_EDIT_REQUIRES_PAUSE: return "edit_requires_pause";
        case BALL_SESSION_ENGINE_MISMATCH: return "checkpoint_engine_mismatch";
        case BALL_SESSION_RECONSTRUCTION_MISMATCH: return "checkpoint_reconstruction_mismatch";
        case BALL_SESSION_LIMIT: return "document_or_replay_limit";
        case BALL_SESSION_STALE_RESULT: return "stale_result";
        default: return "unknown_error";
    }
}
void ball_collision_session_destroy(BallCollisionSession* s) {
    if (!s) return;
    ball_rigid_seeded_compound_room_3d_free(s->domain);
    free(s->domain); free(s->committed); free(s->staging); free(s->experiment); free(s);
}
