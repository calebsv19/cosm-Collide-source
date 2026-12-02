#include "session/collision_document_internal.h"
#include <string.h>
#define PUT(o, k, v)                                                                               \
    do {                                                                                           \
        cJSON *n = (v);                                                                            \
        if (!n || !cJSON_AddItemToObject(o, k, n)) {                                               \
            cJSON_Delete(n);                                                                       \
            cJSON_Delete(o);                                                                       \
            return NULL;                                                                           \
        }                                                                                          \
    } while (0)
#define U(o, k, v) PUT(o, k, ball_doc_u64(v))
#define D(o, k, v) PUT(o, k, ball_doc_double(v))
#define B(o, k, v) PUT(o, k, cJSON_CreateBool(v))
static cJSON *cadence(const CoreSimLoopState *s) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    U(o, "tick", s->tick_index);
    U(o, "frame", s->frame_index);
    D(o, "time_s", s->simulation_time_seconds);
    D(o, "accumulator_s", s->accumulator_seconds);
    B(o, "paused", s->paused);
    B(o, "pending_step", s->single_step_requested);
    return o;
}
static cJSON *status(const BallSessionStatus *s) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    U(o, "ticks_executed", s->ticks_executed);
    U(o, "passes_executed", s->passes_executed);
    U(o, "input_clamp_count", s->input_clamp_count);
    U(o, "tick_clamp_count", s->tick_clamp_count);
    B(o, "input_clamped", s->input_clamped);
    B(o, "tick_clamped", s->tick_clamped);
    B(o, "single_step_consumed", s->single_step_consumed);
    return o;
}
cJSON *ball_doc_checkpoint(const BallCheckpointRecord *r) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    PUT(o, "schema", cJSON_CreateString(BALL_CHECKPOINT_SCHEMA));
    PUT(o, "method", cJSON_CreateString(BALL_CHECKPOINT_METHOD));
    PUT(o, "experiment", ball_doc_experiment(&r->experiment));
    PUT(o, "input_sha256", cJSON_CreateString(r->input_sha256));
    PUT(o, "engine_sha256", cJSON_CreateString(r->engine_sha256));
    PUT(o, "state_sha256", cJSON_CreateString(r->state_sha256));
    PUT(o, "cadence", cadence(&r->loop));
    PUT(o, "status", status(&r->status));
    U(o, "revision", r->revision);
    B(o, "dirty", r->dirty);
    return o;
}
static bool boolean(const cJSON *o, const char *k, bool *value) {
    const cJSON *n = cJSON_GetObjectItemCaseSensitive(o, k);
    if (!cJSON_IsBool(n))
        return false;
    *value = cJSON_IsTrue(n);
    return true;
}
static bool digest(const cJSON *o, const char *k, char out[65]) {
    if (!ball_doc_string(o, k, out, 65) || strlen(out) != 64)
        return false;
    for (size_t i = 0; i < 64; ++i)
        if (!((out[i] >= '0' && out[i] <= '9') || (out[i] >= 'a' && out[i] <= 'f')))
            return false;
    return true;
}
BallSessionError ball_doc_parse_checkpoint(const cJSON *o, BallCheckpointRecord *out) {
    static const char *const keys[] = {
        "schema",  "method", "experiment", "input_sha256", "engine_sha256",    "state_sha256",
        "cadence", "status", "revision",   "dirty",        "checkpoint_sha256"};
    static const char *const loop_keys[] = {"tick",          "frame",  "time_s",
                                            "accumulator_s", "paused", "pending_step"};
    static const char *const status_keys[] = {
        "ticks_executed", "passes_executed", "input_clamp_count",   "tick_clamp_count",
        "input_clamped",  "tick_clamped",    "single_step_consumed"};
    BallCheckpointRecord r = {0};
    char schema[64], method[64], expected[65], actual[65];
    uint64_t ticks, passes;
    const cJSON *c = cJSON_GetObjectItemCaseSensitive(o, "cadence");
    const cJSON *s = cJSON_GetObjectItemCaseSensitive(o, "status");
    if (!ball_doc_string(o, "schema", schema, sizeof(schema)) ||
        !ball_doc_string(o, "method", method, sizeof(method)))
        return BALL_SESSION_CORRUPT;
    if (strcmp(schema, BALL_CHECKPOINT_SCHEMA) || strcmp(method, BALL_CHECKPOINT_METHOD))
        return BALL_SESSION_UNSUPPORTED_DOCUMENT;
    if (!ball_doc_keys(o, keys, 11) || !digest(o, "input_sha256", r.input_sha256) ||
        !digest(o, "engine_sha256", r.engine_sha256) ||
        !digest(o, "state_sha256", r.state_sha256) || !digest(o, "checkpoint_sha256", expected) ||
        !ball_doc_keys(c, loop_keys, 6) || !ball_doc_keys(s, status_keys, 7))
        return BALL_SESSION_CORRUPT;
    BallSessionError e =
        ball_doc_parse_experiment(cJSON_GetObjectItemCaseSensitive(o, "experiment"), &r.experiment);
    if (e)
        return e;
#define UREAD(obj, k, v) ball_doc_read_u64(cJSON_GetObjectItemCaseSensitive(obj, k), &v)
#define DREAD(obj, k, v) ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(obj, k), &v)
    if (!UREAD(o, "revision", r.revision) || !boolean(o, "dirty", &r.dirty) ||
        !UREAD(c, "tick", r.loop.tick_index) || !UREAD(c, "frame", r.loop.frame_index) ||
        !DREAD(c, "time_s", r.loop.simulation_time_seconds) ||
        !DREAD(c, "accumulator_s", r.loop.accumulator_seconds) ||
        !boolean(c, "paused", &r.loop.paused) ||
        !boolean(c, "pending_step", &r.loop.single_step_requested) ||
        !UREAD(s, "ticks_executed", ticks) || !UREAD(s, "passes_executed", passes) ||
        !UREAD(s, "input_clamp_count", r.status.input_clamp_count) ||
        !UREAD(s, "tick_clamp_count", r.status.tick_clamp_count) ||
        !boolean(s, "input_clamped", &r.status.input_clamped) ||
        !boolean(s, "tick_clamped", &r.status.tick_clamped) ||
        !boolean(s, "single_step_consumed", &r.status.single_step_consumed))
        return BALL_SESSION_CORRUPT;
#undef UREAD
#undef DREAD
    if (r.loop.tick_index > BALL_CHECKPOINT_MAX_TICKS)
        return BALL_SESSION_LIMIT;
    if (!r.revision || r.loop.frame_index < (r.loop.tick_index + 23) / 24 ||
        r.loop.simulation_time_seconds < 0 || r.loop.accumulator_seconds < 0 ||
        r.loop.accumulator_seconds > 1 || (r.loop.paused && r.loop.accumulator_seconds != 0) ||
        (!r.loop.paused && r.loop.single_step_requested) || ticks > 24 || passes != ticks * 2 ||
        r.status.input_clamp_count > r.loop.frame_index ||
        r.status.tick_clamp_count > r.loop.frame_index)
        return BALL_SESSION_CORRUPT;
    r.loop.policy = (CoreSimStepPolicy){BALL_SESSION_FIXED_DT, BALL_SESSION_MAX_TICKS, false};
    r.status.frame = r.loop.frame_index;
    r.status.paused = r.loop.paused;
    r.status.accumulator_s = r.loop.accumulator_seconds;
    r.status.ticks_executed = (uint32_t)ticks;
    r.status.passes_executed = (uint32_t)passes;
    e = ball_collision_experiment_identity(&r.experiment, actual);
    if (e)
        return e;
    if (strcmp(actual, r.input_sha256))
        return BALL_SESSION_CORRUPT;
    cJSON *canonical = ball_doc_checkpoint(&r);
    if (!canonical)
        return BALL_SESSION_ALLOCATION;
    e = ball_doc_hash(canonical, actual);
    cJSON_Delete(canonical);
    if (e)
        return e;
    if (strcmp(expected, actual))
        return BALL_SESSION_CORRUPT;
    *out = r;
    return BALL_SESSION_OK;
}
