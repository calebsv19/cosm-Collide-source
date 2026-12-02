#include "session/collision_document_internal.h"
#include <stdlib.h>
#include <string.h>
static BallSessionError current_checkpoint(const BallCollisionSession *s, cJSON **out) {
    *out = NULL;
    if (!s)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSessionError e = ball_collision_session_validate(s);
    if (e)
        return e;
    if (s->loop.tick_index > BALL_CHECKPOINT_MAX_TICKS)
        return BALL_SESSION_LIMIT;
    if (strlen(ball_collision_session_engine_identity()) != 64)
        return BALL_SESSION_ENGINE_MISMATCH;
    BallCheckpointRecord r = {0};
    r.experiment = *s->experiment;
    r.loop = s->loop;
    r.status = s->status;
    r.revision = s->committed->revision;
    r.dirty = s->document_dirty;
    memcpy(r.input_sha256, s->input_sha256, 65);
    memcpy(r.engine_sha256, ball_collision_session_engine_identity(), 65);
    e = ball_session_state_fingerprint(s, r.state_sha256);
    if (e)
        return e;
    cJSON *n = ball_doc_checkpoint(&r);
    if (!n)
        return BALL_SESSION_ALLOCATION;
    char sha[65];
    e = ball_doc_hash(n, sha);
    if (!e && !cJSON_AddStringToObject(n, "checkpoint_sha256", sha))
        e = BALL_SESSION_ALLOCATION;
    if (!e) *out = n; else cJSON_Delete(n);
    return e;
}
BallSessionError ball_collision_session_save_checkpoint(const BallCollisionSession *s, const char *path) {
    cJSON *n = NULL; BallSessionError e = current_checkpoint(s, &n);
    if (!e) e = ball_doc_write_json(path, n);
    cJSON_Delete(n); return e;
}
BallSessionError ball_collision_checkpoint_validate_current(const BallCollisionSession *s, const char *path) {
    cJSON *saved = NULL, *current = NULL;
    BallSessionError e = ball_doc_load_json(path, &saved);
    if (!e) e = current_checkpoint(s, &current);
    if (!e && !cJSON_Compare(saved, current, true)) e = BALL_SESSION_RECONSTRUCTION_MISMATCH;
    cJSON_Delete(saved); cJSON_Delete(current); return e;
}
static BallSessionError restore(const char *root, const BallCheckpointRecord *r,
                                BallCollisionSession **out) {
    if (strcmp(r->engine_sha256, ball_collision_session_engine_identity()))
        return BALL_SESSION_ENGINE_MISMATCH;
    BallCollisionSession *s = NULL;
    BallSessionError e = ball_collision_experiment_create_session(root, &r->experiment, &s);
    /* Native domain depends on tick/input, not host batching. Real passes rebuild
     * geometry ownership, body references, cache generations/impulses and sleep. */
    for (uint64_t i = 0; !e && i < r->loop.tick_index; ++i)
        e = ball_collision_session_step(s);
    if (!e && s->loop.simulation_time_seconds != r->loop.simulation_time_seconds)
        e = BALL_SESSION_RECONSTRUCTION_MISMATCH;
    char sha[65];
    if (!e)
        e = ball_session_state_fingerprint(s, sha);
    if (!e && strcmp(sha, r->state_sha256))
        e = BALL_SESSION_RECONSTRUCTION_MISMATCH;
    if (e) {
        ball_collision_session_destroy(s);
        return e;
    }
    s->loop = r->loop;
    s->status = r->status;
    s->committed->revision = r->revision;
    s->document_dirty = r->dirty;
    *out = s;
    return BALL_SESSION_OK;
}
bool ball_collision_document_loaded_authored(const BallCollisionSession *s) {
    return s && s->loaded_authored_document;
}
BallSessionError ball_collision_document_load(const char *root, const char *path,
                                              BallCollisionSession **out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    *out = NULL;
    cJSON *n = NULL;
    BallSessionError e = ball_doc_load_json(path, &n);
    if (e)
        return e;
    char schema[64];
    if (!ball_doc_string(n, "schema", schema, sizeof(schema)))
        e = BALL_SESSION_CORRUPT;
    else if (!strcmp(schema, BALL_EXPERIMENT_SCHEMA)) {
        BallCollisionExperiment doc;
        e = ball_doc_parse_authored(n, &doc);
        if (!e)
            e = ball_collision_experiment_create_session(root, &doc, out);
        if (!e)
            (*out)->loaded_authored_document = true;
    } else if (!strcmp(schema, BALL_CHECKPOINT_SCHEMA)) {
        BallCheckpointRecord *r = calloc(1, sizeof(*r));
        if (!r)
            e = BALL_SESSION_ALLOCATION;
        else {
            e = ball_doc_parse_checkpoint(n, r);
            if (!e)
                e = restore(root, r, out);
            free(r);
        }
    } else
        e = BALL_SESSION_UNSUPPORTED_DOCUMENT;
    cJSON_Delete(n);
    return e;
}
BallSessionError ball_collision_document_replace(BallCollisionSession *s, uint64_t revision,
                                                 const char *path) {
    if (!s)
        return BALL_SESSION_INVALID_ARGUMENT;
    if (revision != s->committed->revision)
        return BALL_SESSION_STALE_REVISION;
    if (s->committed->revision == UINT64_MAX)
        return BALL_SESSION_LIMIT;
    BallCollisionSession *replacement = NULL;
    BallSessionError e = ball_collision_document_load(s->domain->asset_root, path, &replacement);
    if (e)
        return e;
    replacement->committed->revision = s->committed->revision + 1;
    ball_session_replace_owned(s, replacement);
    return BALL_SESSION_OK;
}
