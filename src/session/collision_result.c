#include "session/collision_document_internal.h"
#include <stdlib.h>
#define PUT(o, k, v)                                                                               \
    do {                                                                                           \
        cJSON *n = (v);                                                                            \
        if (!n || !cJSON_AddItemToObject(o, k, n)) {                                               \
            cJSON_Delete(n);                                                                       \
            cJSON_Delete(o);                                                                       \
            return NULL;                                                                           \
        }                                                                                          \
    } while (0)
static cJSON *result(const BallCollisionSession *s, const BallSessionSnapshot *p) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    PUT(o, "schema", cJSON_CreateString(BALL_RESULT_SCHEMA));
    PUT(o, "scene_id", cJSON_CreateString(s->experiment->scene.scene_id));
    PUT(o, "profile", cJSON_CreateString(p->profile));
    PUT(o, "coordinate_system", cJSON_CreateString(p->coordinate_system));
    PUT(o, "unit", cJSON_CreateString("meter"));
    PUT(o, "seed", ball_doc_u64(p->seed));
    PUT(o, "input_sha256", cJSON_CreateString(p->input_sha256));
    PUT(o, "engine_sha256", cJSON_CreateString(p->engine_sha256));
    PUT(o, "revision", ball_doc_u64(p->revision));
    PUT(o, "tick", ball_doc_u64(p->tick));
    PUT(o, "time_s", ball_doc_double(p->simulation_time_s));
    PUT(o, "faulted", cJSON_CreateBool(s->status.faulted));
    PUT(o, "fault", cJSON_CreateString(ball_collision_session_error_name(s->status.fault)));
    cJSON *bodies = cJSON_CreateArray();
    PUT(o, "body_states", bodies);
    for (size_t i = 0; i < p->body_count; ++i) {
        cJSON *b = cJSON_CreateObject();
        cJSON *body = ball_doc_body(&p->bodies[i]);
        if (!b || !body ||
            !cJSON_AddStringToObject(b, "object_id", s->experiment->bodies[i].object_id) ||
            !cJSON_AddStringToObject(b, "geometry_ref", s->experiment->bodies[i].geometry_ref) ||
            !cJSON_AddItemToObject(b, "state", body)) {
            cJSON_Delete(body);
            cJSON_Delete(b);
            cJSON_Delete(o);
            return NULL;
        }
        if (!b || !cJSON_AddItemToArray(bodies, b)) {
            cJSON_Delete(b);
            cJSON_Delete(o);
            return NULL;
        }
    }
    PUT(o, "contact_sample_tick", ball_doc_u64(p->contact_sample_tick));
    PUT(o, "max_penetration_m", ball_doc_double(p->maximum_penetration_m));
    PUT(o, "max_correction_m", ball_doc_double(p->maximum_position_correction_m));
    PUT(o, "sleeping", cJSON_CreateBool(p->sleeping));
    PUT(o, "direct_floor_support", cJSON_CreateBool(p->direct_floor_support));
    return o;
}
BallSessionError ball_collision_session_write_result(const BallCollisionSession *s,
                                                     const char *path) {
    if (!s)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSessionSnapshot *p = calloc(1, sizeof(*p));
    if (!p)
        return BALL_SESSION_ALLOCATION;
    BallSessionError e = ball_collision_session_readback(s, p);
    cJSON *n = e ? NULL : result(s, p);
    free(p);
    if (!e && !n)
        e = BALL_SESSION_ALLOCATION;
    if (!e)
        e = ball_doc_write_json(path, n);
    cJSON_Delete(n);
    return e;
}
BallSessionError ball_collision_result_validate_current(const BallCollisionSession *s,
                                                        const char *path) {
    if (!s)
        return BALL_SESSION_INVALID_ARGUMENT;
    cJSON *saved = NULL;
    BallSessionError e = ball_doc_load_json(path, &saved);
    if (e)
        return e;
    BallSessionSnapshot *p = calloc(1, sizeof(*p));
    cJSON *current = NULL;
    if (!p)
        e = BALL_SESSION_ALLOCATION;
    else {
        e = ball_collision_session_readback(s, p);
        if (!e) {
            current = result(s, p);
            if (!current)
                e = BALL_SESSION_ALLOCATION;
        }
    }
    if (!e && !cJSON_Compare(saved, current, true))
        e = BALL_SESSION_STALE_RESULT;
    free(p);
    cJSON_Delete(saved);
    cJSON_Delete(current);
    return e;
}
