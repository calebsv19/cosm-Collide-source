#include "session/collision_document_internal.h"
#include <stdio.h>
#include <stdlib.h>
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
cJSON *ball_doc_experiment(const BallCollisionExperiment *e) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    PUT(o, "scene_id", cJSON_CreateString(e->scene.scene_id));
    PUT(o, "title", cJSON_CreateString(e->title));
    PUT(o, "provenance", cJSON_CreateString(e->provenance));
    PUT(o, "space", cJSON_CreateString("3d"));
    PUT(o, "unit", cJSON_CreateString("meter"));
    PUT(o, "world_scale", ball_doc_double(e->scene.world_scale));
    PUT(o, "profile", cJSON_CreateString(e->profile));
    PUT(o, "coordinate_system", cJSON_CreateString(e->coordinate_system));
    PUT(o, "solver_policy", cJSON_CreateString(e->solver_policy));
    PUT(o, "seed", ball_doc_u64(e->seed));
    PUT(o, "generation_engine_sha256", cJSON_CreateString(e->generation_engine_sha256));
    PUT(o, "generation_descriptor_digest", ball_doc_u64(e->generation_descriptor_digest));
    PUT(o, "fixed_dt_s", ball_doc_double(e->fixed_dt_s));
    PUT(o, "gravity_mps2", ball_doc_vec(e->gravity_mps2));
    cJSON *assets = cJSON_CreateArray();
    PUT(o, "assets", assets);
    for (size_t i = 0; i < BALL_EXPERIMENT_ASSETS; ++i) {
        cJSON *a = cJSON_CreateObject();
        if (!a) {
            cJSON_Delete(o);
            return NULL;
        }
        if (!cJSON_AddStringToObject(a, "relative_path", e->assets[i].relative_path) ||
            !cJSON_AddStringToObject(a, "sha256", e->assets[i].sha256) ||
            !cJSON_AddItemToArray(assets, a)) {
            cJSON_Delete(a);
            cJSON_Delete(o);
            return NULL;
        }
    }
    cJSON *bodies = cJSON_CreateArray();
    PUT(o, "bodies", bodies);
    for (size_t i = 0; i < BALL_SESSION_BODIES; ++i) {
        cJSON *b = cJSON_CreateObject();
        cJSON *initial = ball_doc_body(&e->bodies[i].initial);
        if (!b || !initial) {
            cJSON_Delete(b);
            cJSON_Delete(initial);
            cJSON_Delete(o);
            return NULL;
        }
        if (!cJSON_AddStringToObject(b, "object_id", e->bodies[i].object_id) ||
            !cJSON_AddStringToObject(b, "geometry_ref", e->bodies[i].geometry_ref) ||
            !cJSON_AddItemToObject(b, "initial", initial)) {
            cJSON_Delete(initial);
            cJSON_Delete(b);
            cJSON_Delete(o);
            return NULL;
        }
        if (!cJSON_AddItemToArray(bodies, b)) {
            cJSON_Delete(b);
            cJSON_Delete(o);
            return NULL;
        }
    }
    return o;
}
BallSessionError ball_doc_parse_experiment(const cJSON *o, BallCollisionExperiment *out) {
    static const char *const keys[] = {"scene_id",
                                       "title",
                                       "provenance",
                                       "space",
                                       "unit",
                                       "world_scale",
                                       "profile",
                                       "coordinate_system",
                                       "solver_policy",
                                       "seed",
                                       "generation_engine_sha256",
                                       "generation_descriptor_digest",
                                       "fixed_dt_s",
                                       "gravity_mps2",
                                       "assets",
                                       "bodies"};
    static const char *const asset_keys[] = {"relative_path", "sha256"};
    static const char *const body_keys[] = {"object_id", "geometry_ref", "initial"};
    BallCollisionExperiment e = {0};
    char space[16], unit[16];
    core_scene_root_contract_init(&e.scene);
    if (!ball_doc_keys(o, keys, 16) ||
        !ball_doc_string(o, "scene_id", e.scene.scene_id, sizeof(e.scene.scene_id)) ||
        !ball_doc_string(o, "title", e.title, sizeof(e.title)) ||
        !ball_doc_string(o, "provenance", e.provenance, sizeof(e.provenance)) ||
        !ball_doc_string(o, "space", space, sizeof(space)) || strcmp(space, "3d") ||
        !ball_doc_string(o, "unit", unit, sizeof(unit)) || strcmp(unit, "meter") ||
        !ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(o, "world_scale"),
                              &e.scene.world_scale) ||
        !ball_doc_string(o, "profile", e.profile, sizeof(e.profile)) ||
        !ball_doc_string(o, "coordinate_system", e.coordinate_system,
                         sizeof(e.coordinate_system)) ||
        !ball_doc_string(o, "solver_policy", e.solver_policy, sizeof(e.solver_policy)) ||
        !ball_doc_read_u64(cJSON_GetObjectItemCaseSensitive(o, "seed"), &e.seed) ||
        !ball_doc_string(o, "generation_engine_sha256", e.generation_engine_sha256,
                         sizeof(e.generation_engine_sha256)) ||
        !ball_doc_read_u64(cJSON_GetObjectItemCaseSensitive(o, "generation_descriptor_digest"),
                           &e.generation_descriptor_digest) ||
        !ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(o, "fixed_dt_s"), &e.fixed_dt_s) ||
        !ball_doc_read_vec(cJSON_GetObjectItemCaseSensitive(o, "gravity_mps2"), &e.gravity_mps2))
        return BALL_SESSION_CORRUPT;
    e.scene.space_mode_default = e.scene.space_mode_intent = CORE_SCENE_SPACE_MODE_3D;
    e.scene.unit_kind = CORE_UNIT_METER;
    const cJSON *assets = cJSON_GetObjectItemCaseSensitive(o, "assets");
    const cJSON *bodies = cJSON_GetObjectItemCaseSensitive(o, "bodies");
    if (!cJSON_IsArray(assets) || cJSON_GetArraySize(assets) != BALL_EXPERIMENT_ASSETS ||
        !cJSON_IsArray(bodies) || cJSON_GetArraySize(bodies) != BALL_SESSION_BODIES)
        return BALL_SESSION_CORRUPT;
    size_t i = 0;
    for (const cJSON *a = assets->child; a; a = a->next, ++i)
        if (!ball_doc_keys(a, asset_keys, 2) ||
            !ball_doc_string(a, "relative_path", e.assets[i].relative_path,
                             sizeof(e.assets[i].relative_path)) ||
            !ball_doc_string(a, "sha256", e.assets[i].sha256, sizeof(e.assets[i].sha256)))
            return BALL_SESSION_CORRUPT;
    i = 0;
    for (const cJSON *b = bodies->child; b; b = b->next, ++i)
        if (!ball_doc_keys(b, body_keys, 3) ||
            !ball_doc_string(b, "object_id", e.bodies[i].object_id,
                             sizeof(e.bodies[i].object_id)) ||
            !ball_doc_string(b, "geometry_ref", e.bodies[i].geometry_ref,
                             sizeof(e.bodies[i].geometry_ref)) ||
            !ball_doc_read_body(cJSON_GetObjectItemCaseSensitive(b, "initial"),
                                &e.bodies[i].initial))
            return BALL_SESSION_CORRUPT;
    BallSessionError error = ball_collision_experiment_validate(&e);
    if (error)
        return error;
    *out = e;
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_experiment_identity(const BallCollisionExperiment *e,
                                                    char sha[65]) {
    BallSessionError error = ball_collision_experiment_validate(e);
    if (error)
        return error;
    cJSON *n = ball_doc_experiment(e);
    if (!n)
        return BALL_SESSION_ALLOCATION;
    error = ball_doc_hash(n, sha);
    cJSON_Delete(n);
    return error;
}
BallSessionError ball_collision_experiment_write(const char *path,
                                                 const BallCollisionExperiment *e) {
    char sha[65];
    BallSessionError error = ball_collision_experiment_identity(e, sha);
    if (error)
        return error;
    cJSON *root = cJSON_CreateObject();
    cJSON *doc = ball_doc_experiment(e);
    if (!root || !doc) {
        cJSON_Delete(root);
        cJSON_Delete(doc);
        return BALL_SESSION_ALLOCATION;
    }
    if (!cJSON_AddStringToObject(root, "schema", BALL_EXPERIMENT_SCHEMA) ||
        !cJSON_AddStringToObject(root, "input_sha256", sha) ||
        !cJSON_AddItemToObject(root, "experiment", doc)) {
        cJSON_Delete(doc);
        cJSON_Delete(root);
        return BALL_SESSION_ALLOCATION;
    }
    error = ball_doc_write_json(path, root);
    cJSON_Delete(root);
    return error;
}
BallSessionError ball_doc_parse_authored(const cJSON *n, BallCollisionExperiment *out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSessionError error = BALL_SESSION_OK;
    static const char *const keys[] = {"schema", "input_sha256", "experiment"};
    char schema[64], expected[65], actual[65];
    BallCollisionExperiment e;
    if (!ball_doc_string(n, "schema", schema, sizeof(schema)))
        error = BALL_SESSION_CORRUPT;
    else if (strcmp(schema, BALL_EXPERIMENT_SCHEMA))
        error = BALL_SESSION_UNSUPPORTED_DOCUMENT;
    else if (!ball_doc_keys(n, keys, 3) ||
             !ball_doc_string(n, "input_sha256", expected, sizeof(expected)))
        error = BALL_SESSION_CORRUPT;
    else
        error = ball_doc_parse_experiment(cJSON_GetObjectItemCaseSensitive(n, "experiment"), &e);
    if (!error)
        error = ball_collision_experiment_identity(&e, actual);
    if (!error && strcmp(actual, expected))
        error = BALL_SESSION_CORRUPT;
    if (!error)
        *out = e;
    return error;
}
BallSessionError ball_collision_experiment_read(const char *path, BallCollisionExperiment *out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    cJSON *n = NULL;
    BallSessionError e = ball_doc_load_json(path, &n);
    if (!e)
        e = ball_doc_parse_authored(n, out);
    cJSON_Delete(n);
    return e;
}
