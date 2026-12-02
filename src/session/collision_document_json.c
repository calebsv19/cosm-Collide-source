#include "session/collision_document_internal.h"
#include "data/bounded_json.h"
#include "physics/collision3d/collision_representation_digest_3d.h"
#include "core_io.h"
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool ball_doc_keys(const cJSON *o, const char *const *keys, size_t count) {
    if (!cJSON_IsObject(o))
        return false;
    size_t n = 0;
    for (const cJSON *c = o->child; c; c = c->next) {
        bool found = false;
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(c->string, keys[i]))
                found = true;
        if (!found)
            return false;
        for (const cJSON *d = c->next; d; d = d->next)
            if (!strcmp(c->string, d->string))
                return false;
        ++n;
    }
    return n == count;
}
bool ball_doc_string(const cJSON *o, const char *key, char *out, size_t cap) {
    const cJSON *n = cJSON_GetObjectItemCaseSensitive(o, key);
    if (!cJSON_IsString(n) || !n->valuestring || strlen(n->valuestring) >= cap ||
        !ball_json_utf8(n->valuestring))
        return false;
    memcpy(out, n->valuestring, strlen(n->valuestring) + 1);
    return true;
}
cJSON *ball_doc_u64(uint64_t value) {
    char b[32];
    snprintf(b, sizeof(b), "%" PRIu64, value);
    return cJSON_CreateString(b);
}
bool ball_doc_read_u64(const cJSON *n, uint64_t *out) {
    if (!cJSON_IsString(n) || !n->valuestring || !n->valuestring[0])
        return false;
    const char *p = n->valuestring;
    if (p[0] == '0' && p[1])
        return false;
    uint64_t value = 0;
    for (; *p; ++p) {
        if (*p < '0' || *p > '9' || value > (UINT64_MAX - (unsigned)(*p - '0')) / 10)
            return false;
        value = value * 10 + (unsigned)(*p - '0');
    }
    *out = value;
    return true;
}
cJSON *ball_doc_double(double value) {
    uint64_t bits = 0;
    char b[17];
    if (sizeof(value) != sizeof(bits) || !isfinite(value))
        return NULL;
    memcpy(&bits, &value, sizeof(bits));
    snprintf(b, sizeof(b), "%016" PRIx64, bits);
    return cJSON_CreateString(b);
}
bool ball_doc_read_double(const cJSON *n, double *out) {
    if (!cJSON_IsString(n) || !n->valuestring || strlen(n->valuestring) != 16 ||
        sizeof(*out) != sizeof(uint64_t))
        return false;
    uint64_t bits = 0;
    for (int i = 0; i < 16; ++i) {
        const char c = n->valuestring[i];
        unsigned digit;
        if (c >= '0' && c <= '9')
            digit = (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f')
            digit = (unsigned)(c - 'a' + 10);
        else
            return false;
        bits = (bits << 4) | digit;
    }
    double value;
    memcpy(&value, &bits, sizeof(value));
    if (!isfinite(value))
        return false;
    *out = value;
    return true;
}
static bool append(cJSON *a, cJSON *n) {
    if (!n)
        return false;
    if (!cJSON_AddItemToArray(a, n)) {
        cJSON_Delete(n);
        return false;
    }
    return true;
}
cJSON *ball_doc_vec(BallCollisionVec3 v) {
    cJSON *a = cJSON_CreateArray();
    if (!a)
        return NULL;
    if (!append(a, ball_doc_double(v.x)) || !append(a, ball_doc_double(v.y)) ||
        !append(a, ball_doc_double(v.z))) {
        cJSON_Delete(a);
        return NULL;
    }
    return a;
}
bool ball_doc_read_vec(const cJSON *a, BallCollisionVec3 *out) {
    return cJSON_IsArray(a) && cJSON_GetArraySize(a) == 3 &&
           ball_doc_read_double(a->child, &out->x) &&
           ball_doc_read_double(a->child->next, &out->y) &&
           ball_doc_read_double(a->child->next->next, &out->z);
}
#define PUT(o, k, v)                                                                               \
    do {                                                                                           \
        cJSON *n = (v);                                                                            \
        if (!n || !cJSON_AddItemToObject(o, k, n)) {                                               \
            cJSON_Delete(n);                                                                       \
            cJSON_Delete(o);                                                                       \
            return NULL;                                                                           \
        }                                                                                          \
    } while (0)
static cJSON *material(const BallRigidBodyMaterial3D *b) {
    cJSON *m = cJSON_CreateObject();
    if (!m)
        return NULL;
    PUT(m, "friction", ball_doc_double(b->friction));
    PUT(m, "restitution", ball_doc_double(b->restitution));
    return m;
}
cJSON *ball_doc_body(const BallRigidBody3D *b) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    PUT(o, "id", ball_doc_u64((uint64_t)b->id));
    PUT(o, "static", cJSON_CreateBool(b->is_static));
    PUT(o, "shape_kind", cJSON_CreateString("box"));
    PUT(o, "shape_half_extents_m", ball_doc_vec(b->shape.data.box.half_extents_m));
    PUT(o, "shape_offset_m", ball_doc_vec(b->shape.offset_m));
    PUT(o, "position_m", ball_doc_vec(b->position_m));
    cJSON *q = cJSON_CreateArray();
    if (!q || !append(q, ball_doc_double(b->orientation.w)) ||
        !append(q, ball_doc_double(b->orientation.x)) ||
        !append(q, ball_doc_double(b->orientation.y)) ||
        !append(q, ball_doc_double(b->orientation.z))) {
        cJSON_Delete(q);
        cJSON_Delete(o);
        return NULL;
    }
    PUT(o, "orientation_wxyz", q);
    PUT(o, "velocity_mps", ball_doc_vec(b->velocity_mps));
    PUT(o, "angular_velocity_radps", ball_doc_vec(b->angular_velocity_radps));
    PUT(o, "mass_kg", ball_doc_double(b->mass_kg));
    PUT(o, "inverse_mass", ball_doc_double(b->inverse_mass));
    PUT(o, "inertia_kg_m2", ball_doc_vec(b->inertia_kg_m2));
    PUT(o, "inverse_inertia", ball_doc_vec(b->inverse_inertia));
    PUT(o, "material", material(&b->material));
    return o;
}
bool ball_doc_read_body(const cJSON *o, BallRigidBody3D *b) {
    static const char *const keys[] = {"id",
                                       "static",
                                       "shape_kind",
                                       "shape_half_extents_m",
                                       "shape_offset_m",
                                       "position_m",
                                       "orientation_wxyz",
                                       "velocity_mps",
                                       "angular_velocity_radps",
                                       "mass_kg",
                                       "inverse_mass",
                                       "inertia_kg_m2",
                                       "inverse_inertia",
                                       "material"};
    static const char *const material_keys[] = {"friction", "restitution"};
    uint64_t id;
    char kind[16];
    BallRigidBody3D v = {0};
    const cJSON *q = cJSON_GetObjectItemCaseSensitive(o, "orientation_wxyz");
    const cJSON *m = cJSON_GetObjectItemCaseSensitive(o, "material");
    const cJSON *st = cJSON_GetObjectItemCaseSensitive(o, "static");
    if (!ball_doc_keys(o, keys, 14) ||
        !ball_doc_read_u64(cJSON_GetObjectItemCaseSensitive(o, "id"), &id) || id > INT_MAX ||
        !cJSON_IsBool(st) || !ball_doc_string(o, "shape_kind", kind, sizeof(kind)) ||
        strcmp(kind, "box") || !ball_doc_keys(m, material_keys, 2) || !cJSON_IsArray(q) ||
        cJSON_GetArraySize(q) != 4)
        return false;
    v.id = (int)id;
    v.is_static = cJSON_IsTrue(st);
    v.shape.kind = BALL_COLLISION_SHAPE_3D_BOX;
#define V(k, d) ball_doc_read_vec(cJSON_GetObjectItemCaseSensitive(o, k), &d)
#define D(k, d) ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(o, k), &d)
    if (!V("shape_half_extents_m", v.shape.data.box.half_extents_m) ||
        !V("shape_offset_m", v.shape.offset_m) || !V("position_m", v.position_m) ||
        !V("velocity_mps", v.velocity_mps) ||
        !V("angular_velocity_radps", v.angular_velocity_radps) ||
        !V("inertia_kg_m2", v.inertia_kg_m2) || !V("inverse_inertia", v.inverse_inertia) ||
        !D("mass_kg", v.mass_kg) || !D("inverse_mass", v.inverse_mass) ||
        !ball_doc_read_double(q->child, &v.orientation.w) ||
        !ball_doc_read_double(q->child->next, &v.orientation.x) ||
        !ball_doc_read_double(q->child->next->next, &v.orientation.y) ||
        !ball_doc_read_double(q->child->next->next->next, &v.orientation.z) ||
        !ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(m, "friction"),
                              &v.material.friction) ||
        !ball_doc_read_double(cJSON_GetObjectItemCaseSensitive(m, "restitution"),
                              &v.material.restitution) ||
        !ball_rigid_body_validate_3d(&v))
        return false;
#undef V
#undef D
    *b = v;
    return true;
}
static bool tree_valid(const cJSON *n, int depth, size_t *count) {
    if (depth > 12 || ++*count > 1024)
        return false;
    if (n->string && !ball_json_utf8(n->string))
        return false;
    if (cJSON_IsString(n) && (!n->valuestring || !ball_json_utf8(n->valuestring)))
        return false;
    for (const cJSON *a = n->child; a; a = a->next) {
        if (cJSON_IsObject(n))
            for (const cJSON *b = a->next; b; b = b->next)
                if (!strcmp(a->string, b->string))
                    return false;
        if (!tree_valid(a, depth + 1, count))
            return false;
    }
    return true;
}
BallSessionError ball_doc_load_json(const char *path, cJSON **out) {
    if (!path || !path[0] || !out)
        return BALL_SESSION_INVALID_ARGUMENT;
    FILE *f = fopen(path, "rb");
    if (!f)
        return BALL_SESSION_IO;
    char *text = malloc(BALL_DOCUMENT_LIMIT + 2);
    if (!text) {
        fclose(f);
        return BALL_SESSION_ALLOCATION;
    }
    const size_t size = fread(text, 1, BALL_DOCUMENT_LIMIT + 1, f);
    const bool failed = ferror(f) != 0;
    fclose(f);
    if (failed || size > BALL_DOCUMENT_LIMIT || !size || memchr(text, 0, size)) {
        free(text);
        return size > BALL_DOCUMENT_LIMIT ? BALL_SESSION_LIMIT : BALL_SESSION_CORRUPT;
    }
    /* Bound recursion before cJSON allocation; decoded NUL would truncate identity. */
    int depth = 0;
    bool quoted = false;
    for (size_t i = 0; i < size; ++i) {
        /* cJSON accepts raw controls; the document boundary requires JSON grammar. */
        if ((unsigned char)text[i] < 0x20 &&
            (quoted || !strchr(" \t\r\n", text[i]))) {
            free(text);
            return BALL_SESSION_CORRUPT;
        }
        if (quoted && text[i] == '\\') {
            if (i + 5 < size && text[i + 1] == 'u' && !memcmp(text + i + 2, "0000", 4)) {
                free(text);
                return BALL_SESSION_CORRUPT;
            }
            ++i;
            continue;
        }
        if (text[i] == '"') {
            quoted = !quoted;
            continue;
        }
        if (!quoted && (text[i] == '{' || text[i] == '[') && ++depth > 12) {
            free(text);
            return BALL_SESSION_LIMIT;
        }
        if (!quoted && (text[i] == '}' || text[i] == ']'))
            --depth;
    }
    text[size] = 0;
    const char *end = NULL;
    cJSON *n = cJSON_ParseWithLengthOpts(text, size + 1, &end, true);
    free(text);
    size_t count = 0;
    if (!n || !cJSON_IsObject(n) || !tree_valid(n, 0, &count)) {
        cJSON_Delete(n);
        return BALL_SESSION_CORRUPT;
    }
    *out = n;
    return BALL_SESSION_OK;
}
BallSessionError ball_doc_write_json(const char *path, const cJSON *n) {
    if (!path || !path[0] || !n)
        return BALL_SESSION_INVALID_ARGUMENT;
    /* Same compact bytes; avoid candidate codegen of the default printer's
     * local one-element struct array. Shared cJSON source remains unchanged. */
    char *text = cJSON_PrintBuffered(n, 256, false);
    if (!text)
        return BALL_SESSION_ALLOCATION;
    const size_t size = strlen(text);
    BallSessionError e = size > BALL_DOCUMENT_LIMIT ? BALL_SESSION_LIMIT : BALL_SESSION_OK;
    if (!e && core_io_write_all_atomic(path, text, size).code != CORE_OK)
        e = BALL_SESSION_IO;
    free(text);
    return e;
}
BallSessionError ball_doc_hash(const cJSON *n, char out[65]) {
    if (!n || !out)
        return BALL_SESSION_INVALID_ARGUMENT;
    char *text = cJSON_PrintBuffered(n, 256, false);
    if (!text)
        return BALL_SESSION_ALLOCATION;
    const bool ok = ball_collision_representation_sha256_bytes_3d(text, strlen(text), out);
    free(text);
    return ok ? BALL_SESSION_OK : BALL_SESSION_ALLOCATION;
}
