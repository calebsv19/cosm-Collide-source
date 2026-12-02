#include "session/collision_document_internal.h"
#include <stdlib.h>
#ifndef BALL_SESSION_ENGINE_ID
#define BALL_SESSION_ENGINE_ID "unqualified"
#endif
const char *ball_collision_session_engine_identity(void) { return BALL_SESSION_ENGINE_ID; }
#define PUT(o, k, v)                                                                               \
    do {                                                                                           \
        cJSON *n = (v);                                                                            \
        if (!n || !cJSON_AddItemToObject(o, k, n)) {                                               \
            cJSON_Delete(n);                                                                       \
            cJSON_Delete(o);                                                                       \
            return NULL;                                                                           \
        }                                                                                          \
    } while (0)
#define U(o, k, v) PUT(o, k, ball_doc_u64((uint64_t)(v)))
#define D(o, k, v) PUT(o, k, ball_doc_double(v))
#define B(o, k, v) PUT(o, k, cJSON_CreateBool(v))
#define V(o, k, v) PUT(o, k, ball_doc_vec(v))
static cJSON *cache_point(const BallRigid3DContactCachePoint *p) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    B(o, "active", p->active);
    U(o, "generation", p->generation);
    U(o, "feature_id", p->feature_id);
    V(o, "local_anchor_low", p->local_anchor_low);
    V(o, "local_anchor_high", p->local_anchor_high);
    D(o, "normal_impulse", p->accumulated_normal_impulse);
    V(o, "tangent_impulse", p->accumulated_tangent_impulse_low_to_high);
    U(o, "last_seen_frame", p->last_seen_frame);
    B(o, "warm_initialized", p->warm_start_frame_initialized);
    U(o, "last_warm_frame", p->last_warm_start_frame);
    return o;
}
static cJSON *cache_pair(const BallRigid3DContactCachePair *p) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    B(o, "active", p->active);
    U(o, "generation", p->generation);
    /* Inactive slots carry signed sentinel IDs; preserve their scalar values. */
    PUT(o, "body_id_low", cJSON_CreateNumber(p->body_id_low));
    PUT(o, "body_id_high", cJSON_CreateNumber(p->body_id_high));
    U(o, "last_seen_frame", p->last_seen_frame);
    D(o, "anchor_scale", p->anchor_tolerance_scale);
    V(o, "normal", p->canonical_normal_low_to_high);
    cJSON *a = cJSON_CreateArray();
    PUT(o, "points", a);
    for (size_t i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) {
        cJSON *n = cache_point(&p->points[i]);
        if (!n || !cJSON_AddItemToArray(a, n)) {
            cJSON_Delete(n);
            cJSON_Delete(o);
            return NULL;
        }
    }
    return o;
}
static cJSON *cache(const BallRigid3DContactCache *c) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    B(o, "frame_initialized", c->frame_initialized);
    U(o, "current_frame", c->current_frame);
    U(o, "ttl_frames", c->ttl_frames);
    D(o, "exact_tolerance", c->exact_anchor_tolerance_m);
    D(o, "fallback_tolerance", c->fallback_anchor_tolerance_m);
    D(o, "minimum_alignment", c->minimum_normal_alignment);
    U(o, "next_generation", c->next_generation);
#define DIAG(field) U(o, #field, c->diagnostics.field)
    DIAG(frame_advances);
    DIAG(pair_hits);
    DIAG(pair_misses);
    DIAG(pair_evictions);
    DIAG(exact_point_matches);
    DIAG(anchor_point_matches);
    DIAG(new_points);
    DIAG(point_replacements);
    DIAG(point_retirements);
    DIAG(normal_resets);
    DIAG(scale_resets);
#undef DIAG
    cJSON *a = cJSON_CreateArray();
    PUT(o, "pairs", a);
    for (size_t i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        cJSON *n = cache_pair(&c->pairs[i]);
        if (!n || !cJSON_AddItemToArray(a, n)) {
            cJSON_Delete(n);
            cJSON_Delete(o);
            return NULL;
        }
    }
    return o;
}
static cJSON *state(const BallCollisionSession *s) {
    const BallRigidSeededCompoundRoomState3D *d = s->domain;
    const BallSessionSnapshot *p = s->committed;
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    PUT(o, "schema", cJSON_CreateString("ball_collision_reconstruction_state_v1"));
    PUT(o, "input_sha256", cJSON_CreateString(s->input_sha256));
#define DU(field) U(o, #field, d->field)
#define DD(field) D(o, #field, d->field)
#define DB(field) B(o, #field, d->field)
    DU(seed);
    DU(next_seed);
    DU(descriptor_digest);
    DU(frame);
    DD(fixed_dt_s);
    DU(mode);
    V(o, "gravity_mps2", d->gravity_mps2);
    DU(fixture_id);
    V(o, "initial_position", d->initial_position_m);
    V(o, "initial_velocity", d->initial_velocity_mps);
    V(o, "initial_angular_velocity", d->initial_angular_velocity_radps);
    DD(initial_kinetic_energy_j);
    DD(maximum_kinetic_energy_j);
    DD(maximum_penetration_m);
    DD(maximum_position_correction_m);
    DD(maximum_linear_response_mps);
    DD(maximum_angular_response_radps);
    DU(contacted_wall_mask);
    DU(contacted_child_mask);
    DU(contact_frames);
    DU(response_frames);
    DU(first_floor_contact_tick);
    DU(support_candidate_ticks);
    DU(sleeping_hold_ticks);
    DU(sleep_entered_tick);
    DD(maximum_settled_linear_speed_mps);
    DD(maximum_settled_angular_speed_radps);
    DB(floor_contact);
    DB(direct_floor_support);
    DB(sleeping);
    DB(finite_state);
    DB(initially_separated);
    DB(room_contained);
    DB(capacity_pressure);
    DB(initialized);
#undef DU
#undef DD
#undef DB
    U(o, "support_point_count", d->support_patch.point_count);
    U(o, "support_unique_points", d->support_patch.unique_point_count);
    U(o, "support_hull_points", d->support_patch.hull_point_count);
    D(o, "support_area", d->support_patch.projected_area_m2);
    D(o, "support_margin", d->support_patch.center_margin_m);
    B(o, "support_non_collinear", d->support_patch.non_collinear);
    B(o, "support_inside", d->support_patch.center_inside);
    B(o, "support_face", d->support_patch.supporting_face_derived);
    B(o, "support_temporal", d->support_patch.temporal_contact_derived);
    B(o, "world_initialized", d->world.frame_initialized);
    U(o, "world_frame", d->world.current_frame);
    U(o, "world_body_count", d->world.body_count);
    cJSON *bodies = cJSON_CreateArray();
    PUT(o, "bodies", bodies);
    for (size_t i = 0; i < BALL_SESSION_BODIES; ++i) {
        if (d->world.bodies[i] != &d->bodies[i]) {
            cJSON_Delete(o);
            return NULL;
        }
        cJSON *n = ball_doc_body(&d->bodies[i].body);
        if (!n || !cJSON_AddItemToArray(bodies, n)) {
            cJSON_Delete(n);
            cJSON_Delete(o);
            return NULL;
        }
    }
    cJSON *caches = cJSON_CreateArray();
    PUT(o, "manifold_caches", caches);
    for (size_t i = 0; i < BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR; ++i) {
        cJSON *n = cache(&d->world.manifold_caches[i]);
        if (!n || !cJSON_AddItemToArray(caches, n)) {
            cJSON_Delete(n);
            cJSON_Delete(o);
            return NULL;
        }
    }
    U(o, "contact_sample_tick", p->contact_sample_tick);
    U(o, "constraints_high_water", p->constraints_high_water);
    U(o, "contacts_high_water", p->contacts_high_water);
    U(o, "tested_pairs", p->tested_pairs);
    U(o, "tested_child_pairs", p->tested_child_pairs);
    U(o, "raw_contacts", p->raw_contacts);
    U(o, "retained_contacts", p->retained_contacts);
    U(o, "dropped_contacts", p->dropped_contacts);
    U(o, "constraints_solved", p->constraints_solved);
    U(o, "manifold_points", p->manifold_points);
    cJSON *contacts = cJSON_CreateArray();
    PUT(o, "contact_samples", contacts);
    for (size_t i = 0; i < p->contact_count; ++i) {
        const BallSessionContact *c = &p->contacts[i];
        cJSON *n = cJSON_CreateArray();
        if (!n) {
            cJSON_Delete(o);
            return NULL;
        }
        cJSON *entries[] = {ball_doc_u64((uint64_t)c->body_a_id),
                            ball_doc_u64((uint64_t)c->body_b_id),
                            ball_doc_u64(c->child_a),
                            ball_doc_u64(c->child_b),
                            ball_doc_u64(c->feature_key),
                            ball_doc_vec(c->point_m),
                            ball_doc_vec(c->normal_from_a_to_b),
                            ball_doc_double(c->penetration_m)};
        bool good = true;
        for (size_t j = 0; j < 8; ++j) {
            if (!entries[j] || !cJSON_AddItemToArray(n, entries[j])) {
                cJSON_Delete(entries[j]);
                good = false;
            }
        }
        if (!good || !cJSON_AddItemToArray(contacts, n)) {
            cJSON_Delete(n);
            cJSON_Delete(o);
            return NULL;
        }
    }
    return o;
}
BallSessionError ball_session_state_fingerprint(const BallCollisionSession *s, char sha[65]) {
    if (!s || !sha)
        return BALL_SESSION_INVALID_ARGUMENT;
    if (ball_collision_session_validate(s) != BALL_SESSION_OK)
        return BALL_SESSION_FAULTED;
    cJSON *o = state(s);
    if (!o)
        return BALL_SESSION_ALLOCATION;
    BallSessionError e = ball_doc_hash(o, sha);
    cJSON_Delete(o);
    return e;
}
