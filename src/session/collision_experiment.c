#include "session/collision_document_internal.h"
#include "data/bounded_json.h"
#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/collision3d/collision_representation_digest_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"
#include "scene/scene_project.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool string_valid(const char *s, size_t cap) {
    return memchr(s, 0, cap) && ball_json_utf8(s);
}
static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}
static bool authored_body_valid(const BallRigidBody3D *b) {
    const BallCollisionQuat3D q = b->orientation;
    const double norm2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return ball_rigid_body_validate_3d(b) && isfinite(norm2) && fabs(norm2 - 1) <= 1e-12 &&
           isfinite(b->mass_kg) && isfinite(b->inverse_mass) &&
           finite_vec(b->inertia_kg_m2) && finite_vec(b->inverse_inertia) &&
           finite_vec(b->shape.offset_m);
}
static bool sha_valid(const char *s) {
    if (!string_valid(s, 65) || strlen(s) != 64)
        return false;
    for (int i = 0; i < 64; ++i)
        if (!((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f')))
            return false;
    return true;
}
BallSessionError ball_collision_experiment_validate(const BallCollisionExperiment *e) {
    if (!e || !string_valid(e->scene.scene_id, sizeof(e->scene.scene_id)) ||
        !string_valid(e->title, sizeof(e->title)) || !e->title[0] ||
        !string_valid(e->profile, sizeof(e->profile)) ||
        !string_valid(e->coordinate_system, sizeof(e->coordinate_system)) ||
        !string_valid(e->solver_policy, sizeof(e->solver_policy)) ||
        !string_valid(e->provenance, sizeof(e->provenance)) ||
        !string_valid(e->generation_engine_sha256, sizeof(e->generation_engine_sha256)) ||
        (!sha_valid(e->generation_engine_sha256) &&
         strcmp(e->generation_engine_sha256, "unqualified")))
        return BALL_SESSION_INVALID_ARGUMENT;
    if (core_scene_root_contract_validate(&e->scene).code != CORE_OK ||
        e->scene.space_mode_default != CORE_SCENE_SPACE_MODE_3D ||
        e->scene.space_mode_intent != CORE_SCENE_SPACE_MODE_3D ||
        e->scene.unit_kind != CORE_UNIT_METER || e->scene.world_scale != 1 ||
        strcmp(e->profile, BALL_COLLISION_SESSION_PROFILE) ||
        strcmp(e->coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D) ||
        strcmp(e->solver_policy, BALL_EXPERIMENT_SOLVER) ||
        (strcmp(e->provenance, "resolved_seed_defaults_v1") &&
         strcmp(e->provenance, "legacy_preset_resolved_defaults_v1")) ||
        e->fixed_dt_s != BALL_SESSION_FIXED_DT || e->gravity_mps2.x != 0 ||
        e->gravity_mps2.y != 0 || e->gravity_mps2.z != -6 || !e->generation_descriptor_digest)
        return BALL_SESSION_UNSUPPORTED_DOCUMENT;
    for (size_t i = 0; i < BALL_EXPERIMENT_ASSETS; ++i)
        if (!string_valid(e->assets[i].relative_path, sizeof(e->assets[i].relative_path)) ||
            !e->assets[i].relative_path[0] || e->assets[i].relative_path[0] == '/' ||
            strstr(e->assets[i].relative_path, "..") || strchr(e->assets[i].relative_path, '\\') ||
            strchr(e->assets[i].relative_path, ':') || !sha_valid(e->assets[i].sha256))
            return BALL_SESSION_INVALID_ARGUMENT;
    for (size_t i = 0; i < BALL_SESSION_BODIES; ++i) {
        const BallExperimentBody *b = &e->bodies[i];
        CoreObject identity;
        core_object_init(&identity);
        const int id = i ? 4210 + (int)i - 1 : 4201;
        char expected[64];
        snprintf(expected, sizeof(expected), "body.%d", id);
        if (!string_valid(b->object_id, sizeof(b->object_id)) || strcmp(b->object_id, expected) ||
            !string_valid(b->geometry_ref, sizeof(b->geometry_ref)) || !b->geometry_ref[0] ||
            core_object_set_identity(&identity, b->object_id,
                                     i ? "rect_prism_primitive" : "mesh_asset_instance")
                    .code != CORE_OK ||
            b->initial.id != id || b->initial.is_static != (i != 0) ||
            b->initial.shape.kind != BALL_COLLISION_SHAPE_3D_BOX ||
            !authored_body_valid(&b->initial))
            return BALL_SESSION_INVALID_ARGUMENT;
    }
    const BallRigidBody3D *b = &e->bodies[0].initial;
    if (fabs(b->velocity_mps.x) > 10 || fabs(b->velocity_mps.y) > 10 ||
        fabs(b->velocity_mps.z) > 10 || fabs(b->angular_velocity_radps.x) > 10 ||
        fabs(b->angular_velocity_radps.y) > 10 || fabs(b->angular_velocity_radps.z) > 10 ||
        b->material.friction > 2 || b->material.restitution > 1)
        return BALL_SESSION_INVALID_ARGUMENT;
    return BALL_SESSION_OK;
}
BallSessionError ball_experiment_from_domain(const BallRigidSeededCompoundRoomState3D *d,
                                             BallCollisionExperiment *out) {
    BallCollisionExperiment e = {0};
    core_scene_root_contract_init(&e.scene);
    core_scene_root_contract_set_scene_id(&e.scene, "ball-bounce-native-room");
    e.scene.space_mode_default = e.scene.space_mode_intent = CORE_SCENE_SPACE_MODE_3D;
    e.scene.unit_kind = CORE_UNIT_METER;
    e.scene.world_scale = 1;
    snprintf(e.title, sizeof(e.title), "Seeded Compound Gravity Room");
    snprintf(e.provenance, sizeof(e.provenance), "resolved_seed_defaults_v1");
    snprintf(e.profile, sizeof(e.profile), "%s", BALL_COLLISION_SESSION_PROFILE);
    snprintf(e.coordinate_system, sizeof(e.coordinate_system), "%s", d->coordinate_system);
    snprintf(e.solver_policy, sizeof(e.solver_policy), "%s", BALL_EXPERIMENT_SOLVER);
    snprintf(e.generation_engine_sha256, sizeof(e.generation_engine_sha256), "%s",
             ball_collision_session_engine_identity());
    e.seed = d->seed;
    e.generation_descriptor_digest = d->descriptor_digest;
    e.fixed_dt_s = d->fixed_dt_s;
    e.gravity_mps2 = d->gravity_mps2;
    snprintf(e.assets[0].relative_path, sizeof(e.assets[0].relative_path), "%s",
             BALL_COLLISION_REPRESENTATION_MANIFEST_ASSET_PATH);
    snprintf(e.assets[1].relative_path, sizeof(e.assets[1].relative_path), "%s",
             BALL_COLLISION_REPRESENTATION_INSTALLED_INDEX_ASSET_PATH);
    snprintf(e.assets[2].relative_path, sizeof(e.assets[2].relative_path),
             "collision3d/compound_calibration_stl/installed_consumer/%s_compiler_output.bcr3d",
             d->calibration_id);
    for (size_t i = 0; i < BALL_EXPERIMENT_ASSETS; ++i) {
        char path[1400];
        if (snprintf(path, sizeof(path), "%s/%s", d->asset_root, e.assets[i].relative_path) >=
                (int)sizeof(path) ||
            !ball_collision_representation_sha256_file_3d(path, e.assets[i].sha256))
            return BALL_SESSION_DEPENDENCY_MISSING;
    }
    for (size_t i = 0; i < BALL_SESSION_BODIES; ++i) {
        e.bodies[i].initial = d->bodies[i].body;
        snprintf(e.bodies[i].object_id, sizeof(e.bodies[i].object_id), "body.%d",
                 e.bodies[i].initial.id);
        if (!i)
            snprintf(e.bodies[i].geometry_ref, sizeof(e.bodies[i].geometry_ref), "%s",
                     e.assets[2].relative_path);
        else
            snprintf(e.bodies[i].geometry_ref, sizeof(e.bodies[i].geometry_ref),
                     "builtin/native_room_wall_%zu", i - 1);
    }
    BallSessionError error = ball_collision_experiment_validate(&e);
    if (!error)
        *out = e;
    return error;
}
BallSessionError ball_collision_experiment_default(const char *root, uint64_t seed,
                                                   BallCollisionExperiment *out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallCollisionSession *s = NULL;
    const BallSessionConfig c = {root, BALL_COLLISION_SESSION_PROFILE, seed};
    BallSessionError e = ball_collision_session_create(&c, &s);
    if (!e)
        *out = *s->experiment;
    ball_collision_session_destroy(s);
    return e;
}
static bool body_same(const BallRigidBody3D *a, const BallRigidBody3D *b) {
    cJSON *x = ball_doc_body(a), *y = ball_doc_body(b);
    const bool same = x && y && cJSON_Compare(x, y, true);
    cJSON_Delete(x);
    cJSON_Delete(y);
    return same;
}
/* Only the generated dynamic proxy bounds have observed cross-engine roundoff.
 * Actual compiled geometry stays byte-pinned; mass, inertia and walls remain exact. */
static bool proxy_roundoff(double a, double b) {
    return fabs(a - b) <= 16 * DBL_EPSILON * fmax(1.0, fmax(fabs(a), fabs(b)));
}
BallSessionError ball_collision_experiment_create_session(const char *root,
                                                          const BallCollisionExperiment *e,
                                                          BallCollisionSession **out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    *out = NULL;
    BallSessionError error = ball_collision_experiment_validate(e);
    if (error)
        return error;
    if (!root || !root[0] || strlen(root) >= 1024)
        return BALL_SESSION_INVALID_ARGUMENT;
    for (size_t i = 0; i < BALL_EXPERIMENT_ASSETS; ++i) {
        char path[1400], sha[65];
        snprintf(path, sizeof(path), "%s/%s", root, e->assets[i].relative_path);
        if (!ball_collision_representation_sha256_file_3d(path, sha))
            return BALL_SESSION_DEPENDENCY_MISSING;
        if (strcmp(sha, e->assets[i].sha256))
            return BALL_SESSION_DEPENDENCY_CHANGED;
    }
    BallCollisionSession *s = NULL;
    const BallSessionConfig c = {root, e->profile, e->seed};
    error = ball_collision_session_create(&c, &s);
    if (error)
        return error;
    const bool foreign_generation =
        strcmp(e->generation_engine_sha256, s->experiment->generation_engine_sha256) != 0;
    if (!foreign_generation &&
        e->generation_descriptor_digest != s->experiment->generation_descriptor_digest)
        error = BALL_SESSION_UNSUPPORTED_DOCUMENT;
    for (size_t i = 0; !error && i < BALL_EXPERIMENT_ASSETS; ++i)
        if (strcmp(e->assets[i].relative_path, s->experiment->assets[i].relative_path) ||
            strcmp(e->assets[i].sha256, s->experiment->assets[i].sha256))
            error = BALL_SESSION_UNSUPPORTED_DOCUMENT;
    for (size_t i = 0; !error && i < BALL_SESSION_BODIES; ++i) {
        BallRigidBody3D frozen = e->bodies[i].initial;
        if (!i) {
            const BallRigidBody3D *b = &s->experiment->bodies[i].initial;
            frozen.position_m = b->position_m;
            frozen.orientation = b->orientation;
            frozen.velocity_mps = b->velocity_mps;
            frozen.angular_velocity_radps = b->angular_velocity_radps;
            frozen.material = b->material;
            if (foreign_generation &&
                proxy_roundoff(frozen.shape.data.box.half_extents_m.x, b->shape.data.box.half_extents_m.x) &&
                proxy_roundoff(frozen.shape.data.box.half_extents_m.y, b->shape.data.box.half_extents_m.y) &&
                proxy_roundoff(frozen.shape.data.box.half_extents_m.z, b->shape.data.box.half_extents_m.z))
                frozen.shape.data.box.half_extents_m = b->shape.data.box.half_extents_m;
        }
        if (strcmp(e->bodies[i].geometry_ref, s->experiment->bodies[i].geometry_ref) ||
            !body_same(&frozen, &s->experiment->bodies[i].initial))
            error = BALL_SESSION_UNSUPPORTED_DOCUMENT;
    }
    if (!error &&
        !ball_rigid_seeded_compound_room_3d_set_initial_body(s->domain, &e->bodies[0].initial))
        error = BALL_SESSION_INVALID_ARGUMENT;
    if (!error && !ball_session_snapshot_build(s->domain, 1, 0, NULL, s->committed))
        error = BALL_SESSION_PUBLICATION_FAILED;
    /* Authored initial geometry must be inside the room without initial overlap. */
    for (size_t i = 0; !error && i < s->committed->triangle_count; ++i)
        for (int j = 0; j < 3; ++j) {
            const BallCollisionVec3 v = s->committed->triangles[i].vertices[j];
            if (v.x <= -3.6 || v.x >= 3.6 || v.y <= -2.6 || v.y >= 2.6 || v.z <= 0 || v.z >= 5)
                error = BALL_SESSION_INVALID_ARGUMENT;
        }
    if (!error) {
        *s->experiment = *e;
        error = ball_collision_experiment_identity(e, s->input_sha256);
        s->document_dirty = false;
    }
    if (error) {
        ball_collision_session_destroy(s);
        return error;
    }
    *out = s;
    return BALL_SESSION_OK;
}
void ball_session_replace_owned(BallCollisionSession *s, BallCollisionSession *replacement) {
    BallCollisionSession old = *s;
    *s = *replacement;
    s->run_revision = s->committed->revision;
    *replacement = old;
    ball_collision_session_destroy(replacement);
}
BallSessionError ball_collision_session_experiment(const BallCollisionSession *s,
                                                   BallCollisionExperiment *out) {
    if (!s || !s->experiment || !out)
        return BALL_SESSION_INVALID_ARGUMENT;
    *out = *s->experiment;
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_edit(BallCollisionSession *s, uint64_t revision,
                                             const BallCollisionExperiment *e) {
    if (!s || !e)
        return BALL_SESSION_INVALID_ARGUMENT;
    if (s->status.faulted)
        return BALL_SESSION_FAULTED;
    if (revision != s->committed->revision)
        return BALL_SESSION_STALE_REVISION;
    if (!s->loop.paused)
        return BALL_SESSION_EDIT_REQUIRES_PAUSE;
    char sha[65];
    BallSessionError error = ball_collision_experiment_identity(e, sha);
    if (error)
        return error;
    if (!strcmp(sha, s->input_sha256))
        return BALL_SESSION_OK;
    if (s->committed->revision == UINT64_MAX)
        return BALL_SESSION_LIMIT;
    BallCollisionSession *replacement = NULL;
    error = ball_collision_experiment_create_session(s->domain->asset_root, e, &replacement);
    if (error)
        return error;
    replacement->committed->revision = s->committed->revision + 1;
    replacement->document_dirty = true;
    ball_session_replace_owned(s, replacement);
    return BALL_SESSION_OK;
}
BallSessionError ball_collision_session_save_experiment(BallCollisionSession *s, const char *path) {
    if (!s || !s->experiment)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSessionError e = ball_collision_experiment_write(path, s->experiment);
    if (!e)
        s->document_dirty = false;
    return e;
}
BallSessionError ball_collision_experiment_migrate(const char *project_root, const char *root,
                                                   uint64_t seed, BallCollisionExperiment *out) {
    if (!out)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSceneProject p;
    char error[256];
    if (!ball_scene_project_read_ex(project_root, &p, error, sizeof(error)))
        return BALL_SESSION_CORRUPT;
    if (strcmp(p.source_preset_id, "lab.3d.seeded-compound-gravity-room.z-up.v2") ||
        p.portable_scene_ref[0] || strlen(p.id) >= 64)
        return BALL_SESSION_UNSUPPORTED_DOCUMENT;
    BallCollisionExperiment e;
    BallSessionError result = ball_collision_experiment_default(root, seed, &e);
    if (result)
        return result;
    if (core_scene_root_contract_set_scene_id(&e.scene, p.id).code != CORE_OK)
        return BALL_SESSION_UNSUPPORTED_DOCUMENT;
    snprintf(e.title, sizeof(e.title), "%s", p.title);
    snprintf(e.provenance, sizeof(e.provenance), "legacy_preset_resolved_defaults_v1");
    result = ball_collision_experiment_validate(&e);
    if (!result)
        *out = e;
    return result;
}
