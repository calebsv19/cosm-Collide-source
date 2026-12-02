#include "physics/rigid3d/rigid_generated_scene_descriptor_3d.h"

#include <math.h>
#include <string.h>

static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool normalized_quaternion(BallCollisionQuat3D value) {
    const double norm_squared = value.w * value.w + value.x * value.x +
        value.y * value.y + value.z * value.z;
    return isfinite(norm_squared) && fabs(norm_squared - 1.0) <= 1e-12;
}

static double vec3_distance(BallCollisionVec3 a, BallCollisionVec3 b) {
    const double x = b.x - a.x;
    const double y = b.y - a.y;
    const double z = b.z - a.z;
    return sqrt(x * x + y * y + z * z);
}

const char* ball_rigid_generated_scene_role_3d_name(
    BallCollisionRepresentationRole3D role) {
    if (role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE)
        return "authored_reference";
    if (role == BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return "compiler_output";
    return NULL;
}

static double compound_bounding_radius(
    const BallCollisionCompoundAsset3D* compound) {
    if (!ball_collision_compound_asset_3d_validate(compound))
        return 0.0;
    double maximum_squared = 0.0;
    for (int mask = 0; mask < 8; ++mask) {
        const BallCollisionVec3 point = {
            (mask & 1) ? compound->local_aabb.max_m.x
                       : compound->local_aabb.min_m.x,
            (mask & 2) ? compound->local_aabb.max_m.y
                       : compound->local_aabb.min_m.y,
            (mask & 4) ? compound->local_aabb.max_m.z
                       : compound->local_aabb.min_m.z
        };
        const double squared =
            point.x * point.x + point.y * point.y + point.z * point.z;
        if (squared > maximum_squared)
            maximum_squared = squared;
    }
    return sqrt(maximum_squared);
}

bool ball_rigid_generated_scene_catalog_3d_build(
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneCatalog3D* output) {
    const char* role_name = ball_rigid_generated_scene_role_3d_name(role);
    if (!role_name || !artifacts || !output)
        return false;
    BallRigidGeneratedSceneCatalog3D catalog = {
        .representation_role = role,
        .shape_count = BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D
    };
    for (size_t i = 0; i < catalog.shape_count; ++i) {
        const BallCollisionRepresentationArtifact3D* artifact = artifacts[i];
        const BallCollisionRepresentationFixture3D* fixture =
            ball_collision_representation_fixture_3d_get(
                (BallCollisionRepresentationFixtureId3D)i);
        if (!artifact || !fixture ||
            strcmp(artifact->metadata.calibration_id,
                   fixture->calibration_id) != 0 ||
            strcmp(artifact->metadata.role_id, role_name) != 0)
            return false;
        BallRigidGeneratedSceneShape3D* shape = &catalog.shapes[i];
        shape->fixture_id = fixture->id;
        shape->representation_role = role;
        memcpy(shape->calibration_id, artifact->metadata.calibration_id,
               sizeof(shape->calibration_id));
        memcpy(shape->source_asset_id, artifact->metadata.source_asset_id,
               sizeof(shape->source_asset_id));
        memcpy(shape->manifest_sha256, artifact->metadata.manifest_sha256,
               sizeof(shape->manifest_sha256));
        memcpy(shape->source_sha256, artifact->metadata.source_sha256,
               sizeof(shape->source_sha256));
        shape->geometry_hash = artifact->metadata.geometry_hash;
        shape->body_hash = artifact->metadata.body_hash;
        shape->bounding_radius_m =
            compound_bounding_radius(&artifact->owned.compound);
    }
    if (!ball_rigid_generated_scene_catalog_3d_validate(&catalog))
        return false;
    *output = catalog;
    return true;
}

bool ball_rigid_generated_scene_catalog_3d_validate(
    const BallRigidGeneratedSceneCatalog3D* catalog) {
    const char* role_name = catalog
        ? ball_rigid_generated_scene_role_3d_name(catalog->representation_role)
        : NULL;
    if (!catalog || !role_name ||
        catalog->shape_count != BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D)
        return false;
    for (size_t i = 0; i < catalog->shape_count; ++i) {
        const BallRigidGeneratedSceneShape3D* shape = &catalog->shapes[i];
        const BallCollisionRepresentationFixture3D* fixture =
            ball_collision_representation_fixture_3d_get(
                (BallCollisionRepresentationFixtureId3D)i);
        if (!fixture || shape->fixture_id != fixture->id ||
            shape->representation_role != catalog->representation_role ||
            strcmp(shape->calibration_id, fixture->calibration_id) != 0 ||
            !shape->source_asset_id[0] || strlen(shape->manifest_sha256) != 64 ||
            strlen(shape->source_sha256) != 64 ||
            shape->geometry_hash == 0 || shape->body_hash == 0 ||
            !isfinite(shape->bounding_radius_m) ||
            shape->bounding_radius_m <= 0.0)
            return false;
    }
    return true;
}

static uint64_t hash_byte(uint64_t hash, unsigned char value) {
    return (hash ^ value) * UINT64_C(1099511628211);
}

static uint64_t hash_bytes(
    uint64_t hash, const unsigned char* bytes, size_t count) {
    for (size_t i = 0; i < count; ++i)
        hash = hash_byte(hash, bytes[i]);
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    for (unsigned shift = 0; shift < 64; shift += 8)
        hash = hash_byte(hash, (unsigned char)(value >> shift));
    return hash;
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}

static uint64_t hash_vec3(uint64_t hash, BallCollisionVec3 value) {
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}

static uint64_t hash_quat(uint64_t hash, BallCollisionQuat3D value) {
    hash = hash_double(hash, value.w);
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}

uint64_t ball_rigid_generated_scene_descriptor_3d_digest(
    const BallRigidGeneratedSceneDescriptor3D* descriptor) {
    if (!descriptor)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_bytes(hash, (const unsigned char*)descriptor->schema,
                      strlen(descriptor->schema));
    hash = hash_bytes(hash, (const unsigned char*)descriptor->generator_id,
                      strlen(descriptor->generator_id));
    hash = hash_bytes(hash, (const unsigned char*)descriptor->prng_id,
                      strlen(descriptor->prng_id));
    hash = hash_u64(hash, descriptor->generator_version);
    hash = hash_u64(hash, descriptor->seed);
    hash = hash_u64(hash, descriptor->generator_final_state);
    hash = hash_u64(hash, (uint64_t)descriptor->representation_role);
    hash = hash_u64(hash, descriptor->attempts_used);
    hash = hash_u64(hash, descriptor->maximum_attempts);
    hash = hash_double(hash, descriptor->fixed_dt_s);
    hash = hash_u64(hash, descriptor->maximum_ticks);
    hash = hash_u64(hash, descriptor->separation_hold_ticks);
    hash = hash_u64(hash, descriptor->episode_capacity);
    hash = hash_double(hash, descriptor->initial_gap_m);
    hash = hash_double(hash, descriptor->initial_closing_speed_mps);
    for (size_t i = 0; i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i) {
        const BallRigidGeneratedSceneBodyDescriptor3D* body =
            &descriptor->bodies[i];
        hash = hash_u64(hash, (uint64_t)body->body_id);
        hash = hash_u64(hash, (uint64_t)body->shape.fixture_id);
        hash = hash_u64(hash, (uint64_t)body->shape.representation_role);
        hash = hash_bytes(hash,
            (const unsigned char*)body->shape.calibration_id,
            strlen(body->shape.calibration_id));
        hash = hash_bytes(hash,
            (const unsigned char*)body->shape.source_asset_id,
            strlen(body->shape.source_asset_id));
        hash = hash_bytes(hash,
            (const unsigned char*)body->shape.manifest_sha256,
            strlen(body->shape.manifest_sha256));
        hash = hash_bytes(hash,
            (const unsigned char*)body->shape.source_sha256,
            strlen(body->shape.source_sha256));
        hash = hash_u64(hash, body->shape.geometry_hash);
        hash = hash_u64(hash, body->shape.body_hash);
        hash = hash_double(hash, body->shape.bounding_radius_m);
        hash = hash_vec3(hash, body->position_m);
        hash = hash_quat(hash, body->orientation);
        hash = hash_vec3(hash, body->linear_velocity_mps);
        hash = hash_vec3(hash, body->angular_velocity_radps);
        hash = hash_double(hash, body->mass_kg);
        hash = hash_double(hash, body->restitution);
        hash = hash_double(hash, body->friction);
    }
    return hash;
}

static bool body_validate(
    const BallRigidGeneratedSceneBodyDescriptor3D* body,
    BallCollisionRepresentationRole3D role, int expected_id) {
    return body && body->body_id == expected_id &&
        body->shape.fixture_id >=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX &&
        body->shape.fixture_id <=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT &&
        body->shape.representation_role == role &&
        body->shape.calibration_id[0] && body->shape.source_asset_id[0] &&
        strlen(body->shape.manifest_sha256) == 64 &&
        strlen(body->shape.source_sha256) == 64 &&
        body->shape.geometry_hash != 0 && body->shape.body_hash != 0 &&
        isfinite(body->shape.bounding_radius_m) &&
        body->shape.bounding_radius_m > 0.0 &&
        finite_vec3(body->position_m) &&
        normalized_quaternion(body->orientation) &&
        finite_vec3(body->linear_velocity_mps) &&
        finite_vec3(body->angular_velocity_radps) &&
        isfinite(body->mass_kg) && body->mass_kg >= 0.75 &&
        body->mass_kg <= 2.0 && isfinite(body->restitution) &&
        body->restitution >= 0.0 && body->restitution <= 0.25 &&
        isfinite(body->friction) && body->friction >= 0.05 &&
        body->friction <= 0.30;
}

bool ball_rigid_generated_scene_descriptor_3d_validate(
    const BallRigidGeneratedSceneDescriptor3D* descriptor) {
    if (!descriptor ||
        strcmp(descriptor->schema, BALL_RIGID_GENERATED_SCENE_SCHEMA_3D) != 0 ||
        strcmp(descriptor->generator_id,
               BALL_RIGID_GENERATED_SCENE_GENERATOR_3D) != 0 ||
        strcmp(descriptor->prng_id, BALL_RIGID_GENERATED_SCENE_PRNG_3D) != 0 ||
        descriptor->generator_version !=
            BALL_RIGID_GENERATED_SCENE_GENERATOR_VERSION_3D ||
        !ball_rigid_generated_scene_role_3d_name(
            descriptor->representation_role) ||
        descriptor->attempts_used == 0 ||
        descriptor->attempts_used > descriptor->maximum_attempts ||
        descriptor->maximum_attempts >
            BALL_RIGID_GENERATED_SCENE_MAX_ATTEMPTS_3D ||
        descriptor->fixed_dt_s != 1.0 / 240.0 ||
        descriptor->maximum_ticks !=
            BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D ||
        descriptor->separation_hold_ticks !=
            BALL_RIGID_GENERATED_SCENE_SEPARATION_HOLD_TICKS_3D ||
        descriptor->episode_capacity !=
            BALL_RIGID_GENERATED_SCENE_EPISODE_CAPACITY_3D ||
        !isfinite(descriptor->initial_gap_m) ||
        descriptor->initial_gap_m < 0.25 ||
        descriptor->initial_gap_m > 0.65 ||
        !isfinite(descriptor->initial_closing_speed_mps) ||
        descriptor->initial_closing_speed_mps < 0.5 ||
        descriptor->initial_closing_speed_mps > 1.5)
        return false;
    for (size_t i = 0; i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i)
        if (!body_validate(&descriptor->bodies[i],
                           descriptor->representation_role,
                           BALL_RIGID_GENERATED_SCENE_BODY_ID_BASE_3D + (int)i))
            return false;
    const double distance = vec3_distance(
        descriptor->bodies[0].position_m,
        descriptor->bodies[1].position_m);
    const double required =
        descriptor->bodies[0].shape.bounding_radius_m +
        descriptor->bodies[1].shape.bounding_radius_m +
        descriptor->initial_gap_m;
    if (distance + 1e-12 < required)
        return false;
    return descriptor->descriptor_digest != 0 &&
        descriptor->descriptor_digest ==
            ball_rigid_generated_scene_descriptor_3d_digest(descriptor);
}

const char* ball_rigid_generated_scene_behavior_class_3d_name(
    BallRigidGeneratedSceneBehaviorClass3D behavior) {
    static const char* names[] = {
        "separated_miss",
        "single_episode_response",
        "multi_episode_response",
        "continuing_contact_at_horizon",
        "invalid_initial_state",
        "capacity_failure",
        "physical_invariant_failure"
    };
    return (unsigned)behavior < sizeof(names) / sizeof(names[0])
        ? names[behavior] : "unknown";
}

const char* ball_rigid_generated_scene_failure_3d_name(
    BallRigidGeneratedSceneFailure3D failure) {
    static const char* names[] = {
        "none", "input", "catalog", "attempt_capacity",
        "initial_separation", "descriptor"
    };
    return (unsigned)failure < sizeof(names) / sizeof(names[0])
        ? names[failure] : "unknown";
}
