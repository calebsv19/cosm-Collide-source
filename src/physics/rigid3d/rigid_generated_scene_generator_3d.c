#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define BALL_RIGID_GENERATED_SCENE_PI_3D 3.14159265358979323846
#define BALL_RIGID_GENERATED_SCENE_TWO_PI_3D 6.28318530717958647692

static bool fail(
    BallRigidGeneratedSceneFailure3D* output,
    BallRigidGeneratedSceneFailure3D failure) {
    if (output)
        *output = failure;
    return false;
}

BallRigidGeneratedSceneGeneratorConfig3D
ball_rigid_generated_scene_generator_default_config_3d(
    uint64_t seed, BallCollisionRepresentationRole3D role) {
    return (BallRigidGeneratedSceneGeneratorConfig3D){
        .seed = seed,
        .representation_role = role,
        .maximum_attempts = BALL_RIGID_GENERATED_SCENE_MAX_ATTEMPTS_3D
    };
}

void ball_rigid_generated_scene_prng_3d_seed(
    BallRigidGeneratedScenePrng3D* prng, uint64_t seed) {
    if (prng)
        prng->state = seed;
}

uint64_t ball_rigid_generated_scene_prng_3d_next_u64(
    BallRigidGeneratedScenePrng3D* prng) {
    if (!prng)
        return 0;
    uint64_t value =
        (prng->state += UINT64_C(0x9e3779b97f4a7c15));
    value = (value ^ (value >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
    value = (value ^ (value >> 27)) * UINT64_C(0x94d049bb133111eb);
    return value ^ (value >> 31);
}

double ball_rigid_generated_scene_prng_3d_unit(
    BallRigidGeneratedScenePrng3D* prng) {
    return (double)(ball_rigid_generated_scene_prng_3d_next_u64(prng) >> 11) *
        (1.0 / 9007199254740992.0);
}

static double range(
    BallRigidGeneratedScenePrng3D* prng,
    double minimum, double maximum) {
    return minimum + (maximum - minimum) *
        ball_rigid_generated_scene_prng_3d_unit(prng);
}

static size_t index_range(
    BallRigidGeneratedScenePrng3D* prng, size_t count) {
    return count
        ? (size_t)(ball_rigid_generated_scene_prng_3d_next_u64(prng) % count)
        : 0;
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

static BallCollisionVec3 scale(BallCollisionVec3 value, double scalar) {
    return (BallCollisionVec3){
        value.x * scalar, value.y * scalar, value.z * scalar
    };
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static BallCollisionVec3 direction(BallRigidGeneratedScenePrng3D* prng) {
    const double z = range(prng, -0.65, 0.65);
    const double azimuth =
        range(prng, 0.0, BALL_RIGID_GENERATED_SCENE_TWO_PI_3D);
    const double radial = sqrt(1.0 - z * z);
    return (BallCollisionVec3){
        radial * cos(azimuth), radial * sin(azimuth), z
    };
}

static BallCollisionVec3 perpendicular(BallCollisionVec3 value) {
    BallCollisionVec3 tangent = fabs(value.z) < 0.8
        ? (BallCollisionVec3){-value.y, value.x, 0.0}
        : (BallCollisionVec3){0.0, -value.z, value.y};
    const double length =
        sqrt(tangent.x * tangent.x + tangent.y * tangent.y +
             tangent.z * tangent.z);
    return scale(tangent, 1.0 / length);
}

static BallCollisionQuat3D orientation(
    BallRigidGeneratedScenePrng3D* prng) {
    const BallCollisionVec3 axis = direction(prng);
    const double half_angle =
        0.5 * range(prng, -BALL_RIGID_GENERATED_SCENE_PI_3D,
                   BALL_RIGID_GENERATED_SCENE_PI_3D);
    const double sine = sin(half_angle);
    return (BallCollisionQuat3D){
        cos(half_angle), axis.x * sine, axis.y * sine, axis.z * sine
    };
}

static BallCollisionVec3 angular_velocity(
    BallRigidGeneratedScenePrng3D* prng) {
    return (BallCollisionVec3){
        range(prng, -0.75, 0.75),
        range(prng, -0.75, 0.75),
        range(prng, -0.75, 0.75)
    };
}

static void fill_body(
    BallRigidGeneratedScenePrng3D* prng,
    const BallRigidGeneratedSceneShape3D* shape,
    int body_id,
    BallCollisionVec3 position,
    BallCollisionVec3 velocity,
    BallRigidGeneratedSceneBodyDescriptor3D* output) {
    *output = (BallRigidGeneratedSceneBodyDescriptor3D){
        .body_id = body_id,
        .shape = *shape,
        .position_m = position,
        .orientation = orientation(prng),
        .linear_velocity_mps = velocity,
        .angular_velocity_radps = angular_velocity(prng),
        .mass_kg = range(prng, 0.75, 2.0),
        .restitution = range(prng, 0.0, 0.25),
        .friction = range(prng, 0.05, 0.30)
    };
}

static bool generate_candidate(
    const BallRigidGeneratedSceneGeneratorConfig3D* config,
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallRigidGeneratedScenePrng3D* prng,
    uint32_t attempt,
    BallRigidGeneratedSceneDescriptor3D* output) {
    const BallRigidGeneratedSceneShape3D* shape_a =
        &catalog->shapes[index_range(prng, catalog->shape_count)];
    const BallRigidGeneratedSceneShape3D* shape_b =
        &catalog->shapes[index_range(prng, catalog->shape_count)];
    const BallCollisionVec3 normal = direction(prng);
    const BallCollisionVec3 tangent = perpendicular(normal);
    const BallCollisionVec3 center = {
        range(prng, -0.35, 0.35),
        range(prng, -0.35, 0.35),
        range(prng, -0.35, 0.35)
    };
    const double gap = range(prng, 0.25, 0.65);
    const double center_distance =
        shape_a->bounding_radius_m + shape_b->bounding_radius_m + gap;
    const BallCollisionVec3 position_a =
        add(center, scale(normal, -0.5 * center_distance));
    const BallCollisionVec3 position_b =
        add(center, scale(normal, 0.5 * center_distance));
    const double speed_a = range(prng, 0.25, 0.75);
    const double speed_b = range(prng, 0.25, 0.75);
    const BallCollisionVec3 velocity_a =
        add(scale(normal, speed_a),
            scale(tangent, range(prng, -0.15, 0.15)));
    const BallCollisionVec3 velocity_b =
        add(scale(normal, -speed_b),
            scale(tangent, range(prng, -0.15, 0.15)));

    BallRigidGeneratedSceneDescriptor3D descriptor;
    memset(&descriptor, 0, sizeof(descriptor));
    descriptor.generator_version =
        BALL_RIGID_GENERATED_SCENE_GENERATOR_VERSION_3D;
    descriptor.seed = config->seed;
    descriptor.representation_role = config->representation_role;
    descriptor.attempts_used = attempt + 1;
    descriptor.maximum_attempts = config->maximum_attempts;
    descriptor.fixed_dt_s = 1.0 / 240.0;
    descriptor.maximum_ticks =
        BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D;
    descriptor.separation_hold_ticks =
        BALL_RIGID_GENERATED_SCENE_SEPARATION_HOLD_TICKS_3D;
    descriptor.episode_capacity =
        BALL_RIGID_GENERATED_SCENE_EPISODE_CAPACITY_3D;
    descriptor.initial_gap_m = gap;
    descriptor.initial_closing_speed_mps = speed_a + speed_b;
    snprintf(descriptor.schema, sizeof(descriptor.schema), "%s",
             BALL_RIGID_GENERATED_SCENE_SCHEMA_3D);
    snprintf(descriptor.generator_id, sizeof(descriptor.generator_id), "%s",
             BALL_RIGID_GENERATED_SCENE_GENERATOR_3D);
    snprintf(descriptor.prng_id, sizeof(descriptor.prng_id), "%s",
             BALL_RIGID_GENERATED_SCENE_PRNG_3D);
    fill_body(prng, shape_a,
              BALL_RIGID_GENERATED_SCENE_BODY_ID_BASE_3D,
              position_a, velocity_a, &descriptor.bodies[0]);
    fill_body(prng, shape_b,
              BALL_RIGID_GENERATED_SCENE_BODY_ID_BASE_3D + 1,
              position_b, velocity_b, &descriptor.bodies[1]);
    descriptor.generator_final_state = prng->state;
    descriptor.descriptor_digest =
        ball_rigid_generated_scene_descriptor_3d_digest(&descriptor);
    if (!ball_rigid_generated_scene_descriptor_3d_validate(&descriptor))
        return false;
    const BallCollisionVec3 delta = {
        position_b.x - position_a.x,
        position_b.y - position_a.y,
        position_b.z - position_a.z
    };
    const BallCollisionVec3 relative = {
        velocity_a.x - velocity_b.x,
        velocity_a.y - velocity_b.y,
        velocity_a.z - velocity_b.z
    };
    if (dot(delta, relative) <= 0.0)
        return false;
    *output = descriptor;
    return true;
}

bool ball_rigid_generated_scene_generate_3d(
    const BallRigidGeneratedSceneGeneratorConfig3D* config,
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallRigidGeneratedSceneDescriptor3D* output,
    BallRigidGeneratedSceneFailure3D* failure) {
    if (failure)
        *failure = BALL_RIGID_GENERATED_SCENE_FAILURE_3D_NONE;
    if (!config || !catalog || !output ||
        !ball_rigid_generated_scene_role_3d_name(
            config->representation_role) ||
        config->maximum_attempts == 0 ||
        config->maximum_attempts >
            BALL_RIGID_GENERATED_SCENE_MAX_ATTEMPTS_3D)
        return fail(failure, BALL_RIGID_GENERATED_SCENE_FAILURE_3D_INPUT);
    if (!ball_rigid_generated_scene_catalog_3d_validate(catalog) ||
        catalog->representation_role != config->representation_role)
        return fail(failure, BALL_RIGID_GENERATED_SCENE_FAILURE_3D_CATALOG);

    BallRigidGeneratedScenePrng3D prng;
    ball_rigid_generated_scene_prng_3d_seed(&prng, config->seed);
    for (uint32_t attempt = 0; attempt < config->maximum_attempts; ++attempt)
        if (generate_candidate(config, catalog, &prng, attempt, output))
            return true;
    return fail(failure,
                BALL_RIGID_GENERATED_SCENE_FAILURE_3D_ATTEMPT_CAPACITY);
}
