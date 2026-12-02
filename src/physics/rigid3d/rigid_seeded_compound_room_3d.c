#include "physics/rigid3d/rigid_seeded_compound_room_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"
#include "physics/rigid3d/rigid_gravity_frame_3d.h"

#define ROOM_PI 3.14159265358979323846

typedef struct RoomPrng {
    uint64_t state;
} RoomPrng;

static bool gravity_mode(BallRigidSeededCompoundRoomMode3D mode) {
    return mode == BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_3D ||
        mode ==
            BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_Z_UP_3D;
}

static bool z_up_mode(BallRigidSeededCompoundRoomMode3D mode) {
    return mode ==
        BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_Z_UP_3D;
}

static uint64_t prng_u64(RoomPrng* prng) {
    uint64_t value =
        (prng->state += UINT64_C(0x9e3779b97f4a7c15));
    value = (value ^ (value >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
    value = (value ^ (value >> 27)) * UINT64_C(0x94d049bb133111eb);
    return value ^ (value >> 31);
}

static double prng_unit(RoomPrng* prng) {
    return (double)(prng_u64(prng) >> 11) *
        (1.0 / 9007199254740992.0);
}

static double prng_range(RoomPrng* prng, double minimum, double maximum) {
    return minimum + (maximum - minimum) * prng_unit(prng);
}

static BallCollisionVec3 scale(BallCollisionVec3 value, double factor) {
    return ball_collision_geometry_vec3_scale(value, factor);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static bool finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static BallCollisionQuat3D axis_angle(
    BallCollisionVec3 axis, double angle) {
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(axis, &normal))
        return ball_collision_quat3d_identity();
    const double half = angle * 0.5;
    const double sine = sin(half);
    return (BallCollisionQuat3D){
        cos(half), normal.x * sine, normal.y * sine, normal.z * sine};
}

static BallCollisionVec3 rotate(
    BallCollisionQuat3D orientation, BallCollisionVec3 value) {
    const BallCollisionVec3 axis = {
        orientation.x, orientation.y, orientation.z};
    const BallCollisionVec3 cross =
        ball_collision_geometry_vec3_cross(axis, value);
    const BallCollisionVec3 double_cross =
        ball_collision_geometry_vec3_cross(axis, cross);
    return ball_collision_geometry_vec3_add(
        value,
        ball_collision_geometry_vec3_add(
            scale(cross, 2.0 * orientation.w),
            scale(double_cross, 2.0)));
}

static BallCollisionVec3 body_vertex_world(
    const BallRigid3DCompoundBody* body, size_t child_index,
    BallCollisionVec3 child_vertex) {
    const BallCollisionCompoundChild3D* child =
        &body->compound->children[child_index];
    const BallCollisionVec3 offset = sub(
        child->local_position_m,
        body->compound->local_center_of_mass_m);
    const BallCollisionVec3 local = ball_collision_geometry_vec3_add(
        offset, rotate(child->local_orientation, child_vertex));
    return ball_collision_geometry_vec3_add(
        body->body.position_m, rotate(body->body.orientation, local));
}

static bool build_box_asset(
    const char* id, BallCollisionVec3 half,
    BallCollisionConvexAsset3D* convex,
    BallCollisionCompoundAsset3D* compound) {
    const BallCollisionVec3 points[8] = {
        {-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},
        {half.x,half.y,-half.z},{-half.x,half.y,-half.z},
        {-half.x,-half.y,half.z},{half.x,-half.y,half.z},
        {half.x,half.y,half.z},{-half.x,half.y,half.z}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!ball_collision_convex_hull_build_3d_from_points(
            id, points, 8, convex, &hull_failure))
        return false;
    BallCollisionCompoundChild3D child = {
        .child_id = "seeded_room_box",
        .asset = convex,
        .local_orientation = {1.0, 0.0, 0.0, 0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    return ball_collision_compound_asset_3d_build(
        id, &child, 1, true, compound, &compound_failure);
}

static double bounding_radius(
    const BallCollisionCompoundAsset3D* compound) {
    double maximum_squared = 0.0;
    for (int mask = 0; mask < 8; ++mask) {
        const BallCollisionVec3 point = {
            (mask & 1) ? compound->local_aabb.max_m.x
                       : compound->local_aabb.min_m.x,
            (mask & 2) ? compound->local_aabb.max_m.y
                       : compound->local_aabb.min_m.y,
            (mask & 4) ? compound->local_aabb.max_m.z
                       : compound->local_aabb.min_m.z};
        const BallCollisionVec3 centered = sub(
            point, compound->local_center_of_mass_m);
        const double squared =
            ball_collision_geometry_vec3_dot(centered, centered);
        maximum_squared = fmax(maximum_squared, squared);
    }
    return sqrt(maximum_squared);
}

static double kinetic_energy(const BallRigidBody3D* body) {
    const double linear =
        0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(
            body->velocity_mps, body->velocity_mps);
    const double angular = 0.5 * (
        body->inertia_kg_m2.x * body->angular_velocity_radps.x *
            body->angular_velocity_radps.x +
        body->inertia_kg_m2.y * body->angular_velocity_radps.y *
            body->angular_velocity_radps.y +
        body->inertia_kg_m2.z * body->angular_velocity_radps.z *
            body->angular_velocity_radps.z);
    return linear + angular;
}

static bool dynamic_aabb(
    const BallRigidSeededCompoundRoomState3D* state,
    BallCollisionAabb3D* output) {
    if (!state || !output ||
        !ball_rigid3d_compound_body_validate(&state->bodies[0]))
        return false;
    BallCollisionAabb3D aabb = {
        .min_m = {INFINITY, INFINITY, INFINITY},
        .max_m = {-INFINITY, -INFINITY, -INFINITY}};
    const BallRigid3DCompoundBody* body = &state->bodies[0];
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child].asset;
        for (size_t vertex = 0; vertex < asset->vertex_count; ++vertex) {
            const BallCollisionVec3 point =
                body_vertex_world(
                    body, child, asset->local_vertices[vertex]);
            aabb.min_m.x = fmin(aabb.min_m.x, point.x);
            aabb.min_m.y = fmin(aabb.min_m.y, point.y);
            aabb.min_m.z = fmin(aabb.min_m.z, point.z);
            aabb.max_m.x = fmax(aabb.max_m.x, point.x);
            aabb.max_m.y = fmax(aabb.max_m.y, point.y);
            aabb.max_m.z = fmax(aabb.max_m.z, point.z);
        }
    }
    if (!finite_vec(aabb.min_m) || !finite_vec(aabb.max_m))
        return false;
    *output = aabb;
    return true;
}

static bool contained(
    const BallRigidSeededCompoundRoomState3D* state) {
    BallCollisionAabb3D aabb;
    if (!dynamic_aabb(state, &aabb))
        return false;
    const double tolerance =
        BALL_RIGID_SEEDED_COMPOUND_ROOM_MAX_PENETRATION_M_3D;
    if (z_up_mode(state->mode))
        return aabb.min_m.x >= -3.6 - tolerance &&
            aabb.max_m.x <= 3.6 + tolerance &&
            aabb.min_m.y >= -2.6 - tolerance &&
            aabb.max_m.y <= 2.6 + tolerance &&
            aabb.min_m.z >= -tolerance &&
            aabb.max_m.z <= 5.0 + tolerance;
    return
        aabb.min_m.x >=
            -3.6 - tolerance &&
        aabb.max_m.x <=
            3.6 + tolerance &&
        aabb.min_m.y >=
            -tolerance &&
        aabb.max_m.y <=
            5.0 + tolerance &&
        aabb.min_m.z >=
            -2.6 - tolerance &&
        aabb.max_m.z <=
            2.6 + tolerance;
}

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const unsigned char* bytes = data;
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    return hash_bytes(hash, &value, sizeof(value));
}

static uint64_t hash_double(uint64_t hash, double value) {
    return hash_bytes(hash, &value, sizeof(value));
}

static uint64_t descriptor_digest(
    const BallRigidSeededCompoundRoomState3D* state) {
    uint64_t hash = UINT64_C(1469598103934665603);
    const char* schema = z_up_mode(state->mode)
        ? BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_Z_UP_SCHEMA_3D
        : gravity_mode(state->mode)
            ? BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_SCHEMA_3D
            : BALL_RIGID_SEEDED_COMPOUND_ROOM_SCHEMA_3D;
    hash = hash_bytes(hash, schema, strlen(schema));
    if (z_up_mode(state->mode))
        hash = hash_bytes(hash, state->coordinate_system,
            strlen(state->coordinate_system));
    hash = hash_u64(hash, state->seed);
    hash = hash_u64(hash, (uint64_t)state->fixture_id);
    hash = hash_bytes(hash, state->artifact.metadata.source_sha256,
        strlen(state->artifact.metadata.source_sha256));
    hash = hash_bytes(hash, &state->initial_position_m,
        sizeof(state->initial_position_m));
    hash = hash_bytes(hash, &state->initial_orientation,
        sizeof(state->initial_orientation));
    hash = hash_bytes(hash, &state->initial_velocity_mps,
        sizeof(state->initial_velocity_mps));
    return hash_bytes(hash, &state->initial_angular_velocity_radps,
        sizeof(state->initial_angular_velocity_radps));
}

static bool configure(
    BallRigidSeededCompoundRoomState3D* state, uint64_t seed,
    BallRigidSeededCompoundRoomMode3D mode) {
    RoomPrng prng = {.state = seed};
    state->seed = seed;
    state->next_seed = prng_u64(&prng);
    state->fixed_dt_s = 1.0 / 240.0;
    state->mode = mode;
    state->coordinate_system = z_up_mode(mode)
        ? BALL_RIGID_COORDINATE_SYSTEM_3D
        : "right_handed_y_up_meters_legacy_v1";
    state->gravity_mps2 = gravity_mode(mode)
        ? z_up_mode(mode)
            ? ball_rigid_gravity_z_up_3d(6.0)
            : ball_collision_vec3(0.0, -6.0, 0.0)
        : ball_collision_vec3(0.0, 0.0, 0.0);
    state->fixture_id = (BallCollisionRepresentationFixtureId3D)(
        BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET +
        (prng_u64(&prng) % 4u));
    const BallCollisionRepresentationFixture3D* fixture =
        ball_collision_representation_fixture_3d_get(state->fixture_id);
    BallCollisionRepresentationInstalledFailure3D installed_failure;
    if (!fixture ||
        !ball_collision_representation_installed_3d_load(
            state->asset_root, fixture->calibration_id, "compiler_output",
            &state->artifact, &installed_failure))
        return false;
    state->calibration_id = fixture->calibration_id;
    if (z_up_mode(mode) &&
        !ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(
            &state->artifact))
        return false;
    state->dynamic_compound = &state->artifact.owned.compound;
    const BallCollisionVec3 floor_half =
        ball_collision_vec3(3.6, 0.50, 2.6);
    const BallCollisionVec3 x_wall_half =
        ball_collision_vec3(0.50, 2.5, 2.6);
    const BallCollisionVec3 last_wall_half =
        ball_collision_vec3(3.6, 2.5, 0.50);
    if (!build_box_asset("seeded_room_floor", floor_half,
            &state->room_convex[0], &state->room_compound[0]) ||
        !build_box_asset("seeded_room_x_wall", x_wall_half,
            &state->room_convex[1], &state->room_compound[1]) ||
        !build_box_asset("seeded_room_z_wall", last_wall_half,
            &state->room_convex[2], &state->room_compound[2]))
        return false;
    if (z_up_mode(mode))
        for (size_t asset = 0; asset < 3; ++asset)
            if (!ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
                    &state->room_convex[asset], 1,
                    &state->room_compound[asset]))
                return false;

    const double radius = bounding_radius(state->dynamic_compound);
    const double x_span = 3.35 - radius;
    const double y_min = radius + 0.25;
    const double y_max = 4.75 - radius;
    const double z_span = 2.35 - radius;
    if (!(radius > 0.0) || !(x_span > 0.1) ||
        !(y_max > y_min) || !(z_span > 0.1))
        return false;
    const BallCollisionVec3 legacy_position = ball_collision_vec3(
        prng_range(&prng, -x_span, x_span),
        prng_range(&prng, y_min, y_max),
        prng_range(&prng, -z_span, z_span));
    BallCollisionVec3 axis = ball_collision_vec3(
        prng_range(&prng, -1.0, 1.0),
        prng_range(&prng, -1.0, 1.0),
        prng_range(&prng, -1.0, 1.0));
    if (!ball_collision_geometry_vec3_normalize(axis, &axis))
        axis = ball_collision_vec3(0.0, 1.0, 0.0);
    const BallCollisionQuat3D legacy_orientation = axis_angle(
        axis, prng_range(&prng, -ROOM_PI, ROOM_PI));
    BallCollisionVec3 direction = ball_collision_vec3(
        (prng_u64(&prng) & 1u ? 1.0 : -1.0) *
            prng_range(&prng, 0.45, 1.0),
        (prng_u64(&prng) & 1u ? 1.0 : -1.0) *
            prng_range(&prng, 0.45, 1.0),
        (prng_u64(&prng) & 1u ? 1.0 : -1.0) *
            prng_range(&prng, 0.45, 1.0));
    if (!ball_collision_geometry_vec3_normalize(direction, &direction))
        return false;
    const BallCollisionVec3 legacy_velocity = scale(
        direction, prng_range(&prng, 1.20, 2.00));
    BallCollisionVec3 legacy_angular_velocity = ball_collision_vec3(
        prng_range(&prng, -1.10, 1.10),
        prng_range(&prng, -1.10, 1.10),
        prng_range(&prng, -1.10, 1.10));
    if (length(legacy_angular_velocity) < 0.25)
        legacy_angular_velocity.x += 0.40;
    state->initial_position_m = z_up_mode(mode)
        ? ball_rigid_coordinate_y_up_to_z_up_vec_3d(legacy_position)
        : legacy_position;
    state->initial_velocity_mps = z_up_mode(mode)
        ? ball_rigid_coordinate_y_up_to_z_up_vec_3d(legacy_velocity)
        : legacy_velocity;
    state->initial_angular_velocity_radps = z_up_mode(mode)
        ? ball_rigid_coordinate_y_up_to_z_up_vec_3d(legacy_angular_velocity)
        : legacy_angular_velocity;
    if (z_up_mode(mode)) {
        if (!ball_rigid_coordinate_y_up_to_z_up_quat_3d(
                legacy_orientation, &state->initial_orientation))
            return false;
    } else
        state->initial_orientation = legacy_orientation;

    const BallRigidBodyMaterial3D body_material =
        ball_rigid_body_material_3d(0.42, 0.28);
    const BallRigidBodyMaterial3D room_material =
        ball_rigid_body_material_3d(0.42, 0.36);
    if (!ball_rigid3d_compound_body_init_dynamic(
            &state->bodies[0],
            BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D,
            state->dynamic_compound,
            state->initial_position_m, state->initial_velocity_mps,
            prng_range(&prng, 0.90, 1.80), body_material))
        return false;
    state->bodies[0].body.orientation = state->initial_orientation;
    state->bodies[0].body.angular_velocity_radps =
        state->initial_angular_velocity_radps;
    const BallCollisionVec3 legacy_centers[6] = {
        {0.0,-0.50,0.0},{0.0,5.50,0.0},
        {-4.10,2.50,0.0},{4.10,2.50,0.0},
        {0.0,2.50,-3.10},{0.0,2.50,3.10}};
    const BallCollisionVec3 z_up_centers[6] = {
        {0.0,0.0,-0.50},{0.0,0.0,5.50},
        {-4.10,0.0,2.50},{4.10,0.0,2.50},
        {0.0,-3.10,2.50},{0.0,3.10,2.50}};
    const BallCollisionVec3* centers = z_up_mode(mode)
        ? z_up_centers : legacy_centers;
    const size_t assets[6] = {0,0,1,1,2,2};
    for (size_t wall = 0;
         wall < BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_COUNT_3D; ++wall)
        if (!ball_rigid3d_compound_body_init_static(
                &state->bodies[wall + 1],
                BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_BODY_ID_BASE_3D +
                    (int)wall,
                &state->room_compound[assets[wall]], centers[wall],
                ball_collision_quat3d_identity(), room_material))
            return false;
    ball_rigid3d_compound_constraint_world_init(&state->world);
    for (size_t body = 0;
         body < BALL_RIGID_SEEDED_COMPOUND_ROOM_BODY_COUNT_3D; ++body)
        if (!ball_rigid3d_compound_constraint_world_add_body(
                &state->world, &state->bodies[body]))
            return false;
    state->world_config = z_up_mode(mode)
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    state->world_config.solve_passes = 24;
    state->world_config.pair_solver.velocity_iterations = 24;
    state->world_config.pair_solver.warm_start_factor = 0.0;
    state->world_config.pair_solver.enable_angular_position_correction = true;
    state->world_config.pair_solver.max_angular_position_correction_rad = 0.01;
    state->world_config.pair_solver.restitution_velocity_threshold_mps = 0.10;
    state->initial_kinetic_energy_j = kinetic_energy(&state->bodies[0].body);
    state->maximum_kinetic_energy_j = state->initial_kinetic_energy_j;
    state->finite_state = true;
    state->initially_separated = contained(state);
    state->room_contained = state->initially_separated;
    state->descriptor_digest = descriptor_digest(state);
    state->initialized = true;
    return state->initially_separated &&
        ball_rigid_seeded_compound_room_3d_validate(state);
}

bool ball_rigid_seeded_compound_room_3d_profile(
    const char* profile_name) {
    return profile_name &&
        (strcmp(profile_name,
                BALL_RIGID_SEEDED_COMPOUND_ROOM_PROFILE_3D) == 0 ||
         strcmp(profile_name,
                BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_PROFILE_3D) == 0 ||
         strcmp(profile_name,
                BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_Z_UP_PROFILE_3D) ==
            0);
}

bool ball_rigid_seeded_compound_room_3d_init(
    const char* asset_root, uint64_t seed,
    BallRigidSeededCompoundRoomState3D* state) {
    return ball_rigid_seeded_compound_room_3d_init_for_profile(
        asset_root, BALL_RIGID_SEEDED_COMPOUND_ROOM_PROFILE_3D, seed, state);
}

bool ball_rigid_seeded_compound_room_3d_init_for_profile(
    const char* asset_root, const char* profile_name, uint64_t seed,
    BallRigidSeededCompoundRoomState3D* state) {
    if (!asset_root || !asset_root[0] || !state)
        return false;
    const BallRigidSeededCompoundRoomMode3D mode = profile_name &&
        strcmp(profile_name,
            BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_Z_UP_PROFILE_3D) == 0
        ? BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_Z_UP_3D
        : profile_name && strcmp(profile_name,
            BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_PROFILE_3D) == 0
            ? BALL_RIGID_SEEDED_COMPOUND_ROOM_GRAVITY_SETTLEMENT_3D
            : BALL_RIGID_SEEDED_COMPOUND_ROOM_FREE_FLIGHT_3D;
    if (!ball_rigid_seeded_compound_room_3d_profile(profile_name))
        return false;
    memset(state, 0, sizeof(*state));
    ball_collision_representation_artifact_3d_init(&state->artifact);
    if (snprintf(state->asset_root, sizeof(state->asset_root), "%s",
                 asset_root) >= (int)sizeof(state->asset_root) ||
        !configure(state, seed, mode)) {
        ball_rigid_seeded_compound_room_3d_free(state);
        return false;
    }
    return true;
}

bool ball_rigid_seeded_compound_room_3d_reset(
    BallRigidSeededCompoundRoomState3D* state, uint64_t seed) {
    if (!state || !state->asset_root[0])
        return false;
    char asset_root[sizeof(state->asset_root)];
    const BallRigidSeededCompoundRoomMode3D mode = state->mode;
    memcpy(asset_root, state->asset_root, sizeof(asset_root));
    ball_rigid_seeded_compound_room_3d_free(state);
    ball_collision_representation_artifact_3d_init(&state->artifact);
    memcpy(state->asset_root, asset_root, sizeof(state->asset_root));
    if (!configure(state, seed, mode)) {
        ball_rigid_seeded_compound_room_3d_free(state);
        return false;
    }
    return true;
}

static void collect_contacts(
    BallRigidSeededCompoundRoomState3D* state,
    BallCollisionVec3 velocity_before,
    BallCollisionVec3 angular_before) {
    bool contact = false;
    for (size_t i = 0; i < state->latest_step.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_step.constraints[i];
        const bool dynamic_a =
            constraint->body_a_id ==
            BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D;
        const bool dynamic_b =
            constraint->body_b_id ==
            BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D;
        if (!dynamic_a && !dynamic_b)
            continue;
        const int wall_id =
            dynamic_a ? constraint->body_b_id : constraint->body_a_id;
        const int wall =
            wall_id - BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_BODY_ID_BASE_3D;
        if (wall >= 0 &&
            wall < BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_COUNT_3D)
            state->contacted_wall_mask |= UINT64_C(1) << wall;
        for (size_t point = 0;
             point < constraint->contacts.contact_count; ++point) {
            const BallRigidCompoundContactPoint3D* contact_point =
                &constraint->contacts.contacts[point];
            const size_t child =
                dynamic_a ? contact_point->child_a : contact_point->child_b;
            if (child < 64)
                state->contacted_child_mask |= UINT64_C(1) << child;
        }
        contact = true;
    }
    if (!contact)
        return;
    ++state->contact_frames;
    const double linear_change = length(sub(
        state->bodies[0].body.velocity_mps, velocity_before));
    const double angular_change = length(sub(
        state->bodies[0].body.angular_velocity_radps, angular_before));
    state->maximum_linear_response_mps = fmax(
        state->maximum_linear_response_mps, linear_change);
    state->maximum_angular_response_radps = fmax(
        state->maximum_angular_response_radps, angular_change);
    if (linear_change > 1.0e-8 || angular_change > 1.0e-8)
        ++state->response_frames;
}

static bool support_patch_valid(const BallRigid3DSupportPatch* patch) {
    return patch && patch->non_collinear && patch->center_inside &&
        patch->hull_point_count >= 3 && patch->projected_area_m2 > 1.0e-4;
}

static void update_gravity_settlement(
    BallRigidSeededCompoundRoomState3D* state) {
    state->floor_contact = false;
    state->direct_floor_support = false;
    state->support_patch = (BallRigid3DSupportPatch){0};
    BallCollisionVec3 support_points[BALL_RIGID_COMPOUND_3D_MAX_CONTACTS];
    size_t support_count = 0;
    for (size_t i = 0; i < state->latest_step.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_step.constraints[i];
        const bool floor_pair =
            (constraint->body_a_id ==
                 BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D &&
             constraint->body_b_id ==
                 BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_BODY_ID_BASE_3D) ||
            (constraint->body_b_id ==
                 BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D &&
             constraint->body_a_id ==
                 BALL_RIGID_SEEDED_COMPOUND_ROOM_WALL_BODY_ID_BASE_3D);
        if (!floor_pair)
            continue;
        state->floor_contact = true;
        for (size_t point = 0;
             point < constraint->contacts.contact_count &&
             support_count < BALL_RIGID_COMPOUND_3D_MAX_CONTACTS; ++point)
            support_points[support_count++] =
                constraint->contacts.contacts[point].point_m;
    }
    if (state->floor_contact && state->first_floor_contact_tick == 0)
        state->first_floor_contact_tick = state->frame;
    if (support_count > 0)
        (void)ball_rigid3d_support_points_analyze(
            support_points, support_count, state->world_config.support_up,
            state->bodies[0].body.position_m,
            1.0e-5, 1.0e-4, 0.008, &state->support_patch);
    if (support_count > 0 && !support_patch_valid(&state->support_patch))
        (void)ball_rigid3d_compound_supporting_face_patch(
            &state->bodies[0], state->world_config.support_up,
            0.025, 1.0e-5, 1.0e-4, 0.008, &state->support_patch);
    state->direct_floor_support = support_patch_valid(&state->support_patch);

    BallRigidBody3D* body = &state->bodies[0].body;
    const double linear = length(body->velocity_mps);
    const double angular = length(body->angular_velocity_radps);
    if (state->direct_floor_support && linear <= 0.045 && angular <= 0.070)
        ++state->support_candidate_ticks;
    else
        state->support_candidate_ticks = 0;
    if (!state->sleeping &&
        state->support_candidate_ticks >=
            BALL_RIGID_SEEDED_COMPOUND_GRAVITY_SLEEP_CANDIDATE_TICKS_3D) {
        state->sleeping = true;
        state->sleep_entered_tick = state->frame;
        body->velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
        body->angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
    }
    if (state->sleeping) {
        ++state->sleeping_hold_ticks;
        state->maximum_settled_linear_speed_mps = fmax(
            state->maximum_settled_linear_speed_mps, length(body->velocity_mps));
        state->maximum_settled_angular_speed_radps = fmax(
            state->maximum_settled_angular_speed_radps,
            length(body->angular_velocity_radps));
    }
}

bool ball_rigid_seeded_compound_room_3d_step(
    BallRigidSeededCompoundRoomState3D* state) {
    if (!ball_rigid_seeded_compound_room_3d_validate(state))
        return false;
    BallRigidBody3D* body = &state->bodies[0].body;
    if (state->sleeping) {
        ++state->frame;
        ++state->sleeping_hold_ticks;
        return true;
    }
    const BallCollisionVec3 velocity_before = body->velocity_mps;
    const BallCollisionVec3 angular_before =
        body->angular_velocity_radps;
    if (gravity_mode(state->mode) &&
        !ball_rigid_gravity_integrate_velocity_3d(
            body, state->gravity_mps2, state->fixed_dt_s))
        return false;
    body->position_m = ball_collision_geometry_vec3_add(
        body->position_m, scale(body->velocity_mps, state->fixed_dt_s));
    if (!ball_rigid_body_integrate_orientation_3d(
            body, state->fixed_dt_s) ||
        !ball_rigid3d_compound_constraint_world_step(
            &state->world, state->frame + 1,
            &state->world_config, &state->latest_step)) {
        state->finite_state = false;
        return false;
    }
    ++state->frame;
    state->capacity_pressure |= state->latest_step.capacity_pressure ||
        state->latest_step.dropped_contacts > 0;
    state->maximum_penetration_m = fmax(
        state->maximum_penetration_m,
        state->latest_step.maximum_penetration_m);
    state->maximum_position_correction_m = fmax(
        state->maximum_position_correction_m,
        state->latest_step.maximum_split_correction_m);
    for (size_t i = 0; i < state->latest_step.constraints_solved; ++i)
        state->maximum_position_correction_m = fmax(
            state->maximum_position_correction_m,
            state->latest_step.constraints[i].solver.position_correction_m);
    collect_contacts(state, velocity_before, angular_before);
    if (gravity_mode(state->mode)) {
        body->velocity_mps = scale(
            body->velocity_mps, exp(-0.08 * state->fixed_dt_s));
        body->angular_velocity_radps = scale(
            body->angular_velocity_radps, exp(-0.12 * state->fixed_dt_s));
        update_gravity_settlement(state);
    }
    const double energy = kinetic_energy(body);
    state->maximum_kinetic_energy_j = fmax(
        state->maximum_kinetic_energy_j, energy);
    state->finite_state =
        ball_rigid3d_compound_body_validate(&state->bodies[0]) &&
        isfinite(energy);
    state->room_contained &= contained(state);
    return state->finite_state && state->room_contained &&
        !state->capacity_pressure;
}

bool ball_rigid_seeded_compound_room_3d_validate(
    const BallRigidSeededCompoundRoomState3D* state) {
    return state && state->initialized && state->asset_root[0] &&
        state->calibration_id &&
        state->fixture_id >=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET &&
        state->fixture_id <=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT &&
        state->fixed_dt_s == 1.0 / 240.0 &&
        (state->mode == BALL_RIGID_SEEDED_COMPOUND_ROOM_FREE_FLIGHT_3D ||
         gravity_mode(state->mode)) &&
        state->coordinate_system && state->dynamic_compound &&
        state->descriptor_digest != 0 &&
        state->finite_state && state->initially_separated &&
        state->room_contained && !state->capacity_pressure &&
        isfinite(state->initial_kinetic_energy_j) &&
        state->initial_kinetic_energy_j >= 0.0 &&
        ball_rigid3d_compound_constraint_world_validate(&state->world);
}

/* Authored tick-zero admission only; assets and solver policy remain owned. */
bool ball_rigid_seeded_compound_room_3d_set_initial_body(
    BallRigidSeededCompoundRoomState3D* state, const BallRigidBody3D* body) {
    if (!state || !body || state->frame != 0 || !state->initialized ||
        body->id != state->bodies[0].body.id || body->is_static ||
        !ball_rigid_body_validate_3d(body)) return false;
    state->bodies[0].body = *body;
    state->initial_position_m = body->position_m;
    state->initial_orientation = body->orientation;
    state->initial_velocity_mps = body->velocity_mps;
    state->initial_angular_velocity_radps = body->angular_velocity_radps;
    state->initial_kinetic_energy_j = kinetic_energy(body);
    state->maximum_kinetic_energy_j = state->initial_kinetic_energy_j;
    state->room_contained = contained(state);
    state->initially_separated = state->room_contained;
    state->descriptor_digest = descriptor_digest(state);
    return ball_rigid_seeded_compound_room_3d_validate(state);
}

uint64_t ball_rigid_seeded_compound_room_3d_state_digest(
    const BallRigidSeededCompoundRoomState3D* state) {
    if (!state)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, state->descriptor_digest);
    hash = hash_u64(hash, state->frame);
    hash = hash_bytes(hash, &state->bodies[0].body.position_m,
        sizeof(state->bodies[0].body.position_m));
    hash = hash_bytes(hash, &state->bodies[0].body.orientation,
        sizeof(state->bodies[0].body.orientation));
    hash = hash_bytes(hash, &state->bodies[0].body.velocity_mps,
        sizeof(state->bodies[0].body.velocity_mps));
    hash = hash_bytes(hash, &state->bodies[0].body.angular_velocity_radps,
        sizeof(state->bodies[0].body.angular_velocity_radps));
    hash = hash_u64(hash, state->contacted_wall_mask);
    hash = hash_u64(hash, state->contacted_child_mask);
    hash = hash_u64(hash, state->contact_frames);
    hash = hash_u64(hash, state->response_frames);
    hash = hash_double(hash, state->maximum_penetration_m);
    hash = hash_double(hash, state->maximum_position_correction_m);
    hash = hash_double(hash, state->maximum_kinetic_energy_j);
    hash = hash_u64(hash, state->finite_state);
    hash = hash_u64(hash, state->room_contained);
    hash = hash_u64(hash, state->capacity_pressure);
    if (gravity_mode(state->mode)) {
        hash = hash_u64(hash, state->mode);
        hash = hash_u64(hash, state->floor_contact);
        hash = hash_u64(hash, state->direct_floor_support);
        hash = hash_u64(hash, state->support_candidate_ticks);
        hash = hash_u64(hash, state->sleeping);
        hash = hash_u64(hash, state->sleep_entered_tick);
        hash = hash_u64(hash, state->sleeping_hold_ticks);
    }
    return hash;
}

void ball_rigid_seeded_compound_room_3d_free(
    BallRigidSeededCompoundRoomState3D* state) {
    if (!state)
        return;
    for (size_t asset = 0; asset < 3; ++asset) {
        ball_collision_compound_asset_3d_free(&state->room_compound[asset]);
        ball_collision_convex_asset_3d_free(&state->room_convex[asset]);
    }
    ball_collision_representation_artifact_3d_free(&state->artifact);
    memset(state, 0, sizeof(*state));
}
