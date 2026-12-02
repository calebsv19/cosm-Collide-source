#include "physics/rigid3d/rigid_mixed_convex_persistence_audit_3d.h"

#include "physics/collision3d/collision_convex_hull_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    MIXED_PAIR_COUNT = 4,
    MIXED_BODY_COUNT = MIXED_PAIR_COUNT * 2,
    MIXED_ORDER_COUNT = 2,
    MIXED_FRAME_COUNT = 960,
    MIXED_EXPIRY_BEGIN_FRAME = 320,
    MIXED_EXPIRY_CONFIRMED_FRAME = 322,
    MIXED_REENTRY_FRAME = 325,
    MIXED_SCALE_RESET_FRAME = 640
};

static const uint64_t MIXED_FIXTURE_SEED = UINT64_C(0x5032385335390001);
static const double MIXED_CENTERS_X[MIXED_PAIR_COUNT] = {-12.0, -4.0, 4.0, 12.0};

typedef enum MixedShapeKind {
    MIXED_SHAPE_SPHERE = 0,
    MIXED_SHAPE_BOX,
    MIXED_SHAPE_WEDGE,
    MIXED_SHAPE_BEVELED
} MixedShapeKind;

typedef struct MixedPairKind {
    MixedShapeKind a;
    MixedShapeKind b;
    int source_pair_index;
} MixedPairKind;

static const MixedPairKind MIXED_PAIRS[MIXED_PAIR_COUNT] = {
    {MIXED_SHAPE_SPHERE, MIXED_SHAPE_BOX, 0},
    {MIXED_SHAPE_BOX, MIXED_SHAPE_WEDGE, 1},
    {MIXED_SHAPE_WEDGE, MIXED_SHAPE_BEVELED, 4},
    {MIXED_SHAPE_BEVELED, MIXED_SHAPE_BOX, 2}
};

typedef struct MixedAuditBody {
    BallRigidBody3D body;
    const BallCollisionConvexHull3D* hull;
} MixedAuditBody;

typedef struct MixedAuditWorld {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallRigid3DConvexConstraintWorld world;
    MixedAuditBody bodies[MIXED_BODY_COUNT];
    BallRigid3DContactCacheBinding expiry_binding;
    BallRigid3DContactCacheBinding scale_binding;
    unsigned long expiry_pair_generation;
    unsigned long expiry_control_generations[MIXED_PAIR_COUNT - 1];
    unsigned long scale_control_generations[MIXED_PAIR_COUNT - 1];
    int previous_feature[MIXED_PAIR_COUNT];
    int previous_family[MIXED_PAIR_COUNT];
} MixedAuditWorld;

typedef struct MixedFramePairSnapshot {
    bool present;
    BallConvexManifoldFeatureKind3D feature_kind;
    BallRigid3DConvexManifoldSolverResult solver_result;
    BallRigid3DContactCacheBinding binding;
    double normalized_penetration;
} MixedFramePairSnapshot;

typedef struct MixedFrameSnapshot {
    int constraint_count;
    MixedFramePairSnapshot pairs[MIXED_PAIR_COUNT];
} MixedFrameSnapshot;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scaled(BallCollisionVec3 value, double factor) {
    return ball_collision_geometry_vec3_scale(value, factor);
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static void update_max(double* value, double candidate) {
    if (candidate > *value) *value = candidate;
}

static uint64_t rng_next(uint64_t* state) {
    *state = *state * UINT64_C(6364136223846793005) +
        UINT64_C(1442695040888963407);
    return *state;
}

static double rng_unit(uint64_t* state) {
    return (double)(rng_next(state) >> 11) *
        (1.0 / 9007199254740992.0);
}

static double rng_range(uint64_t* state, double low, double high) {
    return low + (high - low) * rng_unit(state);
}

static BallCollisionVec3 rng_direction(uint64_t* state) {
    for (int attempt = 0; attempt < 16; ++attempt) {
        const BallCollisionVec3 value = ball_collision_vec3(
            rng_range(state, -1.0, 1.0), rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0));
        BallCollisionVec3 normalized;
        if (ball_collision_geometry_vec3_normalize(value, &normalized))
            return normalized;
    }
    return ball_collision_vec3(1.0, 0.0, 0.0);
}

static BallCollisionQuat3D axis_angle(BallCollisionVec3 axis, double angle) {
    const double sine = sin(0.5 * angle);
    return (BallCollisionQuat3D){cos(0.5 * angle), axis.x * sine,
        axis.y * sine, axis.z * sine};
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a,
    BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q,
    BallCollisionVec3 value) {
    const BallCollisionVec3 axis = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv =
        ball_collision_geometry_vec3_cross(axis, value);
    const BallCollisionVec3 uuv =
        ball_collision_geometry_vec3_cross(axis, uv);
    return add(value, add(scaled(uv, 2.0 * q.w), scaled(uuv, 2.0)));
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}

static int feature_family(BallConvexManifoldFeatureKind3D kind) {
    if (kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
        kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B) return 1;
    if (kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE) return 2;
    if (kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK) return 3;
    return 0;
}

static const BallCollisionConvexHull3D* shape_hull(
    const MixedAuditWorld* state, MixedShapeKind kind) {
    if (kind == MIXED_SHAPE_WEDGE) return &state->wedge;
    if (kind == MIXED_SHAPE_BEVELED) return &state->beveled;
    return NULL;
}

static bool body_shape(const MixedAuditBody* body, BallGjkShape3D* out_shape) {
    if (body == NULL || out_shape == NULL) return false;
    if (body->hull != NULL) {
        const BallCollisionVec3 origin = sub(body->body.position_m,
            rotate(body->body.orientation, body->hull->local_centroid_m));
        *out_shape = ball_gjk_shape_3d_hull(
            body->hull, origin, body->body.orientation);
    } else if (body->body.shape.kind == BALL_COLLISION_SHAPE_3D_SPHERE) {
        *out_shape = ball_gjk_shape_3d_sphere(body->body.position_m,
            body->body.shape.data.sphere.radius_m);
    } else if (body->body.shape.kind == BALL_COLLISION_SHAPE_3D_BOX) {
        *out_shape = ball_gjk_shape_3d_box(body->body.position_m,
            body->body.orientation, body->body.shape.data.box.half_extents_m);
    } else {
        return false;
    }
    return ball_gjk_shape_3d_validate(out_shape);
}

static bool support_radius(const MixedAuditBody* body,
    BallCollisionVec3 direction, double* out_radius) {
    BallGjkShape3D shape;
    BallCollisionVec3 point;
    if (out_radius == NULL || !body_shape(body, &shape) ||
        !ball_gjk_shape_support_3d(&shape, direction, &point)) return false;
    const double radius = dot(sub(point, body->body.position_m), direction);
    if (!(radius > 0.0) || !isfinite(radius)) return false;
    *out_radius = radius;
    return true;
}

static bool init_body(MixedAuditWorld* state, MixedAuditBody* out,
    MixedShapeKind kind, int id, bool is_static) {
    const BallRigidBodyMaterial3D material =
        ball_rigid_body_material_3d(0.0, 0.0);
    const BallCollisionVec3 zero = ball_collision_vec3(0.0, 0.0, 0.0);
    memset(out, 0, sizeof(*out));
    out->hull = shape_hull(state, kind);
    if (out->hull != NULL) {
        BallRigid3DConvexBody convex;
        const bool ok = is_static
            ? ball_rigid3d_convex_body_init_static(&convex, id, out->hull,
                zero, ball_collision_quat3d_identity(), material)
            : ball_rigid3d_convex_body_init_dynamic(&convex, id, out->hull,
                zero, zero, 1.5, material);
        if (!ok) return false;
        out->body = convex.body;
        return true;
    }
    const BallCollisionShape3D shape = kind == MIXED_SHAPE_SPHERE
        ? ball_collision_shape_3d_sphere(0.35)
        : ball_collision_shape_3d_box(ball_collision_vec3(0.58, 0.49, 0.53));
    return is_static
        ? ball_rigid_body_init_static_3d(&out->body, id, shape, zero,
            ball_collision_quat3d_identity(), material)
        : ball_rigid_body_init_dynamic_3d(&out->body, id, shape, zero, zero,
            1.5, material);
}

static bool init_world(MixedAuditWorld* state, bool reverse_registration) {
    memset(state, 0, sizeof(*state));
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
        state->previous_feature[pair] = -1;
        state->previous_family[pair] = -1;
    }
    if (!ball_collision_convex_hull_3d_wedge_fixture(&state->wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&state->beveled))
        return false;
    ball_rigid3d_convex_constraint_world_init(&state->world);
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
        if (!init_body(state, &state->bodies[2*pair], MIXED_PAIRS[pair].a,
                5900 + 2*pair, true) ||
            !init_body(state, &state->bodies[2*pair+1], MIXED_PAIRS[pair].b,
                5901 + 2*pair, false)) return false;
    }
    if (reverse_registration) {
        for (int pair = MIXED_PAIR_COUNT - 1; pair >= 0; --pair) {
            for (int side = 1; side >= 0; --side) {
                MixedAuditBody* body = &state->bodies[2*pair + side];
                if (!ball_rigid3d_convex_constraint_world_add_body(
                        &state->world, &body->body, body->hull)) return false;
            }
        }
    } else {
        for (int i = 0; i < MIXED_BODY_COUNT; ++i)
            if (!ball_rigid3d_convex_constraint_world_add_body(&state->world,
                    &state->bodies[i].body, state->bodies[i].hull)) return false;
    }
    return ball_rigid3d_convex_constraint_world_validate(&state->world);
}

static uint64_t pair_seed(int pair, int frame) {
    int source = MIXED_PAIRS[pair].source_pair_index;
    if (pair == 2) source = frame / (MIXED_FRAME_COUNT / 6);
    return MIXED_FIXTURE_SEED ^
        ((uint64_t)(source + 1) * UINT64_C(0x9e3779b97f4a7c15)) ^
        (UINT64_C(2) * UINT64_C(0xd1b54a32d192ed03)) ^
        UINT64_C(0x94d049bb133111eb);
}

static void set_pair_separation(MixedAuditBody* a, MixedAuditBody* b,
    BallCollisionVec3 center, BallCollisionVec3 axis, double distance) {
    const BallCollisionVec3 offset = scaled(axis, 0.5 * distance);
    a->body.position_m = sub(center, offset);
    b->body.position_m = add(center, offset);
}

static bool pair_intersects(const MixedAuditBody* a, const MixedAuditBody* b) {
    BallGjkShape3D shape_a;
    BallGjkShape3D shape_b;
    BallGjkResult3D result;
    return body_shape(a, &shape_a) && body_shape(b, &shape_b) &&
        ball_gjk_intersect_3d(&shape_a, &shape_b,
            BALL_GJK_3D_DEFAULT_ITERATION_LIMIT, &result) &&
        (result.kind == BALL_GJK_INTERSECTION_3D_TOUCHING ||
            result.kind == BALL_GJK_INTERSECTION_3D_OVERLAP);
}

static bool place_shallow_contact(MixedAuditBody* a, MixedAuditBody* b,
    BallCollisionVec3 center, BallCollisionVec3 separation_axis) {
    double radius_a = 0.0;
    double radius_b = 0.0;
    if (!support_radius(a, separation_axis, &radius_a) ||
        !support_radius(b, scaled(separation_axis, -1.0), &radius_b))
        return false;
    double overlapping_distance = 0.0;
    double separated_distance = radius_a + radius_b + 0.25;
    set_pair_separation(a, b, center, separation_axis, overlapping_distance);
    if (!pair_intersects(a, b)) return false;
    set_pair_separation(a, b, center, separation_axis, separated_distance);
    if (pair_intersects(a, b)) return false;
    for (int iteration = 0; iteration < 20; ++iteration) {
        const double candidate = 0.5 *
            (overlapping_distance + separated_distance);
        set_pair_separation(a, b, center, separation_axis, candidate);
        if (pair_intersects(a, b)) overlapping_distance = candidate;
        else separated_distance = candidate;
    }
    const double contact_distance =
        fmax(0.0, overlapping_distance - 0.006);
    set_pair_separation(a, b, center, separation_axis, contact_distance);
    return pair_intersects(a, b);
}

static bool script_pair(MixedAuditWorld* state, int pair, int frame) {
    uint64_t random = pair_seed(pair, frame);
    const BallCollisionVec3 base_axis_a = rng_direction(&random);
    const BallCollisionVec3 base_axis_b = rng_direction(&random);
    const BallCollisionVec3 drift_axis = rng_direction(&random);
    const BallCollisionVec3 separation_axis = rng_direction(&random);
    const BallCollisionQuat3D base_a = axis_angle(base_axis_a,
        rng_range(&random, -1.8, 1.8));
    const BallCollisionQuat3D base_b = axis_angle(base_axis_b,
        rng_range(&random, -1.8, 1.8));
    const double phase = 0.31 * (double)frame +
        rng_range(&random, -0.4, 0.4);
    const BallCollisionQuat3D qa = quat_mul(
        axis_angle(drift_axis, 0.018 * sin(phase)), base_a);
    const BallCollisionQuat3D qb = quat_mul(
        axis_angle(base_axis_a, 0.022 * cos(phase * 0.83)), base_b);
    const BallCollisionVec3 base =
        ball_collision_vec3(MIXED_CENTERS_X[pair], 0.0, 0.0);
    const BallCollisionVec3 drift = scaled(drift_axis, 0.0045 * sin(phase));
    MixedAuditBody* a = &state->bodies[2*pair];
    MixedAuditBody* b = &state->bodies[2*pair+1];
    const BallCollisionVec3 center = add(base, drift);
    a->body.position_m = center;
    b->body.position_m = center;
    a->body.orientation = qa;
    b->body.orientation = qb;
    if (!place_shallow_contact(a, b, center, separation_axis)) return false;
    a->body.velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
    a->body.angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
    b->body.velocity_mps = scaled(separation_axis, -0.25);
    b->body.angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
    if (pair == 0 && frame >= MIXED_EXPIRY_BEGIN_FRAME &&
        frame < MIXED_REENTRY_FRAME) {
        b->body.position_m.y += 5.0;
        b->body.velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
    }
    return true;
}

static bool script_frame(MixedAuditWorld* state, int frame) {
    if (frame == MIXED_SCALE_RESET_FRAME) {
        state->bodies[2*3+1].body.shape = ball_collision_shape_3d_box(
            ball_collision_vec3(0.58, 0.35, 0.53));
    }
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair)
        if (!script_pair(state, pair, frame)) return false;
    return true;
}

static BallRigid3DConvexWorldConstraint* find_constraint(
    MixedAuditWorld* state, int pair) {
    const int low = state->bodies[2*pair].body.id;
    const int high = state->bodies[2*pair+1].body.id;
    for (int i = 0; i < state->world.constraint_count; ++i) {
        BallRigid3DConvexWorldConstraint* constraint = &state->world.constraints[i];
        const int id_a = state->world.bodies[constraint->body_a_index].body->id;
        const int id_b = state->world.bodies[constraint->body_b_index].body->id;
        if ((id_a == low && id_b == high) || (id_a == high && id_b == low))
            return constraint;
    }
    return NULL;
}

static BallRigid3DContactCachePair* find_cache_pair(
    MixedAuditWorld* state, int pair) {
    const int low = state->bodies[2*pair].body.id;
    const int high = state->bodies[2*pair+1].body.id;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        BallRigid3DContactCachePair* cached = &state->world.contact_cache.pairs[i];
        if (cached->active && cached->body_id_low == low &&
            cached->body_id_high == high) return cached;
    }
    return NULL;
}

static bool pair_generation(MixedAuditWorld* state, int pair,
    unsigned long* out_generation) {
    BallRigid3DContactCachePair* cached = find_cache_pair(state, pair);
    if (cached == NULL || out_generation == NULL) return false;
    *out_generation = cached->generation;
    return true;
}

static bool snapshot_prepared(MixedAuditWorld* state, int frame,
    MixedFrameSnapshot* snapshot) {
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->constraint_count = state->world.constraint_count;
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
        BallRigid3DConvexWorldConstraint* constraint = find_constraint(state, pair);
        if (constraint == NULL) continue;
        MixedFramePairSnapshot* target = &snapshot->pairs[pair];
        target->present = true;
        target->feature_kind = constraint->manifold.feature_kind;
        target->solver_result = constraint->prepared_solver.result;
        target->binding = constraint->prepared_solver.binding;
        const double scale = target->solver_result.contact_anchor_scale;
        if (!(scale > 0.0) || !isfinite(scale)) return false;
        target->normalized_penetration =
            constraint->penetration.penetration_depth_m / scale;
    }
    if (frame == MIXED_EXPIRY_BEGIN_FRAME - 1) {
        if (!snapshot->pairs[0].present ||
            !pair_generation(state, 0, &state->expiry_pair_generation)) return false;
        state->expiry_binding = snapshot->pairs[0].binding;
        for (int pair = 1; pair < MIXED_PAIR_COUNT; ++pair)
            if (!pair_generation(state, pair,
                    &state->expiry_control_generations[pair-1])) return false;
    }
    if (frame == MIXED_SCALE_RESET_FRAME - 1) {
        if (!snapshot->pairs[3].present) return false;
        state->scale_binding = snapshot->pairs[3].binding;
        for (int pair = 0; pair < MIXED_PAIR_COUNT - 1; ++pair)
            if (!pair_generation(state, pair,
                    &state->scale_control_generations[pair])) return false;
    }
    return true;
}

static bool finite_body(const BallRigidBody3D* body) {
    const double values[] = {body->position_m.x, body->position_m.y,
        body->position_m.z, body->velocity_mps.x, body->velocity_mps.y,
        body->velocity_mps.z, body->angular_velocity_radps.x,
        body->angular_velocity_radps.y, body->angular_velocity_radps.z,
        body->orientation.w, body->orientation.x, body->orientation.y,
        body->orientation.z};
    for (size_t i = 0; i < sizeof(values)/sizeof(values[0]); ++i)
        if (!isfinite(values[i])) return false;
    return true;
}

static double body_delta(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double result = 0.0;
    update_max(&result, length(sub(a->position_m, b->position_m)));
    update_max(&result, length(sub(a->velocity_mps, b->velocity_mps)));
    update_max(&result, length(sub(a->angular_velocity_radps,
        b->angular_velocity_radps)));
    const double direct = sqrt(
        (a->orientation.w-b->orientation.w)*(a->orientation.w-b->orientation.w) +
        (a->orientation.x-b->orientation.x)*(a->orientation.x-b->orientation.x) +
        (a->orientation.y-b->orientation.y)*(a->orientation.y-b->orientation.y) +
        (a->orientation.z-b->orientation.z)*(a->orientation.z-b->orientation.z));
    const double negated = sqrt(
        (a->orientation.w+b->orientation.w)*(a->orientation.w+b->orientation.w) +
        (a->orientation.x+b->orientation.x)*(a->orientation.x+b->orientation.x) +
        (a->orientation.y+b->orientation.y)*(a->orientation.y+b->orientation.y) +
        (a->orientation.z+b->orientation.z)*(a->orientation.z+b->orientation.z));
    update_max(&result, fmin(direct, negated));
    return result;
}

static void record_failure(BallRigid3DMixedConvexPersistenceAuditSummary* summary,
    BallRigid3DMixedConvexPersistenceFailureStage stage, int order,
    int pair, int frame) {
    ++summary->failures;
    if (summary->first_failure_stage !=
        BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_order = order;
    summary->first_failure_pair = pair;
    summary->first_failure_frame = frame;
    fprintf(stderr,
        "mixed convex persistence replay profile=mixed_convex_persistence_v1 seed=0x%016llx order=%d pair=%d frame=%d stage=%s\n",
        (unsigned long long)summary->fixture_seed, order, pair, frame,
        ball_rigid3d_mixed_convex_persistence_failure_stage_name(stage));
}

static BallRigid3DMixedConvexPersistenceFailureStage verify_lifecycle(
    MixedAuditWorld* state, int frame,
    const BallRigid3DConvexWorldResult* result,
    BallRigid3DMixedConvexPersistenceAuditSummary* summary) {
    if (frame == MIXED_EXPIRY_CONFIRMED_FRAME) {
        if (find_cache_pair(state, 0) != NULL)
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION;
        for (int pair = 1; pair < MIXED_PAIR_COUNT; ++pair) {
            unsigned long generation = 0;
            if (!pair_generation(state, pair, &generation) || generation !=
                state->expiry_control_generations[pair-1])
                return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION;
        }
        double stale = 0.0;
        if (ball_rigid3d_contact_cache_read_impulse(&state->world.contact_cache,
                &state->expiry_binding, 0, &stale))
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_STALE_BINDING;
        ++summary->expiry_events;
        ++summary->lifecycle_isolation_checks;
        ++summary->stale_expiry_binding_rejections;
    }
    if (frame == MIXED_REENTRY_FRAME) {
        unsigned long generation = 0;
        if (!pair_generation(state, 0, &generation) ||
            generation == state->expiry_pair_generation)
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION;
        for (int pair = 1; pair < MIXED_PAIR_COUNT; ++pair) {
            unsigned long control = 0;
            if (!pair_generation(state, pair, &control) || control !=
                state->expiry_control_generations[pair-1])
                return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION;
        }
        ++summary->reentry_events;
        ++summary->lifecycle_isolation_checks;
    }
    if (frame == MIXED_SCALE_RESET_FRAME) {
        if (result->cache_scale_resets != 1)
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_SCALE_ISOLATION;
        for (int pair = 0; pair < MIXED_PAIR_COUNT - 1; ++pair) {
            unsigned long control = 0;
            if (!pair_generation(state, pair, &control) || control !=
                state->scale_control_generations[pair])
                return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_SCALE_ISOLATION;
        }
        double stale = 0.0;
        if (ball_rigid3d_contact_cache_read_impulse(&state->world.contact_cache,
                &state->scale_binding, 0, &stale))
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_STALE_BINDING;
        ++summary->scale_reset_events;
        ++summary->lifecycle_isolation_checks;
        ++summary->stale_scale_binding_rejections;
    }
    return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE;
}

static BallRigid3DMixedConvexPersistenceFailureStage accumulate_frame(
    MixedAuditWorld* state, int frame,
    const MixedFrameSnapshot* snapshot,
    const BallRigid3DConvexWorldResult* result,
    BallRigid3DMixedConvexPersistenceAuditSummary* summary) {
    const bool expiry = frame >= MIXED_EXPIRY_BEGIN_FRAME &&
        frame < MIXED_REENTRY_FRAME;
    const int expected = expiry ? MIXED_PAIR_COUNT - 1 : MIXED_PAIR_COUNT;
    if (snapshot->constraint_count != expected ||
        result->constraints_solved != expected ||
        result->failure_kind != BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE)
        return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CONSTRAINT_SET;
    ++summary->world_steps;
    summary->constraints_solved += result->constraints_solved;
    summary->manifold_points += result->manifold_points;
    summary->exact_cache_matches += result->exact_cache_matches;
    summary->anchor_cache_matches += result->anchor_cache_matches;
    summary->new_cache_points += result->new_cache_points;
    if (summary->minimum_contact_anchor_scale == 0.0 ||
        result->minimum_contact_anchor_scale < summary->minimum_contact_anchor_scale)
        summary->minimum_contact_anchor_scale = result->minimum_contact_anchor_scale;
    update_max(&summary->maximum_contact_anchor_scale,
        result->maximum_contact_anchor_scale);
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
        const MixedFramePairSnapshot* current = &snapshot->pairs[pair];
        if (expiry && pair == 0) {
            if (current->present)
                return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CONSTRAINT_SET;
            state->previous_feature[pair] = -1;
            state->previous_family[pair] = -1;
            continue;
        }
        if (!current->present)
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CONSTRAINT_SET;
        if (pair == 0) ++summary->sphere_pair_frames;
        else if (pair == 1) ++summary->box_wedge_frames;
        else if (pair == 2) ++summary->wedge_beveled_frames;
        else ++summary->beveled_box_frames;
        if (current->feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
            current->feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B)
            ++summary->face_manifolds;
        else if (current->feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            ++summary->edge_manifolds;
        else ++summary->fallback_manifolds;
        const int family = feature_family(current->feature_kind);
        const bool feature_changed = state->previous_feature[pair] >= 0 &&
            state->previous_feature[pair] != (int)current->feature_kind;
        const bool family_changed = state->previous_family[pair] >= 0 &&
            state->previous_family[pair] != family;
        if (feature_changed) ++summary->feature_transitions;
        if (family_changed) {
            ++summary->family_transitions;
            if (current->solver_result.warm_started_points != 0) {
                ++summary->ownership_leaks;
                return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_OWNERSHIP;
            }
            ++summary->ownership_isolations;
        }
        const bool warm_eligible = frame > 0 && !family_changed &&
            frame != MIXED_REENTRY_FRAME && frame != MIXED_SCALE_RESET_FRAME;
        if (warm_eligible) {
            ++summary->eligible_warm_pair_frames;
            if (current->solver_result.warm_started_points > 0)
                ++summary->warm_pair_frames;
        }
        state->previous_feature[pair] = (int)current->feature_kind;
        state->previous_family[pair] = family;
        update_max(&summary->maximum_normalized_penetration,
            current->normalized_penetration);
    }
    for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
        const BallRigidBody3D* body = &state->bodies[2*pair+1].body;
        if (!finite_body(body))
            return BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_RESPONSE;
        ++summary->finite_response_checks;
        update_max(&summary->maximum_linear_speed_mps, length(body->velocity_mps));
        update_max(&summary->maximum_angular_speed_radps,
            length(body->angular_velocity_radps));
    }
    return verify_lifecycle(state, frame, result, summary);
}

const char* ball_rigid3d_mixed_convex_persistence_failure_stage_name(
    BallRigid3DMixedConvexPersistenceFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE: return "none";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_PREPARE: return "world_prepare";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CONSTRAINT_SET: return "constraint_set";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_SOLVE: return "world_solve";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_OWNERSHIP: return "ownership";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WARM_START: return "warm_start";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION: return "expiry_isolation";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_SCALE_ISOLATION: return "scale_isolation";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_STALE_BINDING: return "stale_binding";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_REGISTRATION_ORDER: return "registration_order";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_RESPONSE: return "response";
        case BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CHURN: return "churn";
    }
    return "unknown";
}

bool ball_rigid3d_mixed_convex_persistence_audit_run(const char* profile_name,
    BallRigid3DMixedConvexPersistenceAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name ? profile_name : "none";
    out_summary->fixture_seed = MIXED_FIXTURE_SEED;
    out_summary->frames_per_order = MIXED_FRAME_COUNT;
    out_summary->order_variants = MIXED_ORDER_COUNT;
    out_summary->bodies_per_world = MIXED_BODY_COUNT;
    out_summary->simultaneous_pairs = MIXED_PAIR_COUNT;
    out_summary->first_failure_order = -1;
    out_summary->first_failure_pair = -1;
    out_summary->first_failure_frame = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "mixed_convex_persistence_v1") != 0) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_PROFILE, -1, -1, -1);
        return true;
    }
    MixedAuditWorld worlds[MIXED_ORDER_COUNT];
    if (!init_world(&worlds[0], false) || !init_world(&worlds[1], true)) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_FIXTURE, -1, -1, -1);
        return true;
    }
    BallRigid3DConvexWorldConfig config =
        ball_rigid3d_convex_constraint_world_default_config();
    config.pair_solver.restitution = 0.0;
    config.pair_solver.enable_friction = false;
    for (int frame = 0; frame < MIXED_FRAME_COUNT; ++frame) {
        MixedFrameSnapshot snapshots[MIXED_ORDER_COUNT];
        BallRigid3DConvexWorldResult results[MIXED_ORDER_COUNT];
        for (int order = 0; order < MIXED_ORDER_COUNT; ++order) {
            if (!script_frame(&worlds[order], frame)) {
                record_failure(out_summary,
                    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_FIXTURE,
                    order, -1, frame);
                return true;
            }
            if (!ball_rigid3d_convex_constraint_world_prepare(&worlds[order].world,
                    (unsigned long)frame, &config)) {
                record_failure(out_summary,
                    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_PREPARE,
                    order, -1, frame);
                return true;
            }
            if (!snapshot_prepared(&worlds[order], frame, &snapshots[order])) {
                record_failure(out_summary,
                    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_FIXTURE,
                    order, -1, frame);
                return true;
            }
            if (!ball_rigid3d_convex_constraint_world_solve_prepared(
                    &worlds[order].world, &results[order])) {
                record_failure(out_summary,
                    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_SOLVE,
                    order, -1, frame);
                return true;
            }
            const BallRigid3DMixedConvexPersistenceFailureStage stage =
                accumulate_frame(&worlds[order], frame, &snapshots[order],
                    &results[order], out_summary);
            if (stage != BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE) {
                record_failure(out_summary, stage, order, -1, frame);
                return true;
            }
        }
        if (results[0].constraints_solved != results[1].constraints_solved ||
            results[0].manifold_points != results[1].manifold_points ||
            results[0].warm_started_points != results[1].warm_started_points ||
            results[0].new_cache_points != results[1].new_cache_points ||
            fabs(results[0].solved_impulse_kg_mps -
                results[1].solved_impulse_kg_mps) > 1.0e-11) {
            record_failure(out_summary,
                BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_REGISTRATION_ORDER,
                -1, -1, frame);
            return true;
        }
        for (int pair = 0; pair < MIXED_PAIR_COUNT; ++pair) {
            const double delta = body_delta(&worlds[0].bodies[2*pair+1].body,
                &worlds[1].bodies[2*pair+1].body);
            update_max(&out_summary->maximum_registration_state_delta, delta);
            if (!isfinite(delta) || delta > 1.0e-10) {
                record_failure(out_summary,
                    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_REGISTRATION_ORDER,
                    -1, pair, frame);
                return true;
            }
        }
        ++out_summary->registration_order_checks;
    }
    out_summary->warm_pair_retention_ratio =
        out_summary->eligible_warm_pair_frames > 0
        ? (double)out_summary->warm_pair_frames /
            (double)out_summary->eligible_warm_pair_frames : 0.0;
    out_summary->anchor_churn_ratio = out_summary->manifold_points > 0
        ? (double)out_summary->new_cache_points /
            (double)out_summary->manifold_points : 1.0;
    if (out_summary->family_transitions <= 0 ||
        out_summary->ownership_isolations != out_summary->family_transitions ||
        out_summary->ownership_leaks != 0) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_OWNERSHIP,
            -1, -1, MIXED_FRAME_COUNT);
    } else if (out_summary->warm_pair_retention_ratio < 0.95) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WARM_START,
            -1, -1, MIXED_FRAME_COUNT);
    } else if (out_summary->anchor_churn_ratio > 0.05) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CHURN,
            -1, -1, MIXED_FRAME_COUNT);
    } else if (out_summary->maximum_normalized_penetration > 0.02) {
        record_failure(out_summary,
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_RESPONSE,
            -1, -1, MIXED_FRAME_COUNT);
    }
    return true;
}

bool ball_rigid3d_mixed_convex_persistence_audit_summary_validate(
    const BallRigid3DMixedConvexPersistenceAuditSummary* summary) {
    const int expected_constraints = MIXED_ORDER_COUNT *
        (MIXED_PAIR_COUNT * MIXED_FRAME_COUNT -
            (MIXED_REENTRY_FRAME - MIXED_EXPIRY_BEGIN_FRAME));
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "mixed_convex_persistence_v1") == 0 &&
        summary->fixture_seed == MIXED_FIXTURE_SEED &&
        summary->frames_per_order == MIXED_FRAME_COUNT &&
        summary->order_variants == MIXED_ORDER_COUNT &&
        summary->bodies_per_world == MIXED_BODY_COUNT &&
        summary->simultaneous_pairs == MIXED_PAIR_COUNT &&
        summary->world_steps == MIXED_FRAME_COUNT * MIXED_ORDER_COUNT &&
        summary->constraints_solved == expected_constraints &&
        summary->manifold_points >= summary->constraints_solved &&
        summary->sphere_pair_frames > 0 && summary->box_wedge_frames > 0 &&
        summary->wedge_beveled_frames > 0 && summary->beveled_box_frames > 0 &&
        summary->face_manifolds > 0 && summary->edge_manifolds > 0 &&
        summary->fallback_manifolds > 0 && summary->feature_transitions > 0 &&
        summary->family_transitions > 0 &&
        summary->ownership_isolations == summary->family_transitions &&
        summary->ownership_leaks == 0 &&
        summary->eligible_warm_pair_frames > 0 && summary->warm_pair_frames > 0 &&
        summary->warm_pair_retention_ratio >= 0.95 &&
        summary->anchor_churn_ratio <= 0.05 &&
        summary->exact_cache_matches + summary->anchor_cache_matches > 0 &&
        summary->expiry_events == MIXED_ORDER_COUNT &&
        summary->reentry_events == MIXED_ORDER_COUNT &&
        summary->scale_reset_events == MIXED_ORDER_COUNT &&
        summary->lifecycle_isolation_checks == 3 * MIXED_ORDER_COUNT &&
        summary->stale_expiry_binding_rejections == MIXED_ORDER_COUNT &&
        summary->stale_scale_binding_rejections == MIXED_ORDER_COUNT &&
        summary->registration_order_checks == MIXED_FRAME_COUNT &&
        summary->finite_response_checks == MIXED_FRAME_COUNT *
            MIXED_ORDER_COUNT * MIXED_PAIR_COUNT &&
        isfinite(summary->minimum_contact_anchor_scale) &&
        summary->minimum_contact_anchor_scale > 0.0 &&
        isfinite(summary->maximum_contact_anchor_scale) &&
        summary->maximum_contact_anchor_scale >=
            summary->minimum_contact_anchor_scale &&
        isfinite(summary->maximum_normalized_penetration) &&
        summary->maximum_normalized_penetration <= 0.02 &&
        isfinite(summary->maximum_linear_speed_mps) &&
        isfinite(summary->maximum_angular_speed_radps) &&
        isfinite(summary->maximum_registration_state_delta) &&
        summary->maximum_registration_state_delta <= 1.0e-10 &&
        summary->failures == 0 && summary->first_failure_stage ==
            BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE;
}

bool ball_rigid3d_mixed_convex_persistence_audit_summary_write(
    const BallRigid3DMixedConvexPersistenceAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "mixed_convex_persistence profile=%s seed=0x%016llx frames=%d orders=%d bodies=%d pairs=%d world_steps=%d constraints=%d points=%d sphere_box=%d box_wedge=%d wedge_beveled=%d beveled_box=%d face=%d edge=%d fallback=%d feature_transitions=%d family_transitions=%d ownership_isolations=%d ownership_leaks=%d eligible_warm=%d warm_pairs=%d exact=%d anchor=%d new=%d expiry=%d reentry=%d scale_resets=%d lifecycle_isolation=%d stale_expiry=%d stale_scale=%d order_checks=%d finite_checks=%d warm_ratio=%.12g churn_ratio=%.12g scale_min=%.12g scale_max=%.12g max_normalized_depth=%.12g max_linear_speed=%.12gmps max_angular_speed=%.12gradps max_order_delta=%.12g failures=%d first_stage=%s first_order=%d first_pair=%d first_frame=%d\n",
        summary->profile_name, (unsigned long long)summary->fixture_seed,
        summary->frames_per_order, summary->order_variants,
        summary->bodies_per_world, summary->simultaneous_pairs,
        summary->world_steps, summary->constraints_solved,
        summary->manifold_points, summary->sphere_pair_frames,
        summary->box_wedge_frames, summary->wedge_beveled_frames,
        summary->beveled_box_frames, summary->face_manifolds,
        summary->edge_manifolds, summary->fallback_manifolds,
        summary->feature_transitions, summary->family_transitions,
        summary->ownership_isolations, summary->ownership_leaks,
        summary->eligible_warm_pair_frames, summary->warm_pair_frames,
        summary->exact_cache_matches, summary->anchor_cache_matches,
        summary->new_cache_points, summary->expiry_events,
        summary->reentry_events, summary->scale_reset_events,
        summary->lifecycle_isolation_checks,
        summary->stale_expiry_binding_rejections,
        summary->stale_scale_binding_rejections,
        summary->registration_order_checks, summary->finite_response_checks,
        summary->warm_pair_retention_ratio, summary->anchor_churn_ratio,
        summary->minimum_contact_anchor_scale,
        summary->maximum_contact_anchor_scale,
        summary->maximum_normalized_penetration,
        summary->maximum_linear_speed_mps,
        summary->maximum_angular_speed_radps,
        summary->maximum_registration_state_delta, summary->failures,
        ball_rigid3d_mixed_convex_persistence_failure_stage_name(
            summary->first_failure_stage),
        summary->first_failure_order, summary->first_failure_pair,
        summary->first_failure_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
