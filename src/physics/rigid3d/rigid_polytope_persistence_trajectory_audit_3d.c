#include "physics/rigid3d/rigid_polytope_persistence_trajectory_audit_3d.h"

#include "physics/collision3d/collision_convex_hull_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_contact_cache_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    TRAJECTORY_PAIR_COUNT = 6,
    TRAJECTORY_SCALE_COUNT = 3,
    TRAJECTORY_ORDER_COUNT = 2,
    TRAJECTORY_FRAMES = 24
};

static const uint64_t TRAJECTORY_MASTER_SEED = UINT64_C(0x5032385335360001);

typedef enum TrajectoryShapeKind {
    TRAJECTORY_BOX = 0,
    TRAJECTORY_WEDGE,
    TRAJECTORY_BEVELED
} TrajectoryShapeKind;

typedef struct TrajectoryPair {
    TrajectoryShapeKind a;
    TrajectoryShapeKind b;
} TrajectoryPair;

typedef struct TrajectoryFixture {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallGjkShape3D a;
    BallGjkShape3D b;
} TrajectoryFixture;

static const TrajectoryPair TRAJECTORY_PAIRS[TRAJECTORY_PAIR_COUNT] = {
    {TRAJECTORY_BOX, TRAJECTORY_BOX},
    {TRAJECTORY_BOX, TRAJECTORY_WEDGE},
    {TRAJECTORY_BOX, TRAJECTORY_BEVELED},
    {TRAJECTORY_WEDGE, TRAJECTORY_WEDGE},
    {TRAJECTORY_WEDGE, TRAJECTORY_BEVELED},
    {TRAJECTORY_BEVELED, TRAJECTORY_BEVELED}
};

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
    *state = *state * UINT64_C(6364136223846793005) + UINT64_C(1442695040888963407);
    return *state;
}

static double rng_unit(uint64_t* state) {
    return (double)(rng_next(state) >> 11) * (1.0 / 9007199254740992.0);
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
        if (ball_collision_geometry_vec3_normalize(value, &normalized)) return normalized;
    }
    return ball_collision_vec3(1.0, 0.0, 0.0);
}

static BallCollisionQuat3D axis_angle(BallCollisionVec3 axis, double angle) {
    const double sine = sin(0.5 * angle);
    return (BallCollisionQuat3D){cos(0.5 * angle), axis.x * sine,
        axis.y * sine, axis.z * sine};
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionVec3 axis = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(axis, value);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(axis, uv);
    return add(value, add(scaled(uv, 2.0 * q.w), scaled(uuv, 2.0)));
}

static bool scale_hull(const BallCollisionConvexHull3D* source, double factor,
    BallCollisionConvexHull3D* out_hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scaled(source->local_vertices[i], factor);
    return ball_collision_convex_hull_3d_init(out_hull, source->name, vertices,
        source->vertex_count, source->faces, source->face_count);
}

static BallCollisionVec3 fixture_centroid(TrajectoryShapeKind kind,
    const TrajectoryFixture* fixture) {
    if (kind == TRAJECTORY_WEDGE) return fixture->wedge.local_centroid_m;
    if (kind == TRAJECTORY_BEVELED) return fixture->beveled.local_centroid_m;
    return ball_collision_vec3(0.0, 0.0, 0.0);
}

static BallGjkShape3D make_shape(TrajectoryShapeKind kind,
    const TrajectoryFixture* fixture, double scale, BallCollisionQuat3D orientation) {
    if (kind == TRAJECTORY_BOX)
        return ball_gjk_shape_3d_box(ball_collision_vec3(0.0, 0.0, 0.0),
            orientation, scaled(ball_collision_vec3(0.58, 0.49, 0.53), scale));
    return ball_gjk_shape_3d_hull(
        kind == TRAJECTORY_WEDGE ? &fixture->wedge : &fixture->beveled,
        ball_collision_vec3(0.0, 0.0, 0.0), orientation);
}

static bool set_centroid(BallGjkShape3D* shape, TrajectoryShapeKind kind,
    const TrajectoryFixture* fixture, BallCollisionVec3 centroid) {
    shape->position_m = sub(centroid,
        rotate(shape->orientation, fixture_centroid(kind, fixture)));
    return ball_gjk_shape_3d_validate(shape);
}

static bool build_fixture(int pair_index, int scale_index, int frame,
    uint64_t seed, TrajectoryFixture* fixture) {
    const double scale = scale_index == 0 ? 0.25 : (scale_index == 2 ? 4.0 : 1.0);
    BallCollisionConvexHull3D base_wedge, base_beveled;
    if (!ball_collision_convex_hull_3d_wedge_fixture(&base_wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled)) return false;
    memset(fixture, 0, sizeof(*fixture));
    if (!scale_hull(&base_wedge, scale, &fixture->wedge) ||
        !scale_hull(&base_beveled, scale, &fixture->beveled)) return false;
    uint64_t state = seed;
    const BallCollisionVec3 base_axis_a = rng_direction(&state);
    const BallCollisionVec3 base_axis_b = rng_direction(&state);
    const BallCollisionVec3 drift_axis = rng_direction(&state);
    const BallCollisionVec3 separation_axis = rng_direction(&state);
    const BallCollisionQuat3D base_a = axis_angle(base_axis_a, rng_range(&state, -1.8, 1.8));
    const BallCollisionQuat3D base_b = axis_angle(base_axis_b, rng_range(&state, -1.8, 1.8));
    const double phase = 0.31 * frame + rng_range(&state, -0.4, 0.4);
    const BallCollisionQuat3D qa = quat_mul(
        axis_angle(drift_axis, 0.018 * sin(phase)), base_a);
    const BallCollisionQuat3D qb = quat_mul(
        axis_angle(base_axis_a, 0.022 * cos(phase * 0.83)), base_b);
    const TrajectoryPair pair = TRAJECTORY_PAIRS[pair_index];
    fixture->a = make_shape(pair.a, fixture, scale, qa);
    fixture->b = make_shape(pair.b, fixture, scale, qb);
    const BallCollisionVec3 drift = scaled(drift_axis, 0.0045 * scale * sin(phase));
    const BallCollisionVec3 offset = scaled(separation_axis, 0.022 * scale);
    return set_centroid(&fixture->a, pair.a, fixture, sub(drift, offset)) &&
        set_centroid(&fixture->b, pair.b, fixture, add(drift, offset));
}

static bool init_bodies(const TrajectoryFixture* fixture, double scale,
    BallRigidBody3D* body_a, BallRigidBody3D* body_b) {
    const BallCollisionShape3D carrier = ball_collision_shape_3d_box(
        scaled(ball_collision_vec3(0.68, 0.61, 0.64), scale));
    if (!ball_rigid_body_init_dynamic_3d(body_a, 5601, carrier,
            fixture->a.position_m, ball_collision_vec3(0.0, 0.0, 0.0), 2.0,
            ball_rigid_body_material_3d(0.0, 0.0)) ||
        !ball_rigid_body_init_dynamic_3d(body_b, 5602, carrier,
            fixture->b.position_m, ball_collision_vec3(0.0, 0.0, 0.0), 3.0,
            ball_rigid_body_material_3d(0.0, 0.0))) return false;
    body_a->orientation = fixture->a.orientation;
    body_b->orientation = fixture->b.orientation;
    return ball_rigid_body_validate_3d(body_a) && ball_rigid_body_validate_3d(body_b);
}

static bool init_scale_probe_body(BallRigidBody3D* body, int id, bool is_static) {
    const BallCollisionShape3D shape = ball_collision_shape_3d_box(
        ball_collision_vec3(0.5, 0.5, 0.5));
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.0, 0.0);
    return is_static
        ? ball_rigid_body_init_static_3d(body, id, shape,
            ball_collision_vec3(0.0, -0.5, 0.0),
            ball_collision_quat3d_identity(), material)
        : ball_rigid_body_init_dynamic_3d(body, id, shape,
            ball_collision_vec3(0.0, 0.5, 0.0),
            ball_collision_vec3(0.0, 0.0, 0.0), 1.0, material);
}

static BallConvexSupportManifold3D scale_probe_manifold(
    unsigned int feature, double shift_x_m, bool reversed) {
    const BallCollisionVec3 point = ball_collision_vec3(shift_x_m, -0.005, 0.0);
    BallConvexSupportManifold3D manifold = {
        .point_count = 1,
        .normal_from_a_to_b = reversed
            ? (BallCollisionVec3){0.0, 1.0, 0.0}
            : (BallCollisionVec3){0.0, -1.0, 0.0},
        .feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A,
        .reference_face_index = 0,
        .incident_face_index = 0,
    };
    manifold.points[0] = (BallConvexManifoldPoint3D){point, 0.01, feature};
    manifold.points_m[0] = point;
    return manifold;
}

static bool run_mixed_scale_probe(
    BallRigid3DPolytopeTrajectoryAuditSummary* summary) {
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigidBody3D dynamic_bodies[3], static_bodies[3];
    const double scales[3] = {0.25, 1.0, 4.0};
    const unsigned int face =
        (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A << 28;
    const BallConvexSupportManifold3D initial =
        scale_probe_manifold(face + 1, 0.0, false);
    BallRigid3DContactCacheBinding first[3];
    for (int pair = 0; pair < 3; ++pair) {
        if (!init_scale_probe_body(&dynamic_bodies[pair], 5701 + pair * 2, false) ||
            !init_scale_probe_body(&static_bodies[pair], 5702 + pair * 2, true) ||
            !ball_rigid3d_contact_cache_bind_manifold_scaled(&cache, 0,
                &dynamic_bodies[pair], &static_bodies[pair], &initial,
                scales[pair], &first[pair]) ||
            !ball_rigid3d_contact_cache_write_impulse(
                &cache, &first[pair], 0, 1.0)) return false;
    }
    const BallConvexSupportManifold3D shifted[3] = {
        scale_probe_manifold(face + 2, 0.010, true),
        scale_probe_manifold(face + 3, 0.020, false),
        scale_probe_manifold(face + 4, 0.050, true),
    };
    BallRigid3DContactCacheBinding second[3];
    for (int pair = 0; pair < 3; ++pair) {
        BallRigidBody3D* a = pair == 1 ? &dynamic_bodies[pair] : &static_bodies[pair];
        BallRigidBody3D* b = pair == 1 ? &static_bodies[pair] : &dynamic_bodies[pair];
        if (!ball_rigid3d_contact_cache_bind_manifold_scaled(
                &cache, 1, a, b, &shifted[pair], scales[pair], &second[pair]))
            return false;
    }
    if (second[0].new_points != 1 || second[0].anchor_matches != 0 ||
        second[1].anchor_matches != 1 || second[1].new_points != 0 ||
        second[2].anchor_matches != 1 || second[2].new_points != 0)
        return false;
    summary->mixed_scale_pairs = 3;
    summary->small_overmatch_rejections = 1;
    summary->unit_scale_retentions = 1;
    summary->large_scale_retentions = 1;
    const BallConvexSupportManifold3D unit_reversed =
        scale_probe_manifold(face + 3, 0.020, true);
    BallRigid3DContactCacheBinding reset;
    if (!ball_rigid3d_contact_cache_bind_manifold_scaled(&cache, 2,
            &static_bodies[1], &dynamic_bodies[1], &unit_reversed, 2.0, &reset) ||
        !reset.scale_reset || reset.new_points != 1 ||
        cache.diagnostics.scale_resets != 1) return false;
    summary->scale_change_resets = 1;
    double stale_impulse = 0.0;
    if (ball_rigid3d_contact_cache_read_impulse(
            &cache, &second[1], 0, &stale_impulse)) return false;
    summary->stale_scale_binding_rejections = 1;
    return ball_rigid3d_contact_cache_validate(&cache);
}

static unsigned int feature_family(unsigned int feature_id) {
    const unsigned int kind = feature_id >> 28;
    if (kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
        kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B) return 1;
    if (kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE) return 2;
    return 0;
}

static BallCollisionVec3 local_anchor(const BallRigidBody3D* body,
    BallCollisionVec3 world_point) {
    const BallCollisionQuat3D inverse = {body->orientation.w,
        -body->orientation.x, -body->orientation.y, -body->orientation.z};
    return rotate(inverse, sub(world_point, body->position_m));
}

static void record_failure(BallRigid3DPolytopeTrajectoryAuditSummary* summary,
    BallRigid3DPolytopeTrajectoryFailureStage stage, uint64_t seed,
    int pair, int scale_index, int order, int frame) {
    ++summary->failures;
    if (summary->first_failure_stage != BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_seed = seed;
    summary->first_failure_pair = pair;
    summary->first_failure_scale = scale_index;
    summary->first_failure_order = order;
    summary->first_failure_frame = frame;
    fprintf(stderr,
        "polytope trajectory replay profile=polytope_persistence_trajectory_v1 seed=0x%016llx pair=%d scale=%d order=%d frame=%d stage=%s\n",
        (unsigned long long)seed, pair, scale_index, order, frame,
        ball_rigid3d_polytope_trajectory_failure_stage_name(stage));
}

static BallRigid3DPolytopeTrajectoryFailureStage run_trajectory(
    BallRigid3DPolytopeTrajectoryAuditSummary* summary, int pair_index,
    int scale_index, int order_variant, uint64_t seed) {
    const double scale = scale_index == 0 ? 0.25 : (scale_index == 2 ? 4.0 : 1.0);
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallConvexManifoldFeatureKind3D previous_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID;
    int eligible_retained = 0;
    int actual_retained = 0;
    for (int frame = 0; frame < TRAJECTORY_FRAMES; ++frame) {
        TrajectoryFixture fixture;
        if (!build_fixture(pair_index, scale_index, frame, seed, &fixture))
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_FIXTURE;
        const bool swapped = ((frame + order_variant) & 1) != 0;
        const BallGjkShape3D* first_shape = swapped ? &fixture.b : &fixture.a;
        const BallGjkShape3D* second_shape = swapped ? &fixture.a : &fixture.b;
        BallConvexPenetrationResult3D penetration;
        BallConvexSupportManifold3D manifold;
        if (!ball_convex_penetration_3d(first_shape, second_shape, 0, &penetration) ||
            penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
            !ball_convex_support_manifold_3d(first_shape, second_shape,
                &penetration, &manifold))
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_GENERATION;
        BallRigidBody3D body_a, body_b;
        if (!init_bodies(&fixture, scale, &body_a, &body_b))
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_FIXTURE;
        BallRigidBody3D* first_body = swapped ? &body_b : &body_a;
        BallRigidBody3D* second_body = swapped ? &body_a : &body_b;

        BallRigid3DContactCachePair previous_pair = {0};
        bool had_previous_pair = false;
        for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
            if (cache.pairs[i].active && cache.pairs[i].body_id_low == 5601 &&
                cache.pairs[i].body_id_high == 5602) {
                previous_pair = cache.pairs[i];
                had_previous_pair = true;
                break;
            }
        }
        BallRigid3DConvexManifoldSolverConfig config =
            ball_rigid3d_convex_manifold_solver_default_config();
        config.velocity_iterations = 1;
        config.contact_anchor_scale = scale;
        config.restitution = 0.0;
        config.enable_friction = false;
        config.position_correction_fraction = 0.0;
        BallRigid3DConvexPreparedManifold prepared;
        if (!ball_rigid3d_convex_manifold_solver_prepare(first_body, second_body,
                &manifold, &cache, (unsigned long)frame, &config, &prepared))
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_CACHE;

        double retained_impulse = 0.0;
        for (int point = 0; point < prepared.result.point_count; ++point) {
            const int slot = prepared.binding.point_slots[point];
            if (had_previous_pair && slot >= 0 && previous_pair.points[slot].active) {
                const BallRigid3DContactCachePoint* previous = &previous_pair.points[slot];
                const unsigned int old_family = feature_family(previous->feature_id);
                const unsigned int new_family = feature_family(manifold.points[point].feature_id);
                const BallRigidBody3D* low = body_a.id < body_b.id ? &body_a : &body_b;
                const BallRigidBody3D* high = body_a.id < body_b.id ? &body_b : &body_a;
                const BallCollisionVec3 low_now = local_anchor(low, manifold.points[point].point_m);
                const BallCollisionVec3 high_now = local_anchor(high, manifold.points[point].point_m);
                const double normalized_motion = fmax(
                    length(sub(low_now, previous->local_anchor_low)),
                    length(sub(high_now, previous->local_anchor_high))) / scale;
                update_max(&summary->maximum_normalized_anchor_motion, normalized_motion);
                const bool retained = prepared.points[point].accumulated_impulse > 0.0;
                if (old_family != new_family && retained)
                    return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_OWNERSHIP;
                if (old_family == new_family && normalized_motion <= 0.024) {
                    ++eligible_retained;
                    if (retained) ++actual_retained;
                }
                if (retained) {
                    if (old_family != new_family)
                        return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_WARM_START;
                    retained_impulse += prepared.points[point].accumulated_impulse;
                    ++summary->anchor_retention_checks;
                } else if (old_family != new_family) {
                    ++summary->ownership_isolations;
                }
            }
        }
        if (!ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared))
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_WARM_START;
        const double first_expected = retained_impulse * first_body->inverse_mass;
        const double second_expected = retained_impulse * second_body->inverse_mass;
        const double response_error = fmax(fabs(length(first_body->velocity_mps) - first_expected),
            fabs(length(second_body->velocity_mps) - second_expected));
        update_max(&summary->maximum_linear_response_error_mps, response_error);
        const double angular_speed = fmax(length(body_a.angular_velocity_radps),
            length(body_b.angular_velocity_radps));
        update_max(&summary->maximum_angular_speed_radps, angular_speed);
        if (!isfinite(response_error) || !isfinite(angular_speed) || response_error > 1.0e-9)
            return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_RESPONSE;
        ++summary->finite_response_checks;
        for (int point = 0; point < prepared.result.point_count; ++point) {
            const double impulse = 0.20 + 0.025 * (double)point +
                0.005 * (double)((frame + pair_index) % 5);
            if (!ball_rigid3d_contact_cache_write_impulse(
                    &cache, &prepared.binding, point, impulse))
                return BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_CACHE;
        }
        ++summary->generated_manifolds;
        if (manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            ++summary->edge_manifolds;
        else ++summary->face_manifolds;
        if (previous_kind != BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID &&
            previous_kind != manifold.feature_kind) {
            ++summary->feature_transitions;
            if (feature_family((unsigned int)previous_kind << 28) !=
                feature_family((unsigned int)manifold.feature_kind << 28))
                ++summary->ownership_transitions;
        }
        previous_kind = manifold.feature_kind;
        summary->exact_matches += prepared.result.exact_cache_matches;
        summary->anchor_matches += prepared.result.anchor_cache_matches;
        summary->new_points += prepared.result.new_cache_points;
        summary->warm_started_points += prepared.result.warm_started_points;
    }
    const double ratio = eligible_retained > 0
        ? (double)actual_retained / (double)eligible_retained : 1.0;
    if (ratio < summary->minimum_retention_ratio) summary->minimum_retention_ratio = ratio;
    return ratio >= 0.80 ? BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE
                         : BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_WARM_START;
}

const char* ball_rigid3d_polytope_trajectory_failure_stage_name(
    BallRigid3DPolytopeTrajectoryFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE: return "none";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_GENERATION: return "generation";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_CACHE: return "cache";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_OWNERSHIP: return "ownership";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PAIR_SCALE: return "pair_scale";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_WARM_START: return "warm_start";
        case BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_RESPONSE: return "response";
    }
    return "unknown";
}

bool ball_rigid3d_polytope_trajectory_audit_run(const char* profile_name,
    BallRigid3DPolytopeTrajectoryAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name ? profile_name : "none";
    out_summary->master_seed = TRAJECTORY_MASTER_SEED;
    out_summary->pair_families = TRAJECTORY_PAIR_COUNT;
    out_summary->scales = TRAJECTORY_SCALE_COUNT;
    out_summary->order_variants = TRAJECTORY_ORDER_COUNT;
    out_summary->frames_per_trajectory = TRAJECTORY_FRAMES;
    out_summary->minimum_retention_ratio = 1.0;
    out_summary->first_failure_pair = -1;
    out_summary->first_failure_scale = -1;
    out_summary->first_failure_order = -1;
    out_summary->first_failure_frame = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "polytope_persistence_trajectory_v1") != 0) {
        record_failure(out_summary, BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PROFILE,
            0, -1, -1, -1, -1);
        return true;
    }
    if (!run_mixed_scale_probe(out_summary)) {
        record_failure(out_summary,
            BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PAIR_SCALE,
            TRAJECTORY_MASTER_SEED, -1, -1, -1, -1);
        return true;
    }
    for (int pair = 0; pair < TRAJECTORY_PAIR_COUNT; ++pair) {
        for (int scale_index = 0; scale_index < TRAJECTORY_SCALE_COUNT; ++scale_index) {
            for (int order = 0; order < TRAJECTORY_ORDER_COUNT; ++order) {
                const uint64_t seed = TRAJECTORY_MASTER_SEED ^
                    ((uint64_t)(pair + 1) * UINT64_C(0x9e3779b97f4a7c15)) ^
                    ((uint64_t)(scale_index + 1) * UINT64_C(0xd1b54a32d192ed03)) ^
                    ((uint64_t)(order + 1) * UINT64_C(0x94d049bb133111eb));
                const BallRigid3DPolytopeTrajectoryFailureStage stage =
                    run_trajectory(out_summary, pair, scale_index, order, seed);
                if (stage != BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE) {
                    record_failure(out_summary, stage, seed, pair, scale_index,
                        order, out_summary->generated_manifolds % TRAJECTORY_FRAMES);
                    return true;
                }
                ++out_summary->trajectories;
            }
        }
    }
    out_summary->deterministic_replays = 1;
    return true;
}

bool ball_rigid3d_polytope_trajectory_audit_summary_validate(
    const BallRigid3DPolytopeTrajectoryAuditSummary* summary) {
    const int trajectory_count = TRAJECTORY_PAIR_COUNT * TRAJECTORY_SCALE_COUNT *
        TRAJECTORY_ORDER_COUNT;
    const int manifold_count = trajectory_count * TRAJECTORY_FRAMES;
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "polytope_persistence_trajectory_v1") == 0 &&
        summary->master_seed == TRAJECTORY_MASTER_SEED &&
        summary->pair_families == TRAJECTORY_PAIR_COUNT &&
        summary->scales == TRAJECTORY_SCALE_COUNT &&
        summary->order_variants == TRAJECTORY_ORDER_COUNT &&
        summary->frames_per_trajectory == TRAJECTORY_FRAMES &&
        summary->trajectories == trajectory_count &&
        summary->generated_manifolds == manifold_count &&
        summary->face_manifolds > 0 && summary->edge_manifolds > 0 &&
        summary->feature_transitions > 0 && summary->exact_matches +
            summary->anchor_matches > 0 &&
        summary->warm_started_points > 0 && summary->anchor_retention_checks > 0 &&
        summary->finite_response_checks == manifold_count &&
        summary->minimum_retention_ratio >= 0.80 &&
        isfinite(summary->maximum_normalized_anchor_motion) &&
        isfinite(summary->maximum_linear_response_error_mps) &&
        isfinite(summary->maximum_angular_speed_radps) &&
        summary->deterministic_replays == 1 && summary->failures == 0 &&
        summary->mixed_scale_pairs == 3 &&
        summary->small_overmatch_rejections == 1 &&
        summary->unit_scale_retentions == 1 &&
        summary->large_scale_retentions == 1 &&
        summary->scale_change_resets == 1 &&
        summary->stale_scale_binding_rejections == 1 &&
        summary->first_failure_stage == BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE;
}

bool ball_rigid3d_polytope_trajectory_audit_summary_write(
    const BallRigid3DPolytopeTrajectoryAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "polytope_trajectory_audit profile=%s seed=0x%016llx pairs=%d scales=%d orders=%d frames=%d trajectories=%d manifolds=%d face=%d edge=%d transitions=%d exact=%d anchor=%d new=%d warm=%d ownership_transitions=%d ownership_isolations=%d retention_checks=%d response_checks=%d replays=%d mixed_pairs=%d small_reject=%d unit_retain=%d large_retain=%d scale_resets=%d stale_scale_reject=%d min_retention=%.12g max_anchor_motion=%.12g max_linear_error=%.12gmps max_angular_speed=%.12gradps failures=%d first_stage=%s first_seed=0x%016llx first_pair=%d first_scale=%d first_order=%d first_frame=%d\n",
        summary->profile_name, (unsigned long long)summary->master_seed,
        summary->pair_families, summary->scales, summary->order_variants,
        summary->frames_per_trajectory, summary->trajectories,
        summary->generated_manifolds, summary->face_manifolds,
        summary->edge_manifolds, summary->feature_transitions,
        summary->exact_matches, summary->anchor_matches, summary->new_points,
        summary->warm_started_points, summary->ownership_transitions,
        summary->ownership_isolations, summary->anchor_retention_checks,
        summary->finite_response_checks, summary->deterministic_replays,
        summary->mixed_scale_pairs, summary->small_overmatch_rejections,
        summary->unit_scale_retentions, summary->large_scale_retentions,
        summary->scale_change_resets, summary->stale_scale_binding_rejections,
        summary->minimum_retention_ratio, summary->maximum_normalized_anchor_motion,
        summary->maximum_linear_response_error_mps, summary->maximum_angular_speed_radps,
        summary->failures,
        ball_rigid3d_polytope_trajectory_failure_stage_name(summary->first_failure_stage),
        (unsigned long long)summary->first_failure_seed, summary->first_failure_pair,
        summary->first_failure_scale, summary->first_failure_order,
        summary->first_failure_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
