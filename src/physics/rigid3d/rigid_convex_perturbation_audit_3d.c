#include "physics/rigid3d/rigid_convex_perturbation_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    PERTURBATION_SHAPE_COUNT = 4,
    PERTURBATION_PAIR_COUNT = 10,
    PERTURBATION_SAMPLES_PER_PAIR = 12,
    PERTURBATION_VARIANT_COUNT = 6
};

static const uint64_t PERTURBATION_MASTER_SEED = UINT64_C(0x5032385335300001);

typedef enum PerturbationShapeKind {
    PERTURBATION_SPHERE = 0,
    PERTURBATION_BOX,
    PERTURBATION_WEDGE,
    PERTURBATION_BEVELED
} PerturbationShapeKind;

typedef enum PerturbationVariant {
    PERTURBATION_BASELINE = 0,
    PERTURBATION_SWAPPED,
    PERTURBATION_TRANSLATED,
    PERTURBATION_SCALE_SMALL,
    PERTURBATION_SCALE_LARGE,
    PERTURBATION_QUATERNION_SIGN
} PerturbationVariant;

typedef struct PerturbationPairKind {
    PerturbationShapeKind a;
    PerturbationShapeKind b;
} PerturbationPairKind;

typedef struct PerturbationParameters {
    PerturbationPairKind pair;
    uint64_t sample_seed;
    bool overlap;
    BallCollisionQuat3D orientation_a;
    BallCollisionQuat3D orientation_b;
    BallCollisionVec3 direction;
    BallCollisionVec3 translation_m;
    double sphere_radius_a_m;
    double sphere_radius_b_m;
    BallCollisionVec3 box_half_extents_a_m;
    BallCollisionVec3 box_half_extents_b_m;
    double overlap_offset_m;
    double separation_gap_m;
} PerturbationParameters;

typedef struct PerturbationFixture {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallGjkShape3D a;
    BallGjkShape3D b;
} PerturbationFixture;

typedef struct PerturbationObservation {
    BallGjkResult3D gjk;
    BallConvexPenetrationResult3D penetration;
    BallConvexSupportManifold3D manifold;
    bool has_manifold;
} PerturbationObservation;

static const PerturbationPairKind PAIRS[PERTURBATION_PAIR_COUNT] = {
    {PERTURBATION_SPHERE, PERTURBATION_SPHERE},
    {PERTURBATION_SPHERE, PERTURBATION_BOX},
    {PERTURBATION_SPHERE, PERTURBATION_WEDGE},
    {PERTURBATION_SPHERE, PERTURBATION_BEVELED},
    {PERTURBATION_BOX, PERTURBATION_BOX},
    {PERTURBATION_BOX, PERTURBATION_WEDGE},
    {PERTURBATION_BOX, PERTURBATION_BEVELED},
    {PERTURBATION_WEDGE, PERTURBATION_WEDGE},
    {PERTURBATION_WEDGE, PERTURBATION_BEVELED},
    {PERTURBATION_BEVELED, PERTURBATION_BEVELED}
};

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 v, double scale) {
    return ball_collision_geometry_vec3_scale(v, scale);
}

static BallCollisionVec3 negate(BallCollisionVec3 v) {
    return scale_vec(v, -1.0);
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
    return (double)(rng_next(state) >> 11) * (1.0 / 9007199254740992.0);
}

static double rng_range(uint64_t* state, double low, double high) {
    return low + (high - low) * rng_unit(state);
}

static BallCollisionVec3 rng_direction(uint64_t* state) {
    for (int attempt = 0; attempt < 16; ++attempt) {
        BallCollisionVec3 value = {
            rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0)
        };
        BallCollisionVec3 normalized;
        if (ball_collision_geometry_vec3_normalize(value, &normalized))
            return normalized;
    }
    return ball_collision_vec3(1.0, 0.0, 0.0);
}

static BallCollisionQuat3D rng_orientation(uint64_t* state) {
    const BallCollisionVec3 axis = rng_direction(state);
    const double angle = rng_range(state, -2.7, 2.7);
    const double half = 0.5 * angle;
    const double sine = sin(half);
    return (BallCollisionQuat3D){
        cos(half), axis.x * sine, axis.y * sine, axis.z * sine
    };
}

static BallCollisionQuat3D quat_negate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){-q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return add(v, add(scale_vec(uv, 2.0 * q.w), scale_vec(uuv, 2.0)));
}

static bool scale_hull(const BallCollisionConvexHull3D* source, double scale,
    BallCollisionConvexHull3D* out_hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    if (source == NULL || out_hull == NULL || !isfinite(scale) || scale <= 0.0)
        return false;
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scale_vec(source->local_vertices[i], scale);
    return ball_collision_convex_hull_3d_init(out_hull, source->name, vertices,
        source->vertex_count, source->faces, source->face_count);
}

static BallCollisionVec3 local_centroid(PerturbationShapeKind kind,
    const PerturbationFixture* fixture) {
    if (kind == PERTURBATION_WEDGE) return fixture->wedge.local_centroid_m;
    if (kind == PERTURBATION_BEVELED) return fixture->beveled.local_centroid_m;
    return ball_collision_vec3(0.0, 0.0, 0.0);
}

static BallGjkShape3D make_shape(PerturbationShapeKind kind,
    const PerturbationParameters* parameters, bool shape_a, double scale,
    BallCollisionQuat3D orientation, const PerturbationFixture* fixture) {
    if (kind == PERTURBATION_SPHERE) {
        return ball_gjk_shape_3d_sphere(ball_collision_vec3(0.0, 0.0, 0.0),
            scale * (shape_a ? parameters->sphere_radius_a_m :
                parameters->sphere_radius_b_m));
    }
    if (kind == PERTURBATION_BOX) {
        const BallCollisionVec3 half = shape_a ?
            parameters->box_half_extents_a_m :
            parameters->box_half_extents_b_m;
        return ball_gjk_shape_3d_box(ball_collision_vec3(0.0, 0.0, 0.0),
            orientation, scale_vec(half, scale));
    }
    return ball_gjk_shape_3d_hull(
        kind == PERTURBATION_WEDGE ? &fixture->wedge : &fixture->beveled,
        ball_collision_vec3(0.0, 0.0, 0.0), orientation);
}

static bool set_world_centroid(BallGjkShape3D* shape,
    PerturbationShapeKind kind, const PerturbationFixture* fixture,
    BallCollisionVec3 world_centroid) {
    if (shape == NULL || fixture == NULL) return false;
    shape->position_m = sub(world_centroid,
        rotate(shape->orientation, local_centroid(kind, fixture)));
    return ball_gjk_shape_3d_validate(shape);
}

static bool build_fixture(const PerturbationParameters* parameters,
    double uniform_scale, BallCollisionVec3 translation,
    bool antipodal_quaternions, PerturbationFixture* out_fixture) {
    BallCollisionConvexHull3D base_wedge, base_beveled;
    if (parameters == NULL || out_fixture == NULL ||
        !ball_collision_convex_hull_3d_wedge_fixture(&base_wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled) ||
        !scale_hull(&base_wedge, uniform_scale, &out_fixture->wedge) ||
        !scale_hull(&base_beveled, uniform_scale, &out_fixture->beveled))
        return false;
    BallCollisionQuat3D qa = parameters->orientation_a;
    BallCollisionQuat3D qb = parameters->orientation_b;
    if (antipodal_quaternions) {
        qa = quat_negate(qa);
        qb = quat_negate(qb);
    }
    out_fixture->a = make_shape(parameters->pair.a, parameters, true,
        uniform_scale, qa, out_fixture);
    out_fixture->b = make_shape(parameters->pair.b, parameters, false,
        uniform_scale, qb, out_fixture);
    if (!set_world_centroid(&out_fixture->a, parameters->pair.a, out_fixture,
            ball_collision_vec3(0.0, 0.0, 0.0)) ||
        !set_world_centroid(&out_fixture->b, parameters->pair.b, out_fixture,
            ball_collision_vec3(0.0, 0.0, 0.0))) return false;

    double centroid_distance = 0.0;
    if (parameters->overlap) {
        centroid_distance = parameters->overlap_offset_m * uniform_scale;
    } else {
        BallCollisionVec3 support_a, support_b;
        if (!ball_gjk_shape_support_3d(&out_fixture->a,
                parameters->direction, &support_a) ||
            !ball_gjk_shape_support_3d(&out_fixture->b,
                negate(parameters->direction), &support_b)) return false;
        const double extent_a = ball_collision_geometry_vec3_dot(
            support_a, parameters->direction);
        const double extent_b = ball_collision_geometry_vec3_dot(
            support_b, negate(parameters->direction));
        centroid_distance = extent_a + extent_b +
            parameters->separation_gap_m * uniform_scale;
    }
    const BallCollisionVec3 half_offset = scale_vec(parameters->direction,
        0.5 * centroid_distance);
    const BallCollisionVec3 centroid_a = add(translation, negate(half_offset));
    const BallCollisionVec3 centroid_b = add(translation, half_offset);
    return set_world_centroid(&out_fixture->a, parameters->pair.a, out_fixture,
            centroid_a) &&
        set_world_centroid(&out_fixture->b, parameters->pair.b, out_fixture,
            centroid_b);
}

static PerturbationParameters make_parameters(int pair_index, int sample_index) {
    uint64_t state = PERTURBATION_MASTER_SEED ^
        ((uint64_t)(pair_index + 1) * UINT64_C(0x9e3779b97f4a7c15)) ^
        ((uint64_t)(sample_index + 1) * UINT64_C(0xd1b54a32d192ed03));
    PerturbationParameters parameters = {0};
    parameters.pair = PAIRS[pair_index];
    parameters.sample_seed = state;
    parameters.overlap = (sample_index & 1) != 0;
    parameters.orientation_a = rng_orientation(&state);
    parameters.orientation_b = rng_orientation(&state);
    parameters.direction = rng_direction(&state);
    parameters.translation_m = ball_collision_vec3(
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0));
    parameters.sphere_radius_a_m = rng_range(&state, 0.22, 0.70);
    parameters.sphere_radius_b_m = rng_range(&state, 0.22, 0.70);
    parameters.box_half_extents_a_m = ball_collision_vec3(
        rng_range(&state, 0.22, 0.70), rng_range(&state, 0.22, 0.70),
        rng_range(&state, 0.22, 0.70));
    parameters.box_half_extents_b_m = ball_collision_vec3(
        rng_range(&state, 0.22, 0.70), rng_range(&state, 0.22, 0.70),
        rng_range(&state, 0.22, 0.70));
    parameters.overlap_offset_m = rng_range(&state, 0.025, 0.075);
    parameters.separation_gap_m = rng_range(&state, 0.025, 0.075);
    return parameters;
}

static void record_failure(BallRigid3DConvexPerturbationAuditSummary* summary,
    BallRigid3DConvexPerturbationAuditFailureStage stage,
    const PerturbationParameters* parameters, int pair_index, int sample_index,
    int variant_index, const PerturbationObservation* observation) {
    ++summary->failures;
    ++summary->replay_records;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_seed = parameters != NULL ? parameters->sample_seed : 0;
    summary->first_failure_pair = pair_index;
    summary->first_failure_sample = sample_index;
    summary->first_failure_variant = variant_index;
    fprintf(stderr,
        "convex perturbation replay profile=convex_seeded_metamorphic_v1 master_seed=0x%016llx sample_seed=0x%016llx pair=%d sample=%d variant=%d stage=%s gjk=%s penetration=%s depth=%.12gm directions=%d\n",
        (unsigned long long)summary->master_seed,
        (unsigned long long)summary->first_failure_seed, pair_index,
        sample_index, variant_index,
        ball_rigid3d_convex_perturbation_audit_failure_stage_name(stage),
        observation != NULL ?
            ball_gjk_intersection_kind_3d_name(observation->gjk.kind) : "none",
        observation != NULL ? ball_convex_penetration_kind_3d_name(
            observation->penetration.kind) : "none",
        observation != NULL ? observation->penetration.penetration_depth_m : 0.0,
        observation != NULL ? observation->penetration.tested_direction_count : 0);
}

static bool observe(const PerturbationFixture* fixture, bool swapped,
    PerturbationObservation* out_observation,
    BallRigid3DConvexPerturbationAuditSummary* summary,
    BallRigid3DConvexPerturbationAuditFailureStage* out_failure_stage) {
    const BallGjkShape3D* a = swapped ? &fixture->b : &fixture->a;
    const BallGjkShape3D* b = swapped ? &fixture->a : &fixture->b;
    BallCollisionAabb3D aabb_a, aabb_b;
    PerturbationObservation observation = {0};
    if (out_failure_stage != NULL)
        *out_failure_stage =
            BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_BROADPHASE;
    if (!ball_collision_convex_broadphase_3d_shape_aabb(a, 0.0, &aabb_a) ||
        !ball_collision_convex_broadphase_3d_shape_aabb(b, 0.0, &aabb_b))
        return false;
    ++summary->broadphase_checks;
    const bool candidate = ball_collision_convex_broadphase_3d_aabb_overlap(
        &aabb_a, &aabb_b);
    if (candidate) ++summary->broadphase_candidates;
    else ++summary->broadphase_rejections;
    if (out_failure_stage != NULL)
        *out_failure_stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_GJK;
    if (!ball_gjk_intersect_3d(a, b, 0, &observation.gjk) ||
        !ball_gjk_result_3d_validate(&observation.gjk)) return false;
    ++summary->gjk_checks;
    if (observation.gjk.iterations > summary->maximum_gjk_iterations)
        summary->maximum_gjk_iterations = observation.gjk.iterations;
    if (out_failure_stage != NULL)
        *out_failure_stage =
            BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PENETRATION;
    if (!ball_convex_penetration_3d(a, b, 0, &observation.penetration) ||
        !ball_convex_penetration_result_3d_validate(&observation.penetration))
        return false;
    ++summary->penetration_checks;
    if (observation.penetration.tested_direction_count >
            summary->maximum_tested_directions)
        summary->maximum_tested_directions =
            observation.penetration.tested_direction_count;
    if (observation.penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
        if (out_failure_stage != NULL)
            *out_failure_stage =
                BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_MANIFOLD;
        if (!candidate || !ball_convex_support_manifold_3d(a, b,
                &observation.penetration, &observation.manifold) ||
            !ball_convex_manifold_3d_validate(&observation.manifold)) return false;
        observation.has_manifold = true;
        ++summary->manifold_checks;
    }
    *out_observation = observation;
    if (out_failure_stage != NULL)
        *out_failure_stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE;
    return true;
}

static bool point_set_error(const BallConvexSupportManifold3D* baseline,
    const BallConvexSupportManifold3D* variant, double scale,
    BallCollisionVec3 translation, bool swapped, double* out_error) {
    BallConvexManifoldFeatureKind3D expected_feature =
        baseline != NULL ? baseline->feature_kind :
            BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID;
    if (swapped && expected_feature == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A)
        expected_feature = BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B;
    else if (swapped &&
            expected_feature == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B)
        expected_feature = BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A;
    if (baseline == NULL || variant == NULL || out_error == NULL ||
        baseline->point_count != variant->point_count ||
        expected_feature != variant->feature_kind) return false;
    double maximum = 0.0;
    for (int i = 0; i < baseline->point_count; ++i) {
        const BallCollisionVec3 target = add(
            scale_vec(baseline->points[i].point_m, scale), translation);
        double best = INFINITY;
        for (int j = 0; j < variant->point_count; ++j) {
            const double error = ball_collision_geometry_vec3_length(sub(
                target, variant->points[j].point_m));
            if (error < best) best = error;
        }
        if (!isfinite(best)) return false;
        update_max(&maximum, best);
    }
    *out_error = maximum;
    return true;
}

static bool compare_variant(const PerturbationParameters* parameters,
    PerturbationVariant variant, const PerturbationObservation* baseline,
    const PerturbationObservation* observation,
    BallRigid3DConvexPerturbationAuditSummary* summary) {
    const BallConvexPenetrationKind3D expected = parameters->overlap ?
        BALL_CONVEX_PENETRATION_3D_OVERLAP :
        BALL_CONVEX_PENETRATION_3D_SEPARATED;
    if (observation->penetration.kind != expected ||
        observation->gjk.kind != (BallGjkIntersectionKind3D)expected ||
        observation->penetration.gjk_kind != observation->gjk.kind)
        return false;
    if (expected == BALL_CONVEX_PENETRATION_3D_SEPARATED) return true;

    double expected_scale = 1.0;
    BallCollisionVec3 translation = ball_collision_vec3(0.0, 0.0, 0.0);
    double expected_normal_sign = 1.0;
    if (variant == PERTURBATION_SWAPPED) expected_normal_sign = -1.0;
    if (variant == PERTURBATION_TRANSLATED)
        translation = parameters->translation_m;
    if (variant == PERTURBATION_SCALE_SMALL) expected_scale = 0.25;
    if (variant == PERTURBATION_SCALE_LARGE) expected_scale = 4.0;
    const double depth_error = fabs(observation->penetration.penetration_depth_m /
        expected_scale - baseline->penetration.penetration_depth_m);
    const double normal_dot = expected_normal_sign *
        ball_collision_geometry_vec3_dot(
            baseline->penetration.normal_from_a_to_b,
            observation->penetration.normal_from_a_to_b);
    const double normal_error = fabs(1.0 - normal_dot);
    double point_error = 0.0;
    if (!point_set_error(&baseline->manifold, &observation->manifold,
            expected_scale, translation, variant == PERTURBATION_SWAPPED,
            &point_error)) {
        fprintf(stderr,
            "convex perturbation manifold mismatch seed=0x%016llx variant=%d baseline_points=%d baseline_feature=%s variant_points=%d variant_feature=%s baseline_depth=%.12gm variant_depth=%.12gm normal_dot=%.12g\n",
            (unsigned long long)parameters->sample_seed, (int)variant,
            baseline->manifold.point_count,
            ball_convex_manifold_feature_kind_3d_name(
                baseline->manifold.feature_kind),
            observation->manifold.point_count,
            ball_convex_manifold_feature_kind_3d_name(
                observation->manifold.feature_kind),
            baseline->penetration.penetration_depth_m,
            observation->penetration.penetration_depth_m, normal_dot);
        return false;
    }
    update_max(&summary->maximum_depth_error_m, depth_error);
    update_max(&summary->maximum_normal_error, normal_error);
    update_max(&summary->maximum_point_error_m, point_error);
    const bool matches = depth_error <= 1.0e-6 && normal_error <= 1.0e-5 &&
        point_error <= 2.0e-6 * expected_scale;
    if (!matches) {
        fprintf(stderr,
            "convex perturbation metric mismatch seed=0x%016llx variant=%d depth_error=%.12g normal_error=%.12g point_error=%.12g baseline_faces=%d/%d variant_faces=%d/%d baseline_points=%d variant_points=%d\n",
            (unsigned long long)parameters->sample_seed, (int)variant,
            depth_error, normal_error, point_error,
            baseline->manifold.reference_face_index,
            baseline->manifold.incident_face_index,
            observation->manifold.reference_face_index,
            observation->manifold.incident_face_index,
            baseline->manifold.point_count, observation->manifold.point_count);
        for (int i = 0; i < baseline->manifold.point_count; ++i)
            fprintf(stderr,
                "convex perturbation baseline_point[%d]=(%.12g,%.12g,%.12g)\n",
                i, baseline->manifold.points[i].point_m.x,
                baseline->manifold.points[i].point_m.y,
                baseline->manifold.points[i].point_m.z);
        for (int i = 0; i < observation->manifold.point_count; ++i)
            fprintf(stderr,
                "convex perturbation variant_point[%d]=(%.12g,%.12g,%.12g)\n",
                i, observation->manifold.points[i].point_m.x,
                observation->manifold.points[i].point_m.y,
                observation->manifold.points[i].point_m.z);
    }
    return matches;
}

static bool run_matrix(BallRigid3DConvexPerturbationAuditSummary* summary) {
    for (int pair_index = 0; pair_index < PERTURBATION_PAIR_COUNT; ++pair_index) {
        for (int sample_index = 0; sample_index < PERTURBATION_SAMPLES_PER_PAIR;
                ++sample_index) {
            const PerturbationParameters parameters = make_parameters(
                pair_index, sample_index);
            PerturbationObservation baseline = {0};
            for (int variant_index = 0; variant_index < PERTURBATION_VARIANT_COUNT;
                    ++variant_index) {
                const PerturbationVariant variant =
                    (PerturbationVariant)variant_index;
                const double uniform_scale = variant == PERTURBATION_SCALE_SMALL ?
                    0.25 : (variant == PERTURBATION_SCALE_LARGE ? 4.0 : 1.0);
                const BallCollisionVec3 translation =
                    variant == PERTURBATION_TRANSLATED ?
                    parameters.translation_m : ball_collision_vec3(0.0, 0.0, 0.0);
                PerturbationFixture fixture;
                PerturbationObservation observation = {0};
                BallRigid3DConvexPerturbationAuditFailureStage observation_stage =
                    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE;
                if (!build_fixture(&parameters, uniform_scale, translation,
                        variant == PERTURBATION_QUATERNION_SIGN, &fixture)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_FIXTURE,
                        &parameters, pair_index, sample_index, variant_index,
                        NULL);
                    return false;
                }
                if (!observe(&fixture, variant == PERTURBATION_SWAPPED,
                        &observation, summary, &observation_stage)) {
                    record_failure(summary, observation_stage,
                        &parameters, pair_index, sample_index, variant_index,
                        &observation);
                    return false;
                }
                ++summary->query_variants;
                if (parameters.overlap) ++summary->overlap_variants;
                else ++summary->separated_variants;
                if (variant == PERTURBATION_BASELINE) baseline = observation;
                if (!compare_variant(&parameters, variant, &baseline,
                        &observation, summary)) {
                    BallRigid3DConvexPerturbationAuditFailureStage stage =
                        BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PENETRATION;
                    if (variant == PERTURBATION_SWAPPED)
                        stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SWAP;
                    else if (variant == PERTURBATION_TRANSLATED)
                        stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_TRANSLATION;
                    else if (variant == PERTURBATION_SCALE_SMALL ||
                            variant == PERTURBATION_SCALE_LARGE)
                        stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SCALE;
                    else if (variant == PERTURBATION_QUATERNION_SIGN)
                        stage = BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_QUATERNION_SIGN;
                    record_failure(summary, stage, &parameters, pair_index,
                        sample_index, variant_index, &observation);
                    return false;
                }
                if (variant == PERTURBATION_SWAPPED) ++summary->swap_checks;
                else if (variant == PERTURBATION_TRANSLATED)
                    ++summary->translation_checks;
                else if (variant == PERTURBATION_SCALE_SMALL ||
                        variant == PERTURBATION_SCALE_LARGE)
                    ++summary->scale_checks;
                else if (variant == PERTURBATION_QUATERNION_SIGN)
                    ++summary->quaternion_sign_checks;
            }
            ++summary->base_cases;
        }
    }
    return true;
}

const char* ball_rigid3d_convex_perturbation_audit_failure_stage_name(
    BallRigid3DConvexPerturbationAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_BROADPHASE: return "broadphase";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_GJK: return "gjk";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_MANIFOLD: return "manifold";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SWAP: return "swap";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_TRANSLATION: return "translation";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SCALE: return "scale";
        case BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_QUATERNION_SIGN: return "quaternion_sign";
    }
    return "unknown";
}

bool ball_rigid3d_convex_perturbation_audit_summary_validate(
    const BallRigid3DConvexPerturbationAuditSummary* s) {
    return s != NULL && s->profile_name != NULL &&
        s->master_seed == PERTURBATION_MASTER_SEED &&
        s->shape_families == PERTURBATION_SHAPE_COUNT &&
        s->pair_families == PERTURBATION_PAIR_COUNT &&
        s->samples_per_pair == PERTURBATION_SAMPLES_PER_PAIR &&
        s->variants_per_sample == PERTURBATION_VARIANT_COUNT &&
        s->base_cases == 120 && s->query_variants == 720 &&
        s->separated_variants == 360 && s->overlap_variants == 360 &&
        s->broadphase_checks == 720 &&
        s->broadphase_candidates + s->broadphase_rejections == 720 &&
        s->gjk_checks == 720 && s->penetration_checks == 720 &&
        s->manifold_checks == 360 && s->swap_checks == 120 &&
        s->translation_checks == 120 && s->scale_checks == 240 &&
        s->quaternion_sign_checks == 120 && s->replay_records == 0 &&
        s->maximum_gjk_iterations > 0 &&
        s->maximum_gjk_iterations <= BALL_GJK_3D_MAX_ITERATION_LIMIT &&
        s->maximum_tested_directions > 0 &&
        isfinite(s->maximum_depth_error_m) &&
        isfinite(s->maximum_normal_error) &&
        isfinite(s->maximum_point_error_m) && s->failures == 0 &&
        s->first_failure_stage ==
            BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE &&
        s->first_failure_seed == 0 && s->first_failure_pair == -1 &&
        s->first_failure_sample == -1 && s->first_failure_variant == -1;
}

bool ball_rigid3d_convex_perturbation_audit_run(const char* profile_name,
    BallRigid3DConvexPerturbationAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name;
    out_summary->master_seed = PERTURBATION_MASTER_SEED;
    out_summary->first_failure_pair = -1;
    out_summary->first_failure_sample = -1;
    out_summary->first_failure_variant = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "convex_seeded_metamorphic_v1") != 0) {
        ++out_summary->failures;
        ++out_summary->replay_records;
        out_summary->first_failure_stage =
            BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PROFILE;
        return true;
    }
    out_summary->shape_families = PERTURBATION_SHAPE_COUNT;
    out_summary->pair_families = PERTURBATION_PAIR_COUNT;
    out_summary->samples_per_pair = PERTURBATION_SAMPLES_PER_PAIR;
    out_summary->variants_per_sample = PERTURBATION_VARIANT_COUNT;
    (void)run_matrix(out_summary);
    return true;
}

bool ball_rigid3d_convex_perturbation_audit_summary_write(
    const BallRigid3DConvexPerturbationAuditSummary* s, char* buffer,
    size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_perturbation_audit profile=%s master_seed=0x%016llx shapes=%d pairs=%d samples=%d variants=%d base_cases=%d queries=%d separated=%d overlap=%d broadphase=%d candidates=%d rejected=%d gjk=%d penetration=%d manifolds=%d swap=%d translation=%d scale=%d quaternion_sign=%d replay_records=%d max_gjk_iterations=%d max_directions=%d max_depth_error=%.9fm max_normal_error=%.9f max_point_error=%.9fm failures=%d first_stage=%s first_seed=0x%016llx first_pair=%d first_sample=%d first_variant=%d\n",
        s->profile_name != NULL ? s->profile_name : "none",
        (unsigned long long)s->master_seed, s->shape_families,
        s->pair_families, s->samples_per_pair, s->variants_per_sample,
        s->base_cases, s->query_variants, s->separated_variants,
        s->overlap_variants, s->broadphase_checks,
        s->broadphase_candidates, s->broadphase_rejections, s->gjk_checks,
        s->penetration_checks, s->manifold_checks, s->swap_checks,
        s->translation_checks, s->scale_checks, s->quaternion_sign_checks,
        s->replay_records, s->maximum_gjk_iterations,
        s->maximum_tested_directions, s->maximum_depth_error_m,
        s->maximum_normal_error, s->maximum_point_error_m, s->failures,
        ball_rigid3d_convex_perturbation_audit_failure_stage_name(
            s->first_failure_stage),
        (unsigned long long)s->first_failure_seed, s->first_failure_pair,
        s->first_failure_sample, s->first_failure_variant);
    return written > 0 && (size_t)written < buffer_size;
}
