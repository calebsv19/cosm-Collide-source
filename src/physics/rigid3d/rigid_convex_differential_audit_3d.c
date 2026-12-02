#include "physics/rigid3d/rigid_convex_differential_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    DIFFERENTIAL_SHAPE_COUNT = 3,
    DIFFERENTIAL_PAIR_COUNT = 6,
    DIFFERENTIAL_SAMPLES_PER_PAIR = 16,
    DIFFERENTIAL_VARIANT_COUNT = 6
};

static const uint64_t DIFFERENTIAL_MASTER_SEED = UINT64_C(0x5032385335310001);

typedef enum DifferentialShapeKind {
    DIFFERENTIAL_BOX = 0,
    DIFFERENTIAL_WEDGE,
    DIFFERENTIAL_BEVELED
} DifferentialShapeKind;

typedef enum DifferentialVariant {
    DIFFERENTIAL_BASELINE = 0,
    DIFFERENTIAL_SWAPPED,
    DIFFERENTIAL_TRANSLATED,
    DIFFERENTIAL_SCALE_SMALL,
    DIFFERENTIAL_SCALE_LARGE,
    DIFFERENTIAL_QUATERNION_SIGN
} DifferentialVariant;

typedef struct DifferentialPairKind {
    DifferentialShapeKind a;
    DifferentialShapeKind b;
} DifferentialPairKind;

typedef struct DifferentialParameters {
    DifferentialPairKind pair;
    uint64_t sample_seed;
    int placement_mode;
    BallCollisionQuat3D orientation_a;
    BallCollisionQuat3D orientation_b;
    BallCollisionVec3 direction;
    BallCollisionVec3 translation_m;
    BallCollisionVec3 box_half_extents_a_m;
    BallCollisionVec3 box_half_extents_b_m;
    double overlap_offset_m;
    double separation_gap_m;
    double near_gap_m;
    double shallow_depth_m;
} DifferentialParameters;

typedef struct DifferentialFixture {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallGjkShape3D a;
    BallGjkShape3D b;
} DifferentialFixture;

typedef struct DifferentialObservation {
    BallPolytopeSatOracleResult3D oracle;
    BallGjkResult3D gjk;
    BallConvexPenetrationResult3D penetration;
} DifferentialObservation;

static const DifferentialPairKind PAIRS[DIFFERENTIAL_PAIR_COUNT] = {
    {DIFFERENTIAL_BOX, DIFFERENTIAL_BOX},
    {DIFFERENTIAL_BOX, DIFFERENTIAL_WEDGE},
    {DIFFERENTIAL_BOX, DIFFERENTIAL_BEVELED},
    {DIFFERENTIAL_WEDGE, DIFFERENTIAL_WEDGE},
    {DIFFERENTIAL_WEDGE, DIFFERENTIAL_BEVELED},
    {DIFFERENTIAL_BEVELED, DIFFERENTIAL_BEVELED}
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
        const BallCollisionVec3 candidate = {
            rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0)
        };
        BallCollisionVec3 unit;
        if (ball_collision_geometry_vec3_normalize(candidate, &unit)) return unit;
    }
    return ball_collision_vec3(1.0, 0.0, 0.0);
}

static BallCollisionQuat3D rng_orientation(uint64_t* state) {
    const BallCollisionVec3 axis = rng_direction(state);
    const double half_angle = 0.5 * rng_range(state, -2.7, 2.7);
    const double sine = sin(half_angle);
    return (BallCollisionQuat3D){
        cos(half_angle), axis.x*sine, axis.y*sine, axis.z*sine
    };
}

static BallCollisionQuat3D quat_negate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){-q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return add(v, add(scale_vec(uv, 2.0*q.w), scale_vec(uuv, 2.0)));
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

static BallCollisionVec3 local_centroid(DifferentialShapeKind kind,
    const DifferentialFixture* fixture) {
    if (kind == DIFFERENTIAL_WEDGE) return fixture->wedge.local_centroid_m;
    if (kind == DIFFERENTIAL_BEVELED) return fixture->beveled.local_centroid_m;
    return ball_collision_vec3(0.0, 0.0, 0.0);
}

static BallGjkShape3D make_shape(DifferentialShapeKind kind,
    const DifferentialParameters* parameters, bool shape_a, double scale,
    BallCollisionQuat3D orientation, const DifferentialFixture* fixture) {
    if (kind == DIFFERENTIAL_BOX) {
        const BallCollisionVec3 half = shape_a ?
            parameters->box_half_extents_a_m : parameters->box_half_extents_b_m;
        return ball_gjk_shape_3d_box(ball_collision_vec3(0.0, 0.0, 0.0),
            orientation, scale_vec(half, scale));
    }
    return ball_gjk_shape_3d_hull(
        kind == DIFFERENTIAL_WEDGE ? &fixture->wedge : &fixture->beveled,
        ball_collision_vec3(0.0, 0.0, 0.0), orientation);
}

static bool set_world_centroid(BallGjkShape3D* shape,
    DifferentialShapeKind kind, const DifferentialFixture* fixture,
    BallCollisionVec3 world_centroid) {
    if (shape == NULL || fixture == NULL) return false;
    shape->position_m = sub(world_centroid,
        rotate(shape->orientation, local_centroid(kind, fixture)));
    return ball_gjk_shape_3d_validate(shape);
}

static bool build_fixture(const DifferentialParameters* parameters,
    double uniform_scale, BallCollisionVec3 translation,
    bool antipodal_quaternions, DifferentialFixture* out_fixture) {
    BallCollisionConvexHull3D base_wedge, base_beveled;
    if (parameters == NULL || out_fixture == NULL ||
        !ball_collision_convex_hull_3d_wedge_fixture(&base_wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled) ||
        !scale_hull(&base_wedge, uniform_scale, &out_fixture->wedge) ||
        !scale_hull(&base_beveled, uniform_scale, &out_fixture->beveled)) return false;
    BallCollisionQuat3D qa = parameters->orientation_a;
    BallCollisionQuat3D qb = parameters->orientation_b;
    if (antipodal_quaternions) { qa = quat_negate(qa); qb = quat_negate(qb); }
    out_fixture->a = make_shape(parameters->pair.a, parameters, true,
        uniform_scale, qa, out_fixture);
    out_fixture->b = make_shape(parameters->pair.b, parameters, false,
        uniform_scale, qb, out_fixture);
    if (!set_world_centroid(&out_fixture->a, parameters->pair.a, out_fixture,
            ball_collision_vec3(0.0, 0.0, 0.0)) ||
        !set_world_centroid(&out_fixture->b, parameters->pair.b, out_fixture,
            ball_collision_vec3(0.0, 0.0, 0.0))) return false;
    double centroid_distance;
    if (parameters->placement_mode == 1) {
        centroid_distance = parameters->overlap_offset_m * uniform_scale;
    } else {
        BallCollisionVec3 support_a, support_b;
        if (!ball_gjk_shape_support_3d(&out_fixture->a, parameters->direction,
                &support_a) ||
            !ball_gjk_shape_support_3d(&out_fixture->b,
                negate(parameters->direction), &support_b)) return false;
        const double support_distance = ball_collision_geometry_vec3_dot(
                support_a, parameters->direction) +
            ball_collision_geometry_vec3_dot(support_b,
                negate(parameters->direction));
        if (parameters->placement_mode == 0)
            centroid_distance = support_distance +
                parameters->separation_gap_m * uniform_scale;
        else if (parameters->placement_mode == 2)
            centroid_distance = support_distance +
                parameters->near_gap_m * uniform_scale;
        else
            centroid_distance = fmax(0.0, support_distance -
                parameters->shallow_depth_m * uniform_scale);
    }
    const BallCollisionVec3 half_offset = scale_vec(parameters->direction,
        0.5 * centroid_distance);
    return set_world_centroid(&out_fixture->a, parameters->pair.a, out_fixture,
            add(translation, negate(half_offset))) &&
        set_world_centroid(&out_fixture->b, parameters->pair.b, out_fixture,
            add(translation, half_offset));
}

static DifferentialParameters make_parameters(int pair_index, int sample_index) {
    uint64_t state = DIFFERENTIAL_MASTER_SEED ^
        ((uint64_t)(pair_index + 1) * UINT64_C(0x9e3779b97f4a7c15)) ^
        ((uint64_t)(sample_index + 1) * UINT64_C(0xd1b54a32d192ed03));
    DifferentialParameters parameters = {0};
    parameters.pair = PAIRS[pair_index];
    parameters.sample_seed = state;
    parameters.placement_mode = sample_index % 4;
    parameters.orientation_a = rng_orientation(&state);
    parameters.orientation_b = rng_orientation(&state);
    parameters.direction = rng_direction(&state);
    parameters.translation_m = ball_collision_vec3(
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0));
    parameters.box_half_extents_a_m = ball_collision_vec3(
        rng_range(&state, 0.22, 0.70), rng_range(&state, 0.22, 0.70),
        rng_range(&state, 0.22, 0.70));
    parameters.box_half_extents_b_m = ball_collision_vec3(
        rng_range(&state, 0.22, 0.70), rng_range(&state, 0.22, 0.70),
        rng_range(&state, 0.22, 0.70));
    parameters.overlap_offset_m = rng_range(&state, 0.025, 0.075);
    parameters.separation_gap_m = rng_range(&state, 0.025, 0.075);
    parameters.near_gap_m = rng_range(&state, 1.0e-5, 5.0e-5);
    parameters.shallow_depth_m = rng_range(&state, 0.005, 0.020);
    return parameters;
}

static BallRigid3DConvexDifferentialAuditFailureStage observe(
    const DifferentialFixture* fixture, bool swapped,
    DifferentialObservation* out,
    BallRigid3DConvexDifferentialAuditSummary* summary) {
    const BallGjkShape3D* a = swapped ? &fixture->b : &fixture->a;
    const BallGjkShape3D* b = swapped ? &fixture->a : &fixture->b;
    DifferentialObservation observation = {0};
    if (!ball_polytope_sat_oracle_3d(a, b, &observation.oracle) ||
        !ball_polytope_sat_oracle_result_3d_validate(&observation.oracle))
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_ORACLE;
    ++summary->oracle_checks;
    if (observation.oracle.tested_axis_count > summary->maximum_oracle_axes)
        summary->maximum_oracle_axes = observation.oracle.tested_axis_count;
    if (observation.oracle.face_axis_count > summary->maximum_oracle_face_axes)
        summary->maximum_oracle_face_axes = observation.oracle.face_axis_count;
    if (observation.oracle.edge_cross_axis_count >
            summary->maximum_oracle_edge_cross_axes)
        summary->maximum_oracle_edge_cross_axes =
            observation.oracle.edge_cross_axis_count;
    if (!ball_gjk_intersect_3d(a, b, 0, &observation.gjk) ||
        !ball_gjk_result_3d_validate(&observation.gjk))
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_GJK;
    ++summary->gjk_checks;
    if (observation.gjk.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT)
        ++summary->gjk_iteration_limit_hits;
    if (observation.gjk.iterations > summary->maximum_gjk_iterations)
        summary->maximum_gjk_iterations = observation.gjk.iterations;
    if (!ball_convex_penetration_3d(a, b, 0, &observation.penetration) ||
        !ball_convex_penetration_result_3d_validate(&observation.penetration))
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PENETRATION;
    ++summary->penetration_checks;
    if (observation.penetration.tested_direction_count >
            summary->maximum_penetration_directions)
        summary->maximum_penetration_directions =
            observation.penetration.tested_direction_count;
    *out = observation;
    return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE;
}

static BallRigid3DConvexDifferentialAuditFailureStage compare(
    DifferentialVariant variant, double scale, const DifferentialObservation* baseline,
    const DifferentialObservation* observation,
    BallRigid3DConvexDifferentialAuditSummary* summary) {
    const BallPolytopeSatOracleKind3D expected = baseline->oracle.kind;
    if (observation->oracle.kind != expected ||
        observation->gjk.kind != (BallGjkIntersectionKind3D)observation->oracle.kind ||
        observation->penetration.kind !=
            (BallConvexPenetrationKind3D)observation->oracle.kind)
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_CLASSIFICATION;
    ++summary->classification_matches;
    if (expected != BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP) return
        BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE;
    ++summary->depth_checks;
    const double depth_error = fabs(observation->penetration.penetration_depth_m -
        observation->oracle.penetration_depth_m);
    update_max(&summary->maximum_depth_error_m, depth_error);
    if (depth_error > 1.0e-6 * scale)
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_DEPTH;
    const double uniqueness_tolerance = 1.0e-6 * scale;
    if (observation->oracle.limiting_axis_tie_count == 1 &&
        observation->oracle.limiting_axis_gap_m > uniqueness_tolerance) {
        ++summary->unique_normal_checks;
        const double normal_error = fabs(1.0 -
            ball_collision_geometry_vec3_dot(
                observation->oracle.normal_from_a_to_b,
                observation->penetration.normal_from_a_to_b));
        update_max(&summary->maximum_normal_error, normal_error);
        if (normal_error > 1.0e-5)
            return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NORMAL;
    } else {
        ++summary->ambiguous_normal_cases;
    }
    const double baseline_scale = variant == DIFFERENTIAL_SCALE_SMALL ? 0.25 :
        (variant == DIFFERENTIAL_SCALE_LARGE ? 4.0 : 1.0);
    const double metamorphic_depth_error = fabs(
        observation->oracle.penetration_depth_m / baseline_scale -
        baseline->oracle.penetration_depth_m);
    update_max(&summary->maximum_metamorphic_depth_error_m,
        metamorphic_depth_error);
    if (metamorphic_depth_error > 1.0e-6)
        return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_METAMORPHIC;
    return BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE;
}

static void record_failure(BallRigid3DConvexDifferentialAuditSummary* summary,
    BallRigid3DConvexDifferentialAuditFailureStage stage,
    const DifferentialParameters* parameters, int pair_index, int sample_index,
    int variant_index, const DifferentialObservation* observation) {
    ++summary->failures;
    ++summary->replay_records;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_seed = parameters != NULL ? parameters->sample_seed : 0;
    summary->first_failure_pair = pair_index;
    summary->first_failure_sample = sample_index;
    summary->first_failure_variant = variant_index;
    fprintf(stderr,
        "convex differential replay profile=convex_polytope_differential_v1 master_seed=0x%016llx sample_seed=0x%016llx pair=%d sample=%d variant=%d stage=%s oracle=%s gjk=%s penetration=%s oracle_depth=%.12gm penetration_depth=%.12gm oracle_axis=%s oracle_axes=%d face_axes=%d edge_cross_axes=%d oracle_gap=%.12gm oracle_ties=%d\n",
        (unsigned long long)summary->master_seed,
        (unsigned long long)summary->first_failure_seed, pair_index,
        sample_index, variant_index,
        ball_rigid3d_convex_differential_audit_failure_stage_name(stage),
        observation != NULL ? ball_polytope_sat_oracle_kind_3d_name(
            observation->oracle.kind) : "none",
        observation != NULL ? ball_gjk_intersection_kind_3d_name(
            observation->gjk.kind) : "none",
        observation != NULL ? ball_convex_penetration_kind_3d_name(
            observation->penetration.kind) : "none",
        observation != NULL ? observation->oracle.penetration_depth_m : 0.0,
        observation != NULL ? observation->penetration.penetration_depth_m : 0.0,
        observation != NULL ? ball_polytope_sat_oracle_axis_kind_3d_name(
            observation->oracle.limiting_axis_kind) : "none",
        observation != NULL ? observation->oracle.tested_axis_count : 0,
        observation != NULL ? observation->oracle.face_axis_count : 0,
        observation != NULL ? observation->oracle.edge_cross_axis_count : 0,
        observation != NULL ? observation->oracle.limiting_axis_gap_m : 0.0,
        observation != NULL ? observation->oracle.limiting_axis_tie_count : 0);
}

static bool run_matrix(BallRigid3DConvexDifferentialAuditSummary* summary) {
    for (int pair_index = 0; pair_index < DIFFERENTIAL_PAIR_COUNT; ++pair_index) {
        for (int sample_index = 0; sample_index < DIFFERENTIAL_SAMPLES_PER_PAIR;
                ++sample_index) {
            const DifferentialParameters parameters =
                make_parameters(pair_index, sample_index);
            DifferentialObservation baseline = {0};
            for (int variant_index = 0; variant_index < DIFFERENTIAL_VARIANT_COUNT;
                    ++variant_index) {
                const DifferentialVariant variant =
                    (DifferentialVariant)variant_index;
                const double scale = variant == DIFFERENTIAL_SCALE_SMALL ? 0.25 :
                    (variant == DIFFERENTIAL_SCALE_LARGE ? 4.0 : 1.0);
                const BallCollisionVec3 translation =
                    variant == DIFFERENTIAL_TRANSLATED ? parameters.translation_m :
                    ball_collision_vec3(0.0, 0.0, 0.0);
                DifferentialFixture fixture;
                DifferentialObservation observation = {0};
                if (!build_fixture(&parameters, scale, translation,
                        variant == DIFFERENTIAL_QUATERNION_SIGN, &fixture)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_FIXTURE,
                        &parameters, pair_index, sample_index, variant_index, NULL);
                    return false;
                }
                BallRigid3DConvexDifferentialAuditFailureStage stage = observe(
                    &fixture, variant == DIFFERENTIAL_SWAPPED, &observation, summary);
                if (stage != BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE) {
                    record_failure(summary, stage, &parameters, pair_index,
                        sample_index, variant_index, &observation);
                    return false;
                }
                if (observation.gjk.iterations == summary->maximum_gjk_iterations) {
                    summary->maximum_gjk_seed = parameters.sample_seed;
                    summary->maximum_gjk_pair = pair_index;
                    summary->maximum_gjk_sample = sample_index;
                    summary->maximum_gjk_variant = variant_index;
                }
                ++summary->query_variants;
                if (observation.oracle.kind == BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP)
                    ++summary->overlap_variants;
                else if (observation.oracle.kind ==
                        BALL_POLYTOPE_SAT_ORACLE_3D_TOUCHING)
                    ++summary->touching_variants;
                else
                    ++summary->separated_variants;
                if (variant == DIFFERENTIAL_BASELINE) baseline = observation;
                stage = compare(variant, scale, &baseline,
                    &observation, summary);
                if (stage != BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE) {
                    record_failure(summary, stage, &parameters, pair_index,
                        sample_index, variant_index, &observation);
                    return false;
                }
                if (variant == DIFFERENTIAL_SWAPPED) ++summary->swap_checks;
                else if (variant == DIFFERENTIAL_TRANSLATED)
                    ++summary->translation_checks;
                else if (variant == DIFFERENTIAL_SCALE_SMALL ||
                        variant == DIFFERENTIAL_SCALE_LARGE)
                    ++summary->scale_checks;
                else if (variant == DIFFERENTIAL_QUATERNION_SIGN)
                    ++summary->quaternion_sign_checks;
            }
            ++summary->base_cases;
        }
    }
    return true;
}

const char* ball_rigid3d_convex_differential_audit_failure_stage_name(
    BallRigid3DConvexDifferentialAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_ORACLE: return "oracle";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_GJK: return "gjk";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_CLASSIFICATION: return "classification";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_DEPTH: return "depth";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NORMAL: return "normal";
        case BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_METAMORPHIC: return "metamorphic";
    }
    return "unknown";
}

bool ball_rigid3d_convex_differential_audit_summary_validate(
    const BallRigid3DConvexDifferentialAuditSummary* s) {
    return s != NULL && s->profile_name != NULL &&
        s->master_seed == DIFFERENTIAL_MASTER_SEED &&
        s->shape_families == DIFFERENTIAL_SHAPE_COUNT &&
        s->pair_families == DIFFERENTIAL_PAIR_COUNT &&
        s->samples_per_pair == DIFFERENTIAL_SAMPLES_PER_PAIR &&
        s->variants_per_sample == DIFFERENTIAL_VARIANT_COUNT &&
        s->base_cases == 96 && s->query_variants == 576 &&
        s->separated_variants > 0 && s->overlap_variants > 0 &&
        s->separated_variants + s->touching_variants +
            s->overlap_variants == 576 &&
        s->oracle_checks == 576 && s->gjk_checks == 576 &&
        s->penetration_checks == 576 && s->classification_matches == 576 &&
        s->depth_checks == s->overlap_variants &&
        s->unique_normal_checks + s->ambiguous_normal_cases ==
            s->overlap_variants &&
        s->swap_checks == 96 && s->translation_checks == 96 &&
        s->scale_checks == 192 && s->quaternion_sign_checks == 96 &&
        s->maximum_oracle_axes > 0 &&
        s->maximum_oracle_axes <= BALL_POLYTOPE_SAT_ORACLE_3D_MAX_AXES &&
        s->maximum_oracle_face_axes > 0 &&
        s->maximum_oracle_edge_cross_axes >= 0 &&
        s->maximum_gjk_iterations > 0 &&
        s->maximum_gjk_iterations <=
            BALL_RIGID3D_CONVEX_DIFFERENTIAL_GJK_STABILITY_LIMIT &&
        s->gjk_iteration_limit_hits == 0 &&
        s->maximum_gjk_seed != 0 && s->maximum_gjk_pair >= 0 &&
        s->maximum_gjk_pair < DIFFERENTIAL_PAIR_COUNT &&
        s->maximum_gjk_sample >= 0 &&
        s->maximum_gjk_sample < DIFFERENTIAL_SAMPLES_PER_PAIR &&
        s->maximum_gjk_variant >= 0 &&
        s->maximum_gjk_variant < DIFFERENTIAL_VARIANT_COUNT &&
        s->maximum_penetration_directions > 0 &&
        isfinite(s->maximum_depth_error_m) &&
        isfinite(s->maximum_normal_error) &&
        isfinite(s->maximum_metamorphic_depth_error_m) &&
        s->replay_records == 0 && s->failures == 0 &&
        s->first_failure_stage ==
            BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE &&
        s->first_failure_seed == 0 && s->first_failure_pair == -1 &&
        s->first_failure_sample == -1 && s->first_failure_variant == -1;
}

bool ball_rigid3d_convex_differential_audit_run(const char* profile_name,
    BallRigid3DConvexDifferentialAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name;
    out_summary->master_seed = DIFFERENTIAL_MASTER_SEED;
    out_summary->first_failure_pair = -1;
    out_summary->first_failure_sample = -1;
    out_summary->first_failure_variant = -1;
    out_summary->maximum_gjk_pair = -1;
    out_summary->maximum_gjk_sample = -1;
    out_summary->maximum_gjk_variant = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "convex_polytope_differential_v1") != 0) {
        out_summary->failures = 1;
        out_summary->replay_records = 1;
        out_summary->first_failure_stage =
            BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PROFILE;
        return true;
    }
    out_summary->shape_families = DIFFERENTIAL_SHAPE_COUNT;
    out_summary->pair_families = DIFFERENTIAL_PAIR_COUNT;
    out_summary->samples_per_pair = DIFFERENTIAL_SAMPLES_PER_PAIR;
    out_summary->variants_per_sample = DIFFERENTIAL_VARIANT_COUNT;
    (void)run_matrix(out_summary);
    return true;
}

bool ball_rigid3d_convex_differential_audit_summary_write(
    const BallRigid3DConvexDifferentialAuditSummary* s, char* buffer,
    size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_differential_audit profile=%s master_seed=0x%016llx shapes=%d pairs=%d samples=%d variants=%d base_cases=%d queries=%d separated=%d touching=%d overlap=%d oracle=%d gjk=%d penetration=%d classification_matches=%d depth_checks=%d unique_normals=%d ambiguous_normals=%d swap=%d translation=%d scale=%d quaternion_sign=%d max_oracle_axes=%d max_face_axes=%d max_edge_cross_axes=%d max_gjk_iterations=%d gjk_stability_limit=%d gjk_iteration_limit_hits=%d max_gjk_seed=0x%016llx max_gjk_pair=%d max_gjk_sample=%d max_gjk_variant=%d max_penetration_directions=%d max_depth_error=%.9fm max_normal_error=%.9f max_metamorphic_depth_error=%.9fm replay_records=%d failures=%d first_stage=%s first_seed=0x%016llx first_pair=%d first_sample=%d first_variant=%d\n",
        s->profile_name != NULL ? s->profile_name : "none",
        (unsigned long long)s->master_seed, s->shape_families,
        s->pair_families, s->samples_per_pair, s->variants_per_sample,
        s->base_cases, s->query_variants, s->separated_variants,
        s->touching_variants, s->overlap_variants, s->oracle_checks, s->gjk_checks,
        s->penetration_checks, s->classification_matches, s->depth_checks,
        s->unique_normal_checks, s->ambiguous_normal_cases, s->swap_checks,
        s->translation_checks, s->scale_checks, s->quaternion_sign_checks,
        s->maximum_oracle_axes, s->maximum_oracle_face_axes,
        s->maximum_oracle_edge_cross_axes, s->maximum_gjk_iterations,
        BALL_RIGID3D_CONVEX_DIFFERENTIAL_GJK_STABILITY_LIMIT,
        s->gjk_iteration_limit_hits,
        (unsigned long long)s->maximum_gjk_seed, s->maximum_gjk_pair,
        s->maximum_gjk_sample, s->maximum_gjk_variant,
        s->maximum_penetration_directions, s->maximum_depth_error_m,
        s->maximum_normal_error, s->maximum_metamorphic_depth_error_m,
        s->replay_records, s->failures,
        ball_rigid3d_convex_differential_audit_failure_stage_name(
            s->first_failure_stage),
        (unsigned long long)s->first_failure_seed, s->first_failure_pair,
        s->first_failure_sample, s->first_failure_variant);
    return written > 0 && (size_t)written < buffer_size;
}
