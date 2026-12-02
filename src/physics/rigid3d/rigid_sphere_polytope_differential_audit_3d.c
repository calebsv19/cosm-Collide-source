#include "physics/rigid3d/rigid_sphere_polytope_differential_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    SPHERE_POLYTOPE_FAMILY_COUNT = 3,
    SPHERE_POLYTOPE_SAMPLES_PER_FAMILY = 16,
    SPHERE_POLYTOPE_VARIANT_COUNT = 6
};

static const uint64_t SPHERE_POLYTOPE_MASTER_SEED =
    UINT64_C(0x5032385335320001);

typedef enum SpherePolytopeFamily {
    SPHERE_POLYTOPE_BOX = 0,
    SPHERE_POLYTOPE_WEDGE,
    SPHERE_POLYTOPE_BEVELED
} SpherePolytopeFamily;

typedef enum SpherePolytopeVariant {
    SPHERE_POLYTOPE_BASELINE = 0,
    SPHERE_POLYTOPE_SWAPPED,
    SPHERE_POLYTOPE_TRANSLATED,
    SPHERE_POLYTOPE_SCALE_SMALL,
    SPHERE_POLYTOPE_SCALE_LARGE,
    SPHERE_POLYTOPE_QUATERNION_SIGN
} SpherePolytopeVariant;

typedef struct SpherePolytopeParameters {
    uint64_t sample_seed;
    int placement_mode;
    int feature_mode;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 direction;
    BallCollisionVec3 translation_m;
    BallCollisionVec3 box_half_extents_m;
    double sphere_radius_m;
    double separation_gap_m;
    double near_gap_m;
    double shallow_depth_m;
    double containment_offset_m;
} SpherePolytopeParameters;

typedef struct SpherePolytopeFixture {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallGjkShape3D sphere;
    BallGjkShape3D polytope;
} SpherePolytopeFixture;

typedef struct SpherePolytopeObservation {
    BallSpherePolytopeOracleResult3D oracle;
    BallGjkResult3D gjk;
    BallConvexPenetrationResult3D penetration;
} SpherePolytopeObservation;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 v, double factor) {
    return ball_collision_geometry_vec3_scale(v, factor);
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
    return (double)(rng_next(state) >> 11) *
        (1.0 / 9007199254740992.0);
}

static double rng_range(uint64_t* state, double low, double high) {
    return low + (high - low) * rng_unit(state);
}

static BallCollisionVec3 rng_direction(uint64_t* state) {
    for (int attempt = 0; attempt < 16; ++attempt) {
        BallCollisionVec3 unit;
        const BallCollisionVec3 candidate = {
            rng_range(state, -1.0, 1.0), rng_range(state, -1.0, 1.0),
            rng_range(state, -1.0, 1.0)
        };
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

static bool scale_hull(const BallCollisionConvexHull3D* source, double factor,
    BallCollisionConvexHull3D* out_hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    if (source == NULL || out_hull == NULL || !isfinite(factor) || factor <= 0.0)
        return false;
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scale_vec(source->local_vertices[i], factor);
    return ball_collision_convex_hull_3d_init(out_hull, source->name, vertices,
        source->vertex_count, source->faces, source->face_count);
}

static BallCollisionVec3 local_centroid(SpherePolytopeFamily family,
    const SpherePolytopeFixture* fixture) {
    if (family == SPHERE_POLYTOPE_WEDGE) return fixture->wedge.local_centroid_m;
    if (family == SPHERE_POLYTOPE_BEVELED)
        return fixture->beveled.local_centroid_m;
    return ball_collision_vec3(0.0, 0.0, 0.0);
}

static bool placement_feature(SpherePolytopeFamily family, int feature_mode,
    const SpherePolytopeFixture* fixture, BallCollisionVec3* out_anchor,
    BallCollisionVec3* out_direction) {
    BallCollisionVec3 local_anchor;
    BallCollisionVec3 local_direction;
    const BallGjkShape3D* polytope = &fixture->polytope;
    if (out_anchor == NULL || out_direction == NULL || feature_mode < 0 ||
        feature_mode > 2) return false;
    if (family == SPHERE_POLYTOPE_BOX) {
        const BallCollisionVec3 h = polytope->data.box_half_extents_m;
        if (feature_mode == 0) {
            local_anchor = ball_collision_vec3(h.x, 0.0, 0.0);
            local_direction = ball_collision_vec3(1.0, 0.0, 0.0);
        } else if (feature_mode == 1) {
            local_anchor = ball_collision_vec3(h.x, h.y, 0.0);
            local_direction = ball_collision_vec3(1.0, 1.0, 0.0);
        } else {
            local_anchor = ball_collision_vec3(h.x, h.y, h.z);
            local_direction = ball_collision_vec3(1.0, 1.0, 1.0);
        }
    } else {
        const BallCollisionConvexHull3D* hull = polytope->data.hull;
        const BallCollisionConvexHullFace3D* face = &hull->faces[0];
        if (feature_mode == 0) {
            local_anchor = ball_collision_vec3(0.0, 0.0, 0.0);
            for (int i = 0; i < face->vertex_count; ++i)
                local_anchor = add(local_anchor,
                    hull->local_vertices[face->vertex_indices[i]]);
            local_anchor = scale_vec(local_anchor, 1.0 / face->vertex_count);
            local_direction = face->outward_normal;
        } else if (feature_mode == 1) {
            local_anchor = scale_vec(add(
                hull->local_vertices[face->vertex_indices[0]],
                hull->local_vertices[face->vertex_indices[1]]), 0.5);
            local_direction = sub(local_anchor, hull->local_centroid_m);
        } else {
            local_anchor = hull->local_vertices[face->vertex_indices[0]];
            local_direction = sub(local_anchor, hull->local_centroid_m);
        }
    }
    BallCollisionVec3 unit_local;
    if (!ball_collision_geometry_vec3_normalize(local_direction, &unit_local))
        return false;
    *out_anchor = add(polytope->position_m,
        rotate(polytope->orientation, local_anchor));
    *out_direction = rotate(polytope->orientation, unit_local);
    return ball_collision_geometry_vec3_normalize(*out_direction, out_direction);
}

static bool build_fixture(SpherePolytopeFamily family,
    const SpherePolytopeParameters* parameters, double uniform_scale,
    BallCollisionVec3 translation, bool antipodal,
    SpherePolytopeFixture* out_fixture) {
    BallCollisionConvexHull3D base_wedge, base_beveled;
    if (parameters == NULL || out_fixture == NULL ||
        !ball_collision_convex_hull_3d_wedge_fixture(&base_wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled) ||
        !scale_hull(&base_wedge, uniform_scale, &out_fixture->wedge) ||
        !scale_hull(&base_beveled, uniform_scale, &out_fixture->beveled))
        return false;
    BallCollisionQuat3D orientation = parameters->orientation;
    if (antipodal) orientation = quat_negate(orientation);
    if (family == SPHERE_POLYTOPE_BOX) {
        out_fixture->polytope = ball_gjk_shape_3d_box(
            ball_collision_vec3(0.0, 0.0, 0.0), orientation,
            scale_vec(parameters->box_half_extents_m, uniform_scale));
    } else {
        out_fixture->polytope = ball_gjk_shape_3d_hull(
            family == SPHERE_POLYTOPE_WEDGE ? &out_fixture->wedge :
                &out_fixture->beveled,
            ball_collision_vec3(0.0, 0.0, 0.0), orientation);
        out_fixture->polytope.position_m = negate(rotate(orientation,
            local_centroid(family, out_fixture)));
    }
    const double radius = parameters->sphere_radius_m * uniform_scale;
    out_fixture->sphere = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(0.0, 0.0, 0.0), radius);
    if (parameters->placement_mode == 3) {
        out_fixture->sphere.position_m = scale_vec(parameters->direction,
            parameters->containment_offset_m * uniform_scale);
    } else {
        BallCollisionVec3 anchor, direction;
        if (!placement_feature(family, parameters->feature_mode, out_fixture,
                &anchor, &direction)) return false;
        double offset = radius;
        if (parameters->placement_mode == 0)
            offset += parameters->separation_gap_m * uniform_scale;
        else if (parameters->placement_mode == 1)
            offset -= parameters->shallow_depth_m * uniform_scale;
        else
            offset += parameters->near_gap_m * uniform_scale;
        out_fixture->sphere.position_m = add(anchor,
            scale_vec(direction, offset));
    }
    out_fixture->sphere.position_m = add(out_fixture->sphere.position_m,
        translation);
    out_fixture->polytope.position_m = add(out_fixture->polytope.position_m,
        translation);
    return ball_gjk_shape_3d_validate(&out_fixture->sphere) &&
        ball_gjk_shape_3d_validate(&out_fixture->polytope);
}

static SpherePolytopeParameters make_parameters(int family_index,
    int sample_index) {
    uint64_t state = SPHERE_POLYTOPE_MASTER_SEED ^
        ((uint64_t)(family_index + 1) * UINT64_C(0x9e3779b97f4a7c15)) ^
        ((uint64_t)(sample_index + 1) * UINT64_C(0xd1b54a32d192ed03));
    SpherePolytopeParameters p = {0};
    p.sample_seed = state;
    p.placement_mode = sample_index % 4;
    p.feature_mode = sample_index % 3;
    p.orientation = rng_orientation(&state);
    p.direction = rng_direction(&state);
    p.translation_m = ball_collision_vec3(
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0),
        rng_range(&state, -100000.0, 100000.0));
    p.box_half_extents_m = ball_collision_vec3(
        rng_range(&state, 0.3, 0.75), rng_range(&state, 0.3, 0.75),
        rng_range(&state, 0.3, 0.75));
    p.sphere_radius_m = rng_range(&state, 0.12, 0.38);
    p.separation_gap_m = rng_range(&state, 0.025, 0.075);
    p.near_gap_m = rng_range(&state, 1.0e-5, 5.0e-5);
    p.shallow_depth_m = rng_range(&state, 0.005, 0.020);
    p.containment_offset_m = rng_range(&state, 0.005, 0.025);
    return p;
}

static BallRigid3DSpherePolytopeDifferentialFailureStage observe(
    const SpherePolytopeFixture* fixture, bool swapped,
    SpherePolytopeObservation* out,
    BallRigid3DSpherePolytopeDifferentialSummary* summary) {
    const BallGjkShape3D* a = swapped ? &fixture->polytope : &fixture->sphere;
    const BallGjkShape3D* b = swapped ? &fixture->sphere : &fixture->polytope;
    SpherePolytopeObservation observation = {0};
    if (!ball_sphere_polytope_oracle_3d(a, b, &observation.oracle) ||
        !ball_sphere_polytope_oracle_result_3d_validate(&observation.oracle))
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_ORACLE;
    ++summary->oracle_checks;
    if (observation.oracle.tested_triangle_count > summary->maximum_tested_triangles)
        summary->maximum_tested_triangles = observation.oracle.tested_triangle_count;
    if (!ball_gjk_intersect_3d(a, b, 0, &observation.gjk) ||
        !ball_gjk_result_3d_validate(&observation.gjk))
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_GJK;
    ++summary->gjk_checks;
    if (observation.gjk.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT)
        ++summary->gjk_iteration_limit_hits;
    if (observation.gjk.analytic_recovery_used)
        ++summary->gjk_analytic_recoveries;
    else if (observation.gjk.iterations >
            summary->maximum_unrecovered_gjk_iterations)
        summary->maximum_unrecovered_gjk_iterations = observation.gjk.iterations;
    if (observation.gjk.iterations > summary->maximum_gjk_iterations)
        summary->maximum_gjk_iterations = observation.gjk.iterations;
    if (!ball_convex_penetration_3d(a, b, 0, &observation.penetration) ||
        !ball_convex_penetration_result_3d_validate(&observation.penetration))
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PENETRATION;
    ++summary->penetration_checks;
    if (observation.penetration.tested_direction_count >
            summary->maximum_penetration_directions)
        summary->maximum_penetration_directions =
            observation.penetration.tested_direction_count;
    *out = observation;
    return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE;
}

static BallRigid3DSpherePolytopeDifferentialFailureStage compare(
    SpherePolytopeVariant variant, double scale,
    const SpherePolytopeObservation* baseline,
    const SpherePolytopeObservation* observation,
    BallRigid3DSpherePolytopeDifferentialSummary* summary) {
    const BallSpherePolytopeOracleKind3D expected = baseline->oracle.kind;
    if (observation->oracle.kind != expected ||
        observation->gjk.kind != (BallGjkIntersectionKind3D)observation->oracle.kind ||
        observation->penetration.kind !=
            (BallConvexPenetrationKind3D)observation->oracle.kind)
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_CLASSIFICATION;
    ++summary->classification_matches;
    if (expected != BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP)
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE;
    ++summary->depth_checks;
    const double depth_error = fabs(observation->penetration.penetration_depth_m -
        observation->oracle.penetration_depth_m);
    update_max(&summary->maximum_depth_error_m, depth_error);
    if (depth_error > 1.0e-6 * scale)
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_DEPTH;
    const double uniqueness_tolerance = 1.0e-6 * scale;
    if (observation->oracle.closest_point_tie_count == 1 &&
        observation->oracle.closest_distance_gap_m > uniqueness_tolerance) {
        ++summary->unique_normal_checks;
        const double normal_error = fabs(1.0 -
            ball_collision_geometry_vec3_dot(
                observation->oracle.normal_from_a_to_b,
                observation->penetration.normal_from_a_to_b));
        update_max(&summary->maximum_normal_error, normal_error);
        if (normal_error > 1.0e-5)
            return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NORMAL;
    } else {
        ++summary->ambiguous_normal_cases;
    }
    const double variant_scale = variant == SPHERE_POLYTOPE_SCALE_SMALL ? 0.25 :
        (variant == SPHERE_POLYTOPE_SCALE_LARGE ? 4.0 : 1.0);
    const double metamorphic_error = fabs(
        observation->oracle.penetration_depth_m / variant_scale -
        baseline->oracle.penetration_depth_m);
    update_max(&summary->maximum_metamorphic_depth_error_m, metamorphic_error);
    if (metamorphic_error > 1.0e-6)
        return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_METAMORPHIC;
    return BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE;
}

static void record_failure(
    BallRigid3DSpherePolytopeDifferentialSummary* summary,
    BallRigid3DSpherePolytopeDifferentialFailureStage stage,
    const SpherePolytopeParameters* parameters, int family, int sample,
    int variant, const SpherePolytopeObservation* observation) {
    ++summary->failures;
    ++summary->replay_records;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_seed = parameters != NULL ? parameters->sample_seed : 0;
    summary->first_failure_family = family;
    summary->first_failure_sample = sample;
    summary->first_failure_variant = variant;
    fprintf(stderr,
        "sphere/polytope differential replay profile=sphere_polytope_differential_v1 master_seed=0x%016llx sample_seed=0x%016llx family=%d sample=%d variant=%d stage=%s oracle=%s gjk=%s gjk_iterations=%d gjk_simplex=%d gjk_direction=(%.12g,%.12g,%.12g) penetration=%s inside=%d feature=%s oracle_distance=%.12gm oracle_depth=%.12gm penetration_depth=%.12gm triangles=%d ties=%d distance_gap=%.12gm\n",
        (unsigned long long)summary->master_seed,
        (unsigned long long)summary->first_failure_seed, family, sample, variant,
        ball_rigid3d_sphere_polytope_differential_failure_stage_name(stage),
        observation != NULL ? ball_sphere_polytope_oracle_kind_3d_name(
            observation->oracle.kind) : "none",
        observation != NULL ? ball_gjk_intersection_kind_3d_name(
            observation->gjk.kind) : "none",
        observation != NULL ? observation->gjk.iterations : 0,
        observation != NULL ? observation->gjk.simplex_count : 0,
        observation != NULL ? observation->gjk.last_direction.x : 0.0,
        observation != NULL ? observation->gjk.last_direction.y : 0.0,
        observation != NULL ? observation->gjk.last_direction.z : 0.0,
        observation != NULL ? ball_convex_penetration_kind_3d_name(
            observation->penetration.kind) : "none",
        observation != NULL ? observation->oracle.sphere_center_inside_polytope : 0,
        observation != NULL ? ball_sphere_polytope_oracle_feature_kind_3d_name(
            observation->oracle.closest_feature_kind) : "none",
        observation != NULL ? observation->oracle.center_to_surface_distance_m : 0.0,
        observation != NULL ? observation->oracle.penetration_depth_m : 0.0,
        observation != NULL ? observation->penetration.penetration_depth_m : 0.0,
        observation != NULL ? observation->oracle.tested_triangle_count : 0,
        observation != NULL ? observation->oracle.closest_point_tie_count : 0,
        observation != NULL ? observation->oracle.closest_distance_gap_m : 0.0);
}

static bool run_matrix(BallRigid3DSpherePolytopeDifferentialSummary* summary) {
    for (int family = 0; family < SPHERE_POLYTOPE_FAMILY_COUNT; ++family) {
        for (int sample = 0; sample < SPHERE_POLYTOPE_SAMPLES_PER_FAMILY;
                ++sample) {
            const SpherePolytopeParameters parameters =
                make_parameters(family, sample);
            SpherePolytopeObservation baseline = {0};
            for (int variant = 0; variant < SPHERE_POLYTOPE_VARIANT_COUNT;
                    ++variant) {
                const SpherePolytopeVariant variant_kind =
                    (SpherePolytopeVariant)variant;
                const double scale = variant_kind == SPHERE_POLYTOPE_SCALE_SMALL ?
                    0.25 : (variant_kind == SPHERE_POLYTOPE_SCALE_LARGE ? 4.0 : 1.0);
                const BallCollisionVec3 translation =
                    variant_kind == SPHERE_POLYTOPE_TRANSLATED ?
                    parameters.translation_m : ball_collision_vec3(0.0, 0.0, 0.0);
                SpherePolytopeFixture fixture;
                SpherePolytopeObservation observation = {0};
                if (!build_fixture((SpherePolytopeFamily)family, &parameters,
                        scale, translation,
                        variant_kind == SPHERE_POLYTOPE_QUATERNION_SIGN,
                        &fixture)) {
                    record_failure(summary,
                        BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_FIXTURE,
                        &parameters, family, sample, variant, NULL);
                    return false;
                }
                BallRigid3DSpherePolytopeDifferentialFailureStage stage = observe(
                    &fixture, variant_kind == SPHERE_POLYTOPE_SWAPPED,
                    &observation, summary);
                if (stage !=
                        BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE) {
                    record_failure(summary, stage, &parameters, family, sample,
                        variant, &observation);
                    return false;
                }
                if (observation.gjk.iterations == summary->maximum_gjk_iterations) {
                    summary->maximum_gjk_seed = parameters.sample_seed;
                    summary->maximum_gjk_family = family;
                    summary->maximum_gjk_sample = sample;
                    summary->maximum_gjk_variant = variant;
                }
                ++summary->query_variants;
                if (observation.oracle.kind ==
                        BALL_SPHERE_POLYTOPE_ORACLE_3D_SEPARATED)
                    ++summary->separated_variants;
                else if (observation.oracle.kind ==
                        BALL_SPHERE_POLYTOPE_ORACLE_3D_TOUCHING)
                    ++summary->touching_variants;
                else ++summary->overlap_variants;
                if (observation.oracle.sphere_center_inside_polytope)
                    ++summary->inside_center_variants;
                else ++summary->outside_center_variants;
                if (observation.oracle.closest_feature_kind ==
                        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE)
                    ++summary->face_feature_variants;
                else if (observation.oracle.closest_feature_kind ==
                        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE)
                    ++summary->edge_feature_variants;
                else ++summary->vertex_feature_variants;
                if (variant_kind == SPHERE_POLYTOPE_BASELINE) baseline = observation;
                stage = compare(variant_kind, scale, &baseline, &observation,
                    summary);
                if (stage !=
                        BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE) {
                    record_failure(summary, stage, &parameters, family, sample,
                        variant, &observation);
                    return false;
                }
                if (variant_kind == SPHERE_POLYTOPE_SWAPPED)
                    ++summary->swap_checks;
                else if (variant_kind == SPHERE_POLYTOPE_TRANSLATED)
                    ++summary->translation_checks;
                else if (variant_kind == SPHERE_POLYTOPE_SCALE_SMALL ||
                        variant_kind == SPHERE_POLYTOPE_SCALE_LARGE)
                    ++summary->scale_checks;
                else if (variant_kind == SPHERE_POLYTOPE_QUATERNION_SIGN)
                    ++summary->quaternion_sign_checks;
            }
            ++summary->base_cases;
        }
    }
    return true;
}

const char* ball_rigid3d_sphere_polytope_differential_failure_stage_name(
    BallRigid3DSpherePolytopeDifferentialFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE: return "none";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_ORACLE: return "oracle";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_GJK: return "gjk";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_CLASSIFICATION: return "classification";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_DEPTH: return "depth";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NORMAL: return "normal";
        case BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_METAMORPHIC: return "metamorphic";
    }
    return "unknown";
}

bool ball_rigid3d_sphere_polytope_differential_summary_validate(
    const BallRigid3DSpherePolytopeDifferentialSummary* s) {
    return s != NULL && s->profile_name != NULL &&
        s->master_seed == SPHERE_POLYTOPE_MASTER_SEED &&
        s->polytope_families == SPHERE_POLYTOPE_FAMILY_COUNT &&
        s->samples_per_family == SPHERE_POLYTOPE_SAMPLES_PER_FAMILY &&
        s->variants_per_sample == SPHERE_POLYTOPE_VARIANT_COUNT &&
        s->base_cases == 48 && s->query_variants == 288 &&
        s->separated_variants + s->touching_variants + s->overlap_variants == 288 &&
        s->outside_center_variants + s->inside_center_variants == 288 &&
        s->face_feature_variants + s->edge_feature_variants +
            s->vertex_feature_variants == 288 &&
        s->oracle_checks == 288 && s->gjk_checks == 288 &&
        s->penetration_checks == 288 && s->classification_matches == 288 &&
        s->depth_checks == s->overlap_variants &&
        s->unique_normal_checks + s->ambiguous_normal_cases ==
            s->overlap_variants &&
        s->swap_checks == 48 && s->translation_checks == 48 &&
        s->scale_checks == 96 && s->quaternion_sign_checks == 48 &&
        s->maximum_tested_triangles > 0 &&
        s->maximum_gjk_iterations > 0 &&
        s->maximum_gjk_iterations <=
            BALL_GJK_3D_SPHERE_POLYTOPE_RECOVERY_AFTER_ITERATIONS + 1 &&
        s->maximum_unrecovered_gjk_iterations > 0 &&
        s->maximum_unrecovered_gjk_iterations <=
            BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_GJK_STABILITY_LIMIT &&
        s->gjk_analytic_recoveries > 0 && s->gjk_iteration_limit_hits == 0 &&
        s->maximum_gjk_seed != 0 &&
        s->maximum_gjk_family >= 0 &&
        s->maximum_gjk_family < SPHERE_POLYTOPE_FAMILY_COUNT &&
        s->maximum_gjk_sample >= 0 &&
        s->maximum_gjk_sample < SPHERE_POLYTOPE_SAMPLES_PER_FAMILY &&
        s->maximum_gjk_variant >= 0 &&
        s->maximum_gjk_variant < SPHERE_POLYTOPE_VARIANT_COUNT &&
        s->maximum_penetration_directions > 0 &&
        isfinite(s->maximum_depth_error_m) &&
        isfinite(s->maximum_normal_error) &&
        isfinite(s->maximum_metamorphic_depth_error_m) &&
        s->replay_records == 0 && s->failures == 0 &&
        s->first_failure_stage ==
            BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE &&
        s->first_failure_seed == 0 && s->first_failure_family == -1 &&
        s->first_failure_sample == -1 && s->first_failure_variant == -1;
}

bool ball_rigid3d_sphere_polytope_differential_audit_run(
    const char* profile_name,
    BallRigid3DSpherePolytopeDifferentialSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->master_seed = SPHERE_POLYTOPE_MASTER_SEED;
    out_summary->polytope_families = SPHERE_POLYTOPE_FAMILY_COUNT;
    out_summary->samples_per_family = SPHERE_POLYTOPE_SAMPLES_PER_FAMILY;
    out_summary->variants_per_sample = SPHERE_POLYTOPE_VARIANT_COUNT;
    out_summary->maximum_gjk_family = -1;
    out_summary->maximum_gjk_sample = -1;
    out_summary->maximum_gjk_variant = -1;
    out_summary->first_failure_family = -1;
    out_summary->first_failure_sample = -1;
    out_summary->first_failure_variant = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "sphere_polytope_differential_v1") != 0) {
        out_summary->profile_name = profile_name != NULL ? profile_name : "none";
        record_failure(out_summary,
            BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PROFILE,
            NULL, -1, -1, -1, NULL);
        return true;
    }
    out_summary->profile_name = profile_name;
    return run_matrix(out_summary);
}

bool ball_rigid3d_sphere_polytope_differential_summary_write(
    const BallRigid3DSpherePolytopeDifferentialSummary* s, char* buffer,
    size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_sphere_polytope_differential profile=%s master_seed=0x%016llx families=%d samples=%d variants=%d base_cases=%d queries=%d separated=%d touching=%d overlap=%d outside=%d inside=%d face=%d edge=%d vertex=%d oracle=%d gjk=%d penetration=%d classification_matches=%d depth_checks=%d unique_normals=%d ambiguous_normals=%d swap=%d translation=%d scale=%d quaternion_sign=%d max_triangles=%d max_gjk_iterations=%d max_unrecovered_gjk_iterations=%d gjk_stability_limit=%d gjk_analytic_recoveries=%d gjk_iteration_limit_hits=%d max_gjk_seed=0x%016llx max_gjk_family=%d max_gjk_sample=%d max_gjk_variant=%d max_penetration_directions=%d max_depth_error=%.9fm max_normal_error=%.9f max_metamorphic_depth_error=%.9fm replay_records=%d failures=%d first_stage=%s first_seed=0x%016llx first_family=%d first_sample=%d first_variant=%d\n",
        s->profile_name != NULL ? s->profile_name : "none",
        (unsigned long long)s->master_seed, s->polytope_families,
        s->samples_per_family, s->variants_per_sample, s->base_cases,
        s->query_variants, s->separated_variants, s->touching_variants,
        s->overlap_variants, s->outside_center_variants,
        s->inside_center_variants, s->face_feature_variants,
        s->edge_feature_variants, s->vertex_feature_variants, s->oracle_checks,
        s->gjk_checks, s->penetration_checks, s->classification_matches,
        s->depth_checks, s->unique_normal_checks, s->ambiguous_normal_cases,
        s->swap_checks, s->translation_checks, s->scale_checks,
        s->quaternion_sign_checks, s->maximum_tested_triangles,
        s->maximum_gjk_iterations,
        s->maximum_unrecovered_gjk_iterations,
        BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_GJK_STABILITY_LIMIT,
        s->gjk_analytic_recoveries, s->gjk_iteration_limit_hits,
        (unsigned long long)s->maximum_gjk_seed,
        s->maximum_gjk_family, s->maximum_gjk_sample,
        s->maximum_gjk_variant, s->maximum_penetration_directions,
        s->maximum_depth_error_m, s->maximum_normal_error,
        s->maximum_metamorphic_depth_error_m, s->replay_records, s->failures,
        ball_rigid3d_sphere_polytope_differential_failure_stage_name(
            s->first_failure_stage),
        (unsigned long long)s->first_failure_seed, s->first_failure_family,
        s->first_failure_sample, s->first_failure_variant);
    return written > 0 && (size_t)written < buffer_size;
}
