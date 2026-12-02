#include "physics/rigid3d/rigid_sphere_polytope_witness_audit_3d.h"

#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_sphere_polytope_oracle_3d.h"
#include "physics/rigid3d/rigid_contact_point_solver_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    WITNESS_FAMILY_COUNT = 3,
    WITNESS_FEATURE_COUNT = 3,
    WITNESS_VARIANT_COUNT = 6,
    WITNESS_TEMPORAL_FRAMES = 7
};

typedef enum WitnessFamily {
    WITNESS_BOX = 0,
    WITNESS_WEDGE,
    WITNESS_BEVELED
} WitnessFamily;

typedef enum WitnessVariant {
    WITNESS_BASELINE = 0,
    WITNESS_SWAPPED,
    WITNESS_TRANSLATED,
    WITNESS_SCALE_SMALL,
    WITNESS_SCALE_LARGE,
    WITNESS_QUATERNION_SIGN
} WitnessVariant;

typedef struct WitnessFixture {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallGjkShape3D sphere;
    BallGjkShape3D polytope;
    BallCollisionVec3 translation_m;
    double scale;
} WitnessFixture;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 value, double scale) {
    return ball_collision_geometry_vec3_scale(value, scale);
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static BallCollisionQuat3D quat_negate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){-q.w, -q.x, -q.y, -q.z};
}

static BallCollisionQuat3D orientation_for_family(WitnessFamily family) {
    static const BallCollisionVec3 axes[3] = {
        {0.3, 0.7, -0.2}, {-0.4, 0.2, 0.8}, {0.6, -0.5, 0.3}
    };
    static const double angles[3] = {0.51, -0.73, 0.92};
    BallCollisionVec3 axis;
    (void)ball_collision_geometry_vec3_normalize(axes[family], &axis);
    const double half = 0.5 * angles[family];
    const double sine = sin(half);
    return (BallCollisionQuat3D){cos(half), axis.x*sine, axis.y*sine, axis.z*sine};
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
    if (source == NULL || out_hull == NULL || !(factor > 0.0)) return false;
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scale_vec(source->local_vertices[i], factor);
    return ball_collision_convex_hull_3d_init(out_hull, source->name, vertices,
        source->vertex_count, source->faces, source->face_count);
}

static bool feature_anchor(WitnessFamily family, int feature,
    const WitnessFixture* fixture, BallCollisionVec3* out_anchor,
    BallCollisionVec3* out_direction) {
    BallCollisionVec3 local_anchor;
    BallCollisionVec3 local_direction;
    if (fixture == NULL || out_anchor == NULL || out_direction == NULL ||
        feature < 0 || feature >= WITNESS_FEATURE_COUNT) return false;
    if (family == WITNESS_BOX) {
        const BallCollisionVec3 h = fixture->polytope.data.box_half_extents_m;
        if (feature == 0) {
            local_anchor = ball_collision_vec3(h.x, 0.08*fixture->scale,
                -0.11*fixture->scale);
            local_direction = ball_collision_vec3(1.0, 0.0, 0.0);
        } else if (feature == 1) {
            local_anchor = ball_collision_vec3(h.x, h.y, -0.09*fixture->scale);
            local_direction = ball_collision_vec3(1.0, 1.0, 0.0);
        } else {
            local_anchor = h;
            local_direction = ball_collision_vec3(1.0, 1.0, 1.0);
        }
    } else {
        const BallCollisionConvexHull3D* hull = fixture->polytope.data.hull;
        const BallCollisionConvexHullFace3D* face = &hull->faces[0];
        if (feature == 0) {
            local_anchor = ball_collision_vec3(0.0, 0.0, 0.0);
            for (int i = 0; i < face->vertex_count; ++i)
                local_anchor = add(local_anchor,
                    hull->local_vertices[face->vertex_indices[i]]);
            local_anchor = scale_vec(local_anchor, 1.0 / face->vertex_count);
            local_direction = face->outward_normal;
        } else if (feature == 1) {
            local_anchor = scale_vec(add(
                hull->local_vertices[face->vertex_indices[0]],
                hull->local_vertices[face->vertex_indices[1]]), 0.5);
            local_direction = sub(local_anchor, hull->local_centroid_m);
        } else {
            local_anchor = hull->local_vertices[face->vertex_indices[0]];
            local_direction = sub(local_anchor, hull->local_centroid_m);
        }
    }
    BallCollisionVec3 unit;
    if (!ball_collision_geometry_vec3_normalize(local_direction, &unit)) return false;
    *out_anchor = add(fixture->polytope.position_m,
        rotate(fixture->polytope.orientation, local_anchor));
    *out_direction = rotate(fixture->polytope.orientation, unit);
    return ball_collision_geometry_vec3_normalize(*out_direction, out_direction);
}

static bool build_fixture(WitnessFamily family, int feature,
    WitnessVariant variant, WitnessFixture* out) {
    BallCollisionConvexHull3D base_wedge, base_beveled;
    if (out == NULL || !ball_collision_convex_hull_3d_wedge_fixture(&base_wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled))
        return false;
    memset(out, 0, sizeof(*out));
    out->scale = variant == WITNESS_SCALE_SMALL ? 0.25 :
        (variant == WITNESS_SCALE_LARGE ? 4.0 : 1.0);
    out->translation_m = variant == WITNESS_TRANSLATED ?
        ball_collision_vec3(83127.25, -42731.5, 21903.75) :
        ball_collision_vec3(0.0, 0.0, 0.0);
    if (!scale_hull(&base_wedge, out->scale, &out->wedge) ||
        !scale_hull(&base_beveled, out->scale, &out->beveled)) return false;
    BallCollisionQuat3D orientation = orientation_for_family(family);
    if (variant == WITNESS_QUATERNION_SIGN) orientation = quat_negate(orientation);
    if (family == WITNESS_BOX) {
        out->polytope = ball_gjk_shape_3d_box(out->translation_m, orientation,
            scale_vec(ball_collision_vec3(0.62, 0.47, 0.55), out->scale));
    } else {
        BallCollisionConvexHull3D* hull = family == WITNESS_WEDGE ?
            &out->wedge : &out->beveled;
        out->polytope = ball_gjk_shape_3d_hull(hull, out->translation_m,
            orientation);
        out->polytope.position_m = add(out->translation_m,
            scale_vec(rotate(orientation, hull->local_centroid_m), -1.0));
    }
    BallCollisionVec3 anchor, direction;
    if (!feature_anchor(family, feature, out, &anchor, &direction)) return false;
    const double radius = 0.27 * out->scale;
    const double depth = 0.018 * out->scale;
    out->sphere = ball_gjk_shape_3d_sphere(
        add(anchor, scale_vec(direction, radius - depth)), radius);
    return ball_gjk_shape_3d_validate(&out->sphere) &&
        ball_gjk_shape_3d_validate(&out->polytope);
}

static BallCollisionVec3 project_tangent(BallCollisionVec3 value,
    BallCollisionVec3 normal) {
    return sub(value, scale_vec(normal,
        ball_collision_geometry_vec3_dot(value, normal)));
}

static BallCollisionVec3 world_inverse_inertia_mul(const BallRigidBody3D* body,
    BallCollisionVec3 world_vector) {
    const BallCollisionQuat3D q = body->orientation;
    const BallCollisionQuat3D inverse = {q.w, -q.x, -q.y, -q.z};
    const BallCollisionVec3 local = rotate(inverse, world_vector);
    return rotate(q, ball_collision_vec3(
        local.x * body->inverse_inertia.x,
        local.y * body->inverse_inertia.y,
        local.z * body->inverse_inertia.z));
}

static bool make_body(const BallGjkShape3D* shape, bool sphere, int id,
    BallCollisionVec3 velocity, double scale, BallRigidBody3D* out) {
    const BallCollisionShape3D collision_shape = sphere ?
        ball_collision_shape_3d_sphere(shape->data.sphere_radius_m) :
        ball_collision_shape_3d_box(scale_vec(
            ball_collision_vec3(0.58, 0.49, 0.53), scale));
    if (!ball_rigid_body_init_dynamic_3d(out, id, collision_shape,
            shape->position_m, velocity, 1.7,
            ball_rigid_body_material_3d(0.0, 0.0))) return false;
    out->orientation = sphere ? ball_collision_quat3d_identity() :
        shape->orientation;
    return ball_rigid_body_validate_3d(out);
}

static void update_max(double* target, double value) {
    if (value > *target) *target = value;
}

static BallRigid3DSpherePolytopeWitnessFailureStage observe(
    const WitnessFixture* fixture, bool swapped,
    BallRigid3DSpherePolytopeWitnessSummary* summary,
    BallCollisionVec3* out_point,
    BallSpherePolytopeOracleFeatureKind3D* out_feature) {
    const BallGjkShape3D* a = swapped ? &fixture->polytope : &fixture->sphere;
    const BallGjkShape3D* b = swapped ? &fixture->sphere : &fixture->polytope;
    BallSpherePolytopeOracleResult3D oracle;
    BallConvexPenetrationResult3D penetration;
    BallConvexSupportManifold3D manifold;
    if (!ball_sphere_polytope_oracle_3d(a, b, &oracle) ||
        oracle.kind != BALL_SPHERE_POLYTOPE_ORACLE_3D_OVERLAP ||
        oracle.sphere_center_inside_polytope)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_ORACLE;
    ++summary->oracle_checks;
    if (!ball_convex_penetration_3d(a, b, 0, &penetration) ||
        penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PENETRATION;
    ++summary->penetration_checks;
    if (!ball_convex_support_manifold_3d(a, b, &penetration, &manifold) ||
        manifold.point_count != 1 ||
        manifold.feature_kind != BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_MANIFOLD;
    ++summary->manifold_checks;

    const BallCollisionVec3 expected = scale_vec(add(
        oracle.sphere_surface_point_m, oracle.closest_polytope_point_m), 0.5);
    const BallCollisionVec3 error = sub(manifold.points[0].point_m, expected);
    const double witness_error = length(error);
    const double tangential_error = length(project_tangent(
        error, oracle.normal_from_a_to_b));
    update_max(&summary->maximum_witness_error_m, witness_error);
    update_max(&summary->maximum_tangential_error_m, tangential_error);
    if (witness_error > 2.0e-6 * fixture->scale ||
        tangential_error > 1.0e-6 * fixture->scale)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_WITNESS;
    ++summary->witness_checks;

    const BallCollisionVec3 r_actual_a = sub(manifold.points[0].point_m,
        a->position_m);
    const BallCollisionVec3 r_actual_b = sub(manifold.points[0].point_m,
        b->position_m);
    const BallCollisionVec3 r_expected_a = sub(expected, a->position_m);
    const BallCollisionVec3 r_expected_b = sub(expected, b->position_m);
    const BallCollisionVec3 lever_actual_a =
        ball_collision_geometry_vec3_cross(r_actual_a,
            scale_vec(oracle.normal_from_a_to_b, -1.0));
    const BallCollisionVec3 lever_actual_b =
        ball_collision_geometry_vec3_cross(r_actual_b,
            oracle.normal_from_a_to_b);
    const BallCollisionVec3 lever_expected_a =
        ball_collision_geometry_vec3_cross(r_expected_a,
            scale_vec(oracle.normal_from_a_to_b, -1.0));
    const BallCollisionVec3 lever_expected_b =
        ball_collision_geometry_vec3_cross(r_expected_b,
            oracle.normal_from_a_to_b);
    const double lever_error = fmax(length(sub(lever_actual_a, lever_expected_a)),
        length(sub(lever_actual_b, lever_expected_b)));
    update_max(&summary->maximum_lever_error_m, lever_error);
    if (lever_error > 1.0e-6 * fixture->scale)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_LEVER_ARM;
    ++summary->lever_arm_checks;
    const double sphere_torque_arm = swapped ? length(lever_actual_b) :
        length(lever_actual_a);
    update_max(&summary->maximum_sphere_torque_arm_m, sphere_torque_arm);
    if (sphere_torque_arm > 1.0e-6 * fixture->scale)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_LEVER_ARM;
    ++summary->sphere_zero_torque_checks;

    BallRigidBody3D body_a, body_b;
    if (!make_body(a, a->kind == BALL_GJK_SHAPE_3D_SPHERE, 5301,
            oracle.normal_from_a_to_b, fixture->scale, &body_a) ||
        !make_body(b, b->kind == BALL_GJK_SHAPE_3D_SPHERE, 5302,
            ball_collision_vec3(0.0, 0.0, 0.0), fixture->scale, &body_b))
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_SOLVER;
    const BallRigid3DDynamicPairContact contact = {
        manifold.points[0].point_m, oracle.normal_from_a_to_b,
        penetration.penetration_depth_m, 0.0, 0.0
    };
    BallRigid3DDynamicPairContactResult result;
    if (!ball_rigid3d_solve_dynamic_pair_contact_point(
            &body_a, &body_b, &contact, &result) ||
        !result.response_applied || !(result.normal_impulse_kg_mps > 0.0))
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_SOLVER;
    ++summary->solver_checks;
    const BallCollisionVec3 expected_delta_a = world_inverse_inertia_mul(&body_a,
        scale_vec(lever_actual_a, result.normal_impulse_kg_mps));
    const BallCollisionVec3 expected_delta_b = world_inverse_inertia_mul(&body_b,
        scale_vec(lever_actual_b, result.normal_impulse_kg_mps));
    const double angular_error = fmax(length(sub(
        result.angular_velocity_delta_a_radps, expected_delta_a)), length(sub(
        result.angular_velocity_delta_b_radps, expected_delta_b)));
    update_max(&summary->maximum_angular_delta_error_radps, angular_error);
    if (angular_error > 1.0e-9)
        return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TORQUE;
    ++summary->torque_checks;
    *out_point = manifold.points[0].point_m;
    *out_feature = oracle.closest_feature_kind;
    return BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE;
}

static void record_failure(BallRigid3DSpherePolytopeWitnessSummary* summary,
    BallRigid3DSpherePolytopeWitnessFailureStage stage, int family, int feature,
    int variant, int frame) {
    ++summary->failures;
    ++summary->replay_records;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_family = family;
    summary->first_failure_feature = feature;
    summary->first_failure_variant = variant;
    summary->first_failure_frame = frame;
    fprintf(stderr,
        "sphere/polytope witness replay profile=sphere_polytope_witness_v1 family=%d feature=%d variant=%d frame=%d stage=%s\n",
        family, feature, variant, frame,
        ball_rigid3d_sphere_polytope_witness_failure_stage_name(stage));
}

static bool run_matrix(BallRigid3DSpherePolytopeWitnessSummary* summary) {
    for (int family = 0; family < WITNESS_FAMILY_COUNT; ++family) {
        for (int feature = 0; feature < WITNESS_FEATURE_COUNT; ++feature) {
            for (int variant = 0; variant < WITNESS_VARIANT_COUNT; ++variant) {
                WitnessFixture fixture;
                BallCollisionVec3 point;
                BallSpherePolytopeOracleFeatureKind3D observed_feature;
                if (!build_fixture((WitnessFamily)family, feature,
                        (WitnessVariant)variant, &fixture)) {
                    record_failure(summary,
                        BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FIXTURE,
                        family, feature, variant, -1);
                    return false;
                }
                const BallRigid3DSpherePolytopeWitnessFailureStage stage = observe(
                    &fixture, variant == WITNESS_SWAPPED, summary, &point,
                    &observed_feature);
                if (stage != BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE) {
                    record_failure(summary, stage, family, feature, variant, -1);
                    return false;
                }
                if ((int)observed_feature != feature + 1) {
                    record_failure(summary,
                        BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FEATURE,
                        family, feature, variant, -1);
                    return false;
                }
                if (feature == 0) ++summary->face_queries;
                else if (feature == 1) ++summary->edge_queries;
                else ++summary->vertex_queries;
                if (variant == WITNESS_SWAPPED) ++summary->swap_checks;
                else if (variant == WITNESS_TRANSLATED) ++summary->translation_checks;
                else if (variant == WITNESS_SCALE_SMALL ||
                        variant == WITNESS_SCALE_LARGE) ++summary->scale_checks;
                else if (variant == WITNESS_QUATERNION_SIGN)
                    ++summary->quaternion_sign_checks;
                ++summary->matrix_queries;
            }
            ++summary->base_cases;
        }
    }
    return true;
}

static bool run_temporal_track(BallRigid3DSpherePolytopeWitnessSummary* summary) {
    static const BallCollisionVec3 centers[WITNESS_TEMPORAL_FRAMES] = {
        {0.825, 0.45, 0.45}, {0.825, 0.57, 0.45},
        {0.825, 0.595, 0.45}, {0.825, 0.62, 0.45},
        {0.825, 0.65, 0.45}, {0.825, 0.64, 0.62},
        {0.825, 0.64, 0.64}
    };
    static const BallSpherePolytopeOracleFeatureKind3D expected_features[
        WITNESS_TEMPORAL_FRAMES] = {
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_FACE,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_EDGE,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX,
        BALL_SPHERE_POLYTOPE_ORACLE_FEATURE_3D_VERTEX
    };
    for (int order = 0; order < 2; ++order) {
        BallCollisionVec3 previous_actual = ball_collision_vec3(0.0, 0.0, 0.0);
        BallCollisionVec3 previous_expected = ball_collision_vec3(0.0, 0.0, 0.0);
        for (int frame = 0; frame < WITNESS_TEMPORAL_FRAMES; ++frame) {
            WitnessFixture fixture = {0};
            fixture.scale = 1.0;
            fixture.polytope = ball_gjk_shape_3d_box(
                ball_collision_vec3(0.0, 0.0, 0.0),
                ball_collision_quat3d_identity(),
                ball_collision_vec3(0.6, 0.6, 0.6));
            fixture.sphere = ball_gjk_shape_3d_sphere(centers[frame], 0.25);
            BallCollisionVec3 actual;
            BallSpherePolytopeOracleFeatureKind3D feature;
            const BallRigid3DSpherePolytopeWitnessFailureStage stage = observe(
                &fixture, order != 0, summary, &actual, &feature);
            if (stage != BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE ||
                feature != expected_features[frame]) {
                record_failure(summary, stage !=
                        BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE ? stage :
                        BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FEATURE,
                    WITNESS_BOX, (int)expected_features[frame] - 1, order, frame);
                return false;
            }
            const BallGjkShape3D* a = order ? &fixture.polytope : &fixture.sphere;
            const BallGjkShape3D* b = order ? &fixture.sphere : &fixture.polytope;
            BallSpherePolytopeOracleResult3D oracle;
            if (!ball_sphere_polytope_oracle_3d(a, b, &oracle)) return false;
            const BallCollisionVec3 expected = scale_vec(add(
                oracle.sphere_surface_point_m, oracle.closest_polytope_point_m), 0.5);
            if (frame > 0) {
                const double delta_error = length(sub(
                    sub(actual, previous_actual),
                    sub(expected, previous_expected)));
                update_max(&summary->maximum_temporal_delta_error_m, delta_error);
                if (delta_error > 2.0e-6) {
                    record_failure(summary,
                        BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TEMPORAL,
                        WITNESS_BOX, (int)feature - 1, order, frame);
                    return false;
                }
                ++summary->temporal_transition_checks;
            }
            previous_actual = actual;
            previous_expected = expected;
            ++summary->temporal_queries;
        }
    }
    return true;
}

const char* ball_rigid3d_sphere_polytope_witness_failure_stage_name(
    BallRigid3DSpherePolytopeWitnessFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE: return "none";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_ORACLE: return "oracle";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_MANIFOLD: return "manifold";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FEATURE: return "feature";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_WITNESS: return "witness";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_LEVER_ARM: return "lever_arm";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_SOLVER: return "solver";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TORQUE: return "torque";
        case BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TEMPORAL: return "temporal";
    }
    return "unknown";
}

bool ball_rigid3d_sphere_polytope_witness_summary_validate(
    const BallRigid3DSpherePolytopeWitnessSummary* s) {
    return s != NULL && s->profile_name != NULL &&
        s->polytope_families == WITNESS_FAMILY_COUNT &&
        s->feature_modes == WITNESS_FEATURE_COUNT &&
        s->variants_per_case == WITNESS_VARIANT_COUNT &&
        s->base_cases == 9 && s->matrix_queries == 54 &&
        s->temporal_queries == 14 && s->total_queries == 68 &&
        s->face_queries == 18 && s->edge_queries == 18 &&
        s->vertex_queries == 18 && s->swap_checks == 9 &&
        s->translation_checks == 9 && s->scale_checks == 18 &&
        s->quaternion_sign_checks == 9 && s->oracle_checks == 68 &&
        s->penetration_checks == 68 && s->manifold_checks == 68 &&
        s->witness_checks == 68 && s->lever_arm_checks == 68 &&
        s->solver_checks == 68 && s->torque_checks == 68 &&
        s->sphere_zero_torque_checks == 68 &&
        s->temporal_transition_checks == 12 &&
        isfinite(s->maximum_witness_error_m) &&
        isfinite(s->maximum_tangential_error_m) &&
        isfinite(s->maximum_lever_error_m) &&
        isfinite(s->maximum_sphere_torque_arm_m) &&
        isfinite(s->maximum_angular_delta_error_radps) &&
        isfinite(s->maximum_temporal_delta_error_m) &&
        s->replay_records == 0 && s->failures == 0 &&
        s->first_failure_stage ==
            BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE &&
        s->first_failure_family == -1 && s->first_failure_feature == -1 &&
        s->first_failure_variant == -1 && s->first_failure_frame == -1;
}

bool ball_rigid3d_sphere_polytope_witness_audit_run(const char* profile_name,
    BallRigid3DSpherePolytopeWitnessSummary* out) {
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    out->polytope_families = WITNESS_FAMILY_COUNT;
    out->feature_modes = WITNESS_FEATURE_COUNT;
    out->variants_per_case = WITNESS_VARIANT_COUNT;
    out->first_failure_family = -1;
    out->first_failure_feature = -1;
    out->first_failure_variant = -1;
    out->first_failure_frame = -1;
    if (profile_name == NULL || strcmp(profile_name,
            "sphere_polytope_witness_v1") != 0) {
        out->profile_name = profile_name != NULL ? profile_name : "none";
        record_failure(out,
            BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PROFILE,
            -1, -1, -1, -1);
        return true;
    }
    out->profile_name = profile_name;
    if (!run_matrix(out) || !run_temporal_track(out)) return false;
    out->total_queries = out->matrix_queries + out->temporal_queries;
    return true;
}

bool ball_rigid3d_sphere_polytope_witness_summary_write(
    const BallRigid3DSpherePolytopeWitnessSummary* s, char* buffer,
    size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_sphere_polytope_witness profile=%s families=%d features=%d variants=%d base_cases=%d matrix_queries=%d temporal_queries=%d total_queries=%d face=%d edge=%d vertex=%d swap=%d translation=%d scale=%d quaternion_sign=%d oracle=%d penetration=%d manifold=%d witness=%d lever_arm=%d solver=%d torque=%d sphere_zero_torque=%d temporal_transitions=%d max_witness_error=%.12gm max_tangential_error=%.12gm max_lever_error=%.12gm max_sphere_torque_arm=%.12gm max_angular_delta_error=%.12gradps max_temporal_delta_error=%.12gm replay_records=%d failures=%d first_stage=%s first_family=%d first_feature=%d first_variant=%d first_frame=%d\n",
        s->profile_name != NULL ? s->profile_name : "none",
        s->polytope_families, s->feature_modes, s->variants_per_case,
        s->base_cases, s->matrix_queries, s->temporal_queries,
        s->total_queries, s->face_queries, s->edge_queries,
        s->vertex_queries, s->swap_checks, s->translation_checks,
        s->scale_checks, s->quaternion_sign_checks, s->oracle_checks,
        s->penetration_checks, s->manifold_checks, s->witness_checks,
        s->lever_arm_checks, s->solver_checks, s->torque_checks,
        s->sphere_zero_torque_checks, s->temporal_transition_checks,
        s->maximum_witness_error_m, s->maximum_tangential_error_m,
        s->maximum_lever_error_m, s->maximum_sphere_torque_arm_m,
        s->maximum_angular_delta_error_radps,
        s->maximum_temporal_delta_error_m, s->replay_records, s->failures,
        ball_rigid3d_sphere_polytope_witness_failure_stage_name(
            s->first_failure_stage), s->first_failure_family,
        s->first_failure_feature, s->first_failure_variant,
        s->first_failure_frame);
    return written > 0 && (size_t)written < buffer_size;
}
