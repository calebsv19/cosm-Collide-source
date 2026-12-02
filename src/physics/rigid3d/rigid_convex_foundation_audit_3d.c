#include "physics/rigid3d/rigid_convex_foundation_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    AUDIT_SHAPE_COUNT = 4,
    AUDIT_PAIR_COUNT = 10,
    AUDIT_TRANSFORM_COUNT = 3
};

static const double AUDIT_PARITY_EPSILON = 1.0e-7;

typedef struct AuditFixtures {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
} AuditFixtures;

typedef struct AuditBody {
    BallRigidBody3D body;
    const BallCollisionConvexHull3D* hull;
} AuditBody;

static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 vec_add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 vec_sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 vec_scale(BallCollisionVec3 v, double scale) {
    return ball_collision_geometry_vec3_scale(v, scale);
}

static double vec_length(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_length(v);
}

static BallCollisionQuat3D quat_axis_angle(BallCollisionVec3 axis, double angle) {
    BallCollisionVec3 unit = ball_collision_vec3(1.0, 0.0, 0.0);
    if (!ball_collision_geometry_vec3_normalize(axis, &unit))
        return ball_collision_quat3d_identity();
    const double half = 0.5 * angle;
    const double scale = sin(half);
    return (BallCollisionQuat3D){cos(half), unit.x * scale, unit.y * scale,
        unit.z * scale};
}

static BallCollisionQuat3D quat_conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return vec_add(v, vec_add(vec_scale(uv, 2.0 * q.w), vec_scale(uuv, 2.0)));
}

static BallCollisionVec3 manifold_centroid(const BallConvexSupportManifold3D* manifold) {
    BallCollisionVec3 centroid = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < manifold->point_count; ++i)
        centroid = vec_add(centroid, manifold->points[i].point_m);
    return vec_scale(centroid, 1.0 / (double)manifold->point_count);
}

static void record_failure(BallRigid3DConvexFoundationAuditSummary* summary,
    BallRigid3DConvexFoundationAuditFailureStage stage, int case_index) {
    ++summary->failures;
    if (summary->first_failure_stage ==
        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_case = case_index;
    }
}

static void update_max(double* value, double candidate) {
    if (isfinite(candidate) && candidate > *value) *value = candidate;
}

static bool audit_shape(const AuditFixtures* fixtures, int kind,
    BallCollisionVec3 position, BallCollisionQuat3D orientation,
    BallGjkShape3D* out_shape) {
    if (out_shape == NULL || fixtures == NULL) return false;
    switch (kind) {
        case 0:
            *out_shape = ball_gjk_shape_3d_sphere(position, 0.5);
            break;
        case 1:
            *out_shape = ball_gjk_shape_3d_box(position, orientation,
                ball_collision_vec3(0.5, 0.4, 0.45));
            break;
        case 2:
            *out_shape = ball_gjk_shape_3d_hull(&fixtures->wedge, position,
                orientation);
            break;
        case 3:
            *out_shape = ball_gjk_shape_3d_hull(&fixtures->beveled, position,
                orientation);
            break;
        default:
            return false;
    }
    return ball_gjk_shape_3d_validate(out_shape);
}

static bool query_overlap(BallRigid3DConvexFoundationAuditSummary* summary,
    const BallGjkShape3D* a, const BallGjkShape3D* b,
    BallConvexPenetrationResult3D* penetration,
    BallConvexSupportManifold3D* manifold, int case_index) {
    BallGjkResult3D gjk;
    ++summary->gjk_queries;
    if (!ball_gjk_intersect_3d(a, b, 64, &gjk) ||
        gjk.kind != BALL_GJK_INTERSECTION_3D_OVERLAP) {
        record_failure(summary, BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_GJK,
            case_index);
        return false;
    }
    ++summary->penetration_queries;
    if (!ball_convex_penetration_3d(a, b, 128, penetration) ||
        penetration->kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
        !(penetration->penetration_depth_m > 0.0) ||
        !finite_vec(penetration->normal_from_a_to_b)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PENETRATION,
            case_index);
        return false;
    }
    ++summary->manifold_queries;
    if (!ball_convex_support_manifold_3d(a, b, penetration, manifold) ||
        !ball_convex_manifold_3d_validate(manifold)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MANIFOLD,
            case_index);
        return false;
    }
    return true;
}

static void audit_classification_matrix(const AuditFixtures* fixtures,
    BallRigid3DConvexFoundationAuditSummary* summary) {
    const BallCollisionQuat3D orientations[AUDIT_TRANSFORM_COUNT] = {
        {1.0, 0.0, 0.0, 0.0},
        {0.9829362506, 0.0, 0.1839465335, 0.0},
        {0.937646676, -0.149824925, 0.249708208, -0.17978991},
    };
    const BallCollisionVec3 overlap_offset = {0.14, -0.08, 0.11};
    const BallCollisionVec3 translation = {7.25, -3.5, 2.125};
    int case_index = 0;
    for (int kind_a = 0; kind_a < AUDIT_SHAPE_COUNT; ++kind_a) {
        for (int kind_b = kind_a; kind_b < AUDIT_SHAPE_COUNT; ++kind_b) {
            for (int variant = 0; variant < AUDIT_TRANSFORM_COUNT; ++variant) {
                BallGjkShape3D a;
                BallGjkShape3D b;
                BallGjkShape3D separated_b;
                const BallCollisionQuat3D qa = orientations[variant];
                const BallCollisionQuat3D qb = orientations[(variant + 1) % AUDIT_TRANSFORM_COUNT];
                if (!audit_shape(fixtures, kind_a,
                        ball_collision_vec3(0.0, 0.0, 0.0), qa, &a) ||
                    !audit_shape(fixtures, kind_b, overlap_offset, qb, &b) ||
                    !audit_shape(fixtures, kind_b,
                        ball_collision_vec3(4.0, -1.5, 0.75), qb, &separated_b)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_FIXTURE,
                        case_index);
                    ++case_index;
                    continue;
                }

                BallGjkResult3D separated_gjk;
                BallConvexPenetrationResult3D separated_penetration;
                ++summary->classification_cases;
                ++summary->gjk_queries;
                ++summary->penetration_queries;
                if (!ball_gjk_intersect_3d(&a, &separated_b, 64, &separated_gjk) ||
                    separated_gjk.kind != BALL_GJK_INTERSECTION_3D_SEPARATED ||
                    !ball_convex_penetration_3d(&a, &separated_b, 128,
                        &separated_penetration) ||
                    separated_penetration.kind !=
                        BALL_CONVEX_PENETRATION_3D_SEPARATED) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_GJK,
                        case_index);
                } else {
                    ++summary->separated_cases;
                }

                BallConvexPenetrationResult3D penetration;
                BallConvexSupportManifold3D manifold;
                ++summary->classification_cases;
                if (query_overlap(summary, &a, &b, &penetration, &manifold,
                        case_index)) {
                    ++summary->overlap_cases;
                    BallConvexPenetrationResult3D swapped;
                    BallConvexSupportManifold3D swapped_manifold;
                    ++summary->swap_checks;
                    if (!query_overlap(summary, &b, &a, &swapped,
                            &swapped_manifold, case_index)) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_SWAP_PARITY,
                            case_index);
                    } else {
                        const double depth_error = fabs(
                            penetration.penetration_depth_m -
                            swapped.penetration_depth_m);
                        const double normal_error = fabs(1.0 +
                            ball_collision_geometry_vec3_dot(
                                penetration.normal_from_a_to_b,
                                swapped.normal_from_a_to_b));
                        update_max(&summary->maximum_depth_parity_error_m,
                            depth_error);
                        update_max(&summary->maximum_normal_parity_error,
                            normal_error);
                        if (depth_error > AUDIT_PARITY_EPSILON ||
                            normal_error > AUDIT_PARITY_EPSILON)
                            record_failure(summary,
                                BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_SWAP_PARITY,
                                case_index);
                    }

                    BallGjkShape3D translated_a = a;
                    BallGjkShape3D translated_b = b;
                    translated_a.position_m = vec_add(a.position_m, translation);
                    translated_b.position_m = vec_add(b.position_m, translation);
                    BallConvexPenetrationResult3D translated_penetration;
                    BallConvexSupportManifold3D translated_manifold;
                    ++summary->translation_checks;
                    if (!query_overlap(summary, &translated_a, &translated_b,
                            &translated_penetration, &translated_manifold,
                            case_index)) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_TRANSLATION_PARITY,
                            case_index);
                    } else {
                        const double depth_error = fabs(
                            penetration.penetration_depth_m -
                            translated_penetration.penetration_depth_m);
                        const double normal_error = fabs(1.0 -
                            ball_collision_geometry_vec3_dot(
                                penetration.normal_from_a_to_b,
                                translated_penetration.normal_from_a_to_b));
                        const double point_error = vec_length(vec_sub(
                            manifold_centroid(&translated_manifold),
                            vec_add(manifold_centroid(&manifold), translation)));
                        update_max(&summary->maximum_depth_parity_error_m,
                            depth_error);
                        update_max(&summary->maximum_normal_parity_error,
                            normal_error);
                        update_max(&summary->maximum_translation_point_error_m,
                            point_error);
                        if (depth_error > AUDIT_PARITY_EPSILON ||
                            normal_error > AUDIT_PARITY_EPSILON ||
                            point_error > AUDIT_PARITY_EPSILON)
                            record_failure(summary,
                                BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_TRANSLATION_PARITY,
                                case_index);
                    }
                }
                ++case_index;
            }
        }
    }

    BallGjkShape3D sphere_a = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(0.0, 0.0, 0.0), 0.5);
    BallGjkShape3D sphere_b = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(1.0, 0.0, 0.0), 0.5);
    BallGjkShape3D box_a = ball_gjk_shape_3d_box(
        ball_collision_vec3(0.0, 0.0, 0.0), ball_collision_quat3d_identity(),
        ball_collision_vec3(0.5, 0.5, 0.5));
    BallGjkShape3D box_b = ball_gjk_shape_3d_box(
        ball_collision_vec3(1.0, 0.0, 0.0), ball_collision_quat3d_identity(),
        ball_collision_vec3(0.5, 0.5, 0.5));
    const BallGjkShape3D touching_a[2] = {sphere_a, box_a};
    const BallGjkShape3D touching_b[2] = {sphere_b, box_b};
    for (int i = 0; i < 2; ++i) {
        BallGjkResult3D gjk;
        BallConvexPenetrationResult3D penetration;
        ++summary->classification_cases;
        ++summary->gjk_queries;
        ++summary->penetration_queries;
        if (!ball_gjk_intersect_3d(&touching_a[i], &touching_b[i], 64, &gjk) ||
            gjk.kind != BALL_GJK_INTERSECTION_3D_TOUCHING ||
            !ball_convex_penetration_3d(&touching_a[i], &touching_b[i], 128,
                &penetration) ||
            penetration.kind != BALL_CONVEX_PENETRATION_3D_TOUCHING) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_GJK,
                case_index + i);
        } else {
            ++summary->touching_cases;
        }
    }
}

static bool init_audit_body(const AuditFixtures* fixtures, int kind, int id,
    BallCollisionVec3 position, BallCollisionVec3 velocity,
    BallCollisionQuat3D orientation, AuditBody* out) {
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.0, 0.0);
    AuditBody result = {0};
    if (kind == 0) {
        if (!ball_rigid_body_init_dynamic_3d(&result.body, id,
                ball_collision_shape_3d_sphere(0.5), position, velocity, 1.0,
                material)) return false;
    } else if (kind == 1) {
        if (!ball_rigid_body_init_dynamic_3d(&result.body, id,
                ball_collision_shape_3d_box(
                    ball_collision_vec3(0.5, 0.4, 0.45)),
                position, velocity, 1.0, material)) return false;
    } else {
        BallRigid3DConvexBody convex;
        const BallCollisionConvexHull3D* hull = kind == 2
            ? &fixtures->wedge : &fixtures->beveled;
        if (!ball_rigid3d_convex_body_init_dynamic(&convex, id, hull, position,
                velocity, 1.0, material)) return false;
        result.body = convex.body;
        result.hull = hull;
    }
    result.body.orientation = orientation;
    if (!ball_rigid_body_validate_3d(&result.body)) return false;
    *out = result;
    return true;
}

static double body_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 local_angular = quat_rotate(
        quat_conjugate(body->orientation), body->angular_velocity_radps);
    const double linear = 0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps, body->velocity_mps);
    const double angular = 0.5 *
        (body->inertia_kg_m2.x * local_angular.x * local_angular.x +
         body->inertia_kg_m2.y * local_angular.y * local_angular.y +
         body->inertia_kg_m2.z * local_angular.z * local_angular.z);
    return linear + angular;
}

static double body_state_error(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double error = vec_length(vec_sub(a->position_m, b->position_m));
    update_max(&error, vec_length(vec_sub(a->velocity_mps, b->velocity_mps)));
    update_max(&error, vec_length(vec_sub(a->angular_velocity_radps,
        b->angular_velocity_radps)));
    return error;
}

static bool body_finite_and_valid(const BallRigidBody3D* body) {
    return ball_rigid_body_validate_3d(body) && finite_vec(body->position_m) &&
        finite_vec(body->velocity_mps) && finite_vec(body->angular_velocity_radps);
}

static void audit_impact_matrix(const AuditFixtures* fixtures,
    BallRigid3DConvexFoundationAuditSummary* summary) {
    int case_index = 0;
    for (int kind_a = 0; kind_a < AUDIT_SHAPE_COUNT; ++kind_a) {
        for (int kind_b = kind_a; kind_b < AUDIT_SHAPE_COUNT; ++kind_b) {
            for (int variant = 0; variant < 2; ++variant) {
                const BallCollisionQuat3D qa = variant == 0
                    ? ball_collision_quat3d_identity()
                    : quat_axis_angle(ball_collision_vec3(0.2, 0.9, 0.3), 0.31);
                const BallCollisionQuat3D qb = variant == 0
                    ? ball_collision_quat3d_identity()
                    : quat_axis_angle(ball_collision_vec3(-0.4, 0.3, 0.8), -0.43);
                AuditBody a;
                AuditBody b;
                if (!init_audit_body(fixtures, kind_a, 2001,
                        ball_collision_vec3(-0.43, -0.06, 0.04),
                        ball_collision_vec3(1.0, 0.0, 0.0), qa, &a) ||
                    !init_audit_body(fixtures, kind_b, 2002,
                        ball_collision_vec3(0.43, 0.06, -0.04),
                        ball_collision_vec3(-1.0, 0.0, 0.0), qb, &b)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_FIXTURE,
                        case_index);
                    ++case_index;
                    continue;
                }
                AuditBody reverse_a = a;
                AuditBody reverse_b = b;
                BallRigid3DConvexConstraintWorld world;
                BallRigid3DConvexConstraintWorld reverse_world;
                ball_rigid3d_convex_constraint_world_init(&world);
                ball_rigid3d_convex_constraint_world_init(&reverse_world);
                if (!ball_rigid3d_convex_constraint_world_add_body(
                        &world, &a.body, a.hull) ||
                    !ball_rigid3d_convex_constraint_world_add_body(
                        &world, &b.body, b.hull) ||
                    !ball_rigid3d_convex_constraint_world_add_body(
                        &reverse_world, &reverse_b.body, reverse_b.hull) ||
                    !ball_rigid3d_convex_constraint_world_add_body(
                        &reverse_world, &reverse_a.body, reverse_a.hull)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_WORLD,
                        case_index);
                    ++case_index;
                    continue;
                }
                BallRigid3DConvexWorldConfig config =
                    ball_rigid3d_convex_constraint_world_default_config();
                config.combine_body_materials = false;
                config.pair_solver.restitution = 0.0;
                config.pair_solver.enable_friction = false;
                const BallCollisionVec3 momentum_before = vec_add(
                    vec_scale(a.body.velocity_mps, a.body.mass_kg),
                    vec_scale(b.body.velocity_mps, b.body.mass_kg));
                const double energy_before = body_energy(&a.body) + body_energy(&b.body);
                BallRigid3DConvexWorldResult result;
                BallRigid3DConvexWorldResult reverse_result;
                ++summary->impact_cases;
                if (!ball_rigid3d_convex_constraint_world_step(&world, 0, &config,
                        &result) ||
                    !ball_rigid3d_convex_constraint_world_step(&reverse_world, 0,
                        &config, &reverse_result) ||
                    result.constraints_solved != 1 || result.response_constraints != 1 ||
                    reverse_result.constraints_solved != 1 ||
                    reverse_result.response_constraints != 1) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_WORLD,
                        case_index);
                    ++case_index;
                    continue;
                }
                ++summary->impact_responses;
                summary->finite_state_checks += 4;
                if (!body_finite_and_valid(&a.body) || !body_finite_and_valid(&b.body) ||
                    !body_finite_and_valid(&reverse_a.body) ||
                    !body_finite_and_valid(&reverse_b.body))
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_BODY_STATE,
                        case_index);
                if (vec_length(a.body.angular_velocity_radps) > 1.0e-8 ||
                    vec_length(b.body.angular_velocity_radps) > 1.0e-8)
                    ++summary->angular_response_cases;

                const BallCollisionVec3 momentum_after = vec_add(
                    vec_scale(a.body.velocity_mps, a.body.mass_kg),
                    vec_scale(b.body.velocity_mps, b.body.mass_kg));
                const double momentum_drift = vec_length(vec_sub(
                    momentum_after, momentum_before));
                ++summary->momentum_checks;
                update_max(&summary->maximum_momentum_drift_kg_mps,
                    momentum_drift);
                if (momentum_drift > AUDIT_PARITY_EPSILON)
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MOMENTUM,
                        case_index);

                const double energy_after = body_energy(&a.body) + body_energy(&b.body);
                const double energy_ratio = energy_before > 0.0
                    ? energy_after / energy_before : 0.0;
                ++summary->energy_checks;
                update_max(&summary->maximum_energy_ratio, energy_ratio);
                if (!isfinite(energy_ratio) || energy_ratio > 1.0 + AUDIT_PARITY_EPSILON)
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ENERGY,
                        case_index);

                const double order_error = fmax(body_state_error(&a.body,
                    &reverse_a.body), body_state_error(&b.body, &reverse_b.body));
                ++summary->order_parity_checks;
                update_max(&summary->maximum_order_state_error, order_error);
                if (order_error > AUDIT_PARITY_EPSILON)
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ORDER_PARITY,
                        case_index);
                ++case_index;
            }
        }
    }
}

static void diagnostic_match(BallRigid3DConvexFoundationAuditSummary* summary,
    bool matches, int case_index) {
    ++summary->diagnostic_injections;
    if (matches) ++summary->diagnostic_matches;
    else record_failure(summary,
        BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_DIAGNOSTIC, case_index);
}

static BallRigidBody3D audit_box_body(int id, double x) {
    BallRigidBody3D body = {0};
    (void)ball_rigid_body_init_dynamic_3d(&body, id,
        ball_collision_shape_3d_box(ball_collision_vec3(0.5, 0.5, 0.5)),
        ball_collision_vec3(x, 0.0, 0.0), ball_collision_vec3(0.0, 0.0, 0.0),
        1.0, ball_rigid_body_material_3d(0.0, 0.0));
    return body;
}

static void audit_diagnostics(BallRigid3DConvexFoundationAuditSummary* summary) {
    BallGjkResult3D gjk;
    BallGjkShape3D invalid = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(0.0, 0.0, 0.0), NAN);
    BallGjkShape3D valid = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(0.0, 0.0, 0.0), 0.5);
    diagnostic_match(summary,
        !ball_gjk_intersect_3d(&invalid, &valid, 32, &gjk), 0);

    BallCollisionConvexHull3D invalid_hull;
    const bool invalid_hull_ready =
        ball_collision_convex_hull_3d_wedge_fixture(&invalid_hull);
    invalid_hull.local_centroid_m.x += 0.25;
    diagnostic_match(summary, invalid_hull_ready &&
        !ball_collision_convex_hull_3d_validate(&invalid_hull), 1);

    BallRigidBody3D invalid_body = audit_box_body(3000, 0.0);
    invalid_body.velocity_mps.y = NAN;
    diagnostic_match(summary,
        ball_rigid_body_validation_failure_3d(&invalid_body) ==
            BALL_RIGID_BODY_3D_VALIDATION_VELOCITY &&
        strcmp(ball_rigid_body_validation_failure_name_3d(
            BALL_RIGID_BODY_3D_VALIDATION_VELOCITY), "velocity") == 0, 2);

    BallRigidBody3D a = audit_box_body(3001, -0.1);
    BallRigidBody3D duplicate = a;
    BallRigid3DConvexConstraintWorld duplicate_world;
    ball_rigid3d_convex_constraint_world_init(&duplicate_world);
    diagnostic_match(summary,
        ball_rigid3d_convex_constraint_world_add_body(&duplicate_world, &a, NULL) &&
        !ball_rigid3d_convex_constraint_world_add_body(
            &duplicate_world, &duplicate, NULL), 3);

    BallRigidBody3D capacity_bodies[3] = {
        audit_box_body(3101, -0.1), audit_box_body(3102, 0.0),
        audit_box_body(3103, 0.1)};
    BallRigid3DConvexConstraintWorld capacity_world;
    ball_rigid3d_convex_constraint_world_init(&capacity_world);
    bool added = true;
    for (int i = 0; i < 3; ++i)
        added = added && ball_rigid3d_convex_constraint_world_add_body(
            &capacity_world, &capacity_bodies[i], NULL);
    BallRigid3DConvexWorldConfig capacity_config =
        ball_rigid3d_convex_constraint_world_default_config();
    capacity_config.broadphase_pair_capacity = 1;
    diagnostic_match(summary, added &&
        !ball_rigid3d_convex_constraint_world_prepare(&capacity_world, 0,
            &capacity_config) &&
        capacity_world.last_result.failure_kind ==
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY &&
        capacity_world.last_result.capacity_exceeded &&
        !capacity_world.contact_cache.frame_initialized &&
        capacity_world.constraint_count == 0, 4);

    BallRigidBody3D frame_a = audit_box_body(3201, -0.45);
    BallRigidBody3D frame_b = audit_box_body(3202, 0.45);
    BallRigid3DConvexConstraintWorld frame_world;
    ball_rigid3d_convex_constraint_world_init(&frame_world);
    BallRigid3DConvexWorldConfig config =
        ball_rigid3d_convex_constraint_world_default_config();
    BallRigid3DConvexWorldResult result;
    const bool frame_setup =
        ball_rigid3d_convex_constraint_world_add_body(&frame_world, &frame_a, NULL) &&
        ball_rigid3d_convex_constraint_world_add_body(&frame_world, &frame_b, NULL) &&
        ball_rigid3d_convex_constraint_world_step(&frame_world, 0, &config, &result);
    diagnostic_match(summary, frame_setup &&
        !ball_rigid3d_convex_constraint_world_prepare(&frame_world, 0, &config) &&
        frame_world.last_result.failure_kind ==
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_FRAME_ORDER, 5);

    BallRigid3DConvexWorldConfig invalid_config = config;
    invalid_config.pair_solver.velocity_iterations = config.solve_passes - 1;
    BallRigid3DConvexConstraintWorld invalid_config_world;
    ball_rigid3d_convex_constraint_world_init(&invalid_config_world);
    BallRigidBody3D config_a = audit_box_body(3301, -0.45);
    BallRigidBody3D config_b = audit_box_body(3302, 0.45);
    const bool invalid_setup =
        ball_rigid3d_convex_constraint_world_add_body(
            &invalid_config_world, &config_a, NULL) &&
        ball_rigid3d_convex_constraint_world_add_body(
            &invalid_config_world, &config_b, NULL);
    diagnostic_match(summary, invalid_setup &&
        !ball_rigid3d_convex_constraint_world_prepare(&invalid_config_world, 0,
            &invalid_config) &&
        invalid_config_world.last_result.failure_kind ==
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_CONFIG, 6);
}

const char* ball_rigid3d_convex_foundation_audit_failure_stage_name(
    BallRigid3DConvexFoundationAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_GJK: return "gjk";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MANIFOLD: return "manifold";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_SWAP_PARITY: return "swap_parity";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_TRANSLATION_PARITY: return "translation_parity";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_WORLD: return "world";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_BODY_STATE: return "body_state";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MOMENTUM: return "momentum";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ENERGY: return "energy";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ORDER_PARITY: return "order_parity";
        case BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_DIAGNOSTIC: return "diagnostic";
    }
    return "unknown";
}

bool ball_rigid3d_convex_foundation_audit_summary_validate(
    const BallRigid3DConvexFoundationAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        summary->shape_families == AUDIT_SHAPE_COUNT &&
        summary->pair_families == AUDIT_PAIR_COUNT &&
        summary->transform_variants == AUDIT_TRANSFORM_COUNT &&
        summary->classification_cases >= 0 && summary->classification_cases <= 62 &&
        (summary->classification_cases == 62 ||
            (summary->failures > 0 && summary->first_failure_stage ==
                BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PROFILE)) &&
        summary->separated_cases >= 0 &&
        summary->touching_cases >= 0 && summary->overlap_cases >= 0 &&
        summary->gjk_queries >= 0 && summary->penetration_queries >= 0 &&
        summary->manifold_queries >= 0 && summary->impact_cases >= 0 &&
        summary->diagnostic_matches <= summary->diagnostic_injections &&
        summary->failures >= 0 && summary->first_failure_case >= -1 &&
        isfinite(summary->maximum_depth_parity_error_m) &&
        isfinite(summary->maximum_normal_parity_error) &&
        isfinite(summary->maximum_translation_point_error_m) &&
        isfinite(summary->maximum_order_state_error) &&
        isfinite(summary->maximum_momentum_drift_kg_mps) &&
        isfinite(summary->maximum_energy_ratio) &&
        ((summary->failures == 0 && summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_NONE &&
            summary->first_failure_case == -1) ||
         (summary->failures > 0 && summary->first_failure_stage !=
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_NONE));
}

bool ball_rigid3d_convex_foundation_audit_run(const char* profile_name,
    BallRigid3DConvexFoundationAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    const char* selected = profile_name != NULL ? profile_name
        : "convex_foundation_readiness_v1";
    BallRigid3DConvexFoundationAuditSummary summary = {
        .profile_name = selected,
        .shape_families = AUDIT_SHAPE_COUNT,
        .pair_families = AUDIT_PAIR_COUNT,
        .transform_variants = AUDIT_TRANSFORM_COUNT,
        .first_failure_case = -1,
    };
    if (strcmp(selected, "convex_foundation_readiness_v1") != 0) {
        record_failure(&summary,
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PROFILE, 0);
        *out_summary = summary;
        return ball_rigid3d_convex_foundation_audit_summary_validate(out_summary);
    }
    AuditFixtures fixtures;
    if (!ball_collision_convex_hull_3d_wedge_fixture(&fixtures.wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&fixtures.beveled)) {
        record_failure(&summary,
            BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_FIXTURE, 0);
        *out_summary = summary;
        return ball_rigid3d_convex_foundation_audit_summary_validate(out_summary);
    }
    audit_classification_matrix(&fixtures, &summary);
    audit_impact_matrix(&fixtures, &summary);
    audit_diagnostics(&summary);
    *out_summary = summary;
    return ball_rigid3d_convex_foundation_audit_summary_validate(out_summary);
}

bool ball_rigid3d_convex_foundation_audit_summary_write(
    const BallRigid3DConvexFoundationAuditSummary* summary, char* buffer,
    size_t buffer_size) {
    if (!ball_rigid3d_convex_foundation_audit_summary_validate(summary) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_foundation_audit profile=%s shapes=%d pairs=%d transforms=%d classification=%d separated=%d touching=%d overlap=%d gjk=%d penetration=%d manifolds=%d swap=%d translation=%d impacts=%d responses=%d angular=%d order=%d finite=%d energy=%d momentum=%d diagnostics=%d diagnostic_matches=%d failures=%d first_stage=%s first_case=%d max_depth_error=%.12fm max_normal_error=%.12f max_translation_error=%.12fm max_order_error=%.12f max_momentum_drift=%.12fkg_mps max_energy_ratio=%.12f\n",
        summary->profile_name, summary->shape_families, summary->pair_families,
        summary->transform_variants, summary->classification_cases,
        summary->separated_cases, summary->touching_cases, summary->overlap_cases,
        summary->gjk_queries, summary->penetration_queries,
        summary->manifold_queries, summary->swap_checks,
        summary->translation_checks, summary->impact_cases,
        summary->impact_responses, summary->angular_response_cases,
        summary->order_parity_checks, summary->finite_state_checks,
        summary->energy_checks, summary->momentum_checks,
        summary->diagnostic_injections, summary->diagnostic_matches,
        summary->failures,
        ball_rigid3d_convex_foundation_audit_failure_stage_name(
            summary->first_failure_stage),
        summary->first_failure_case, summary->maximum_depth_parity_error_m,
        summary->maximum_normal_parity_error,
        summary->maximum_translation_point_error_m,
        summary->maximum_order_state_error,
        summary->maximum_momentum_drift_kg_mps,
        summary->maximum_energy_ratio);
    return written >= 0 && (size_t)written < buffer_size;
}
