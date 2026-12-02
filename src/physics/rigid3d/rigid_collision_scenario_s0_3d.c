#include "physics/rigid3d/rigid_collision_scenario_s0_3d.h"

#include <math.h>
#include <stdio.h>

#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"

typedef struct S0Query {
    BallConvexPenetrationKind3D kind;
    double depth_m;
    size_t child_a;
    size_t child_b;
} S0Query;

static bool classify(const BallRigid3DCompoundBody* a,
                     const BallRigid3DCompoundBody* b,
                     S0Query* output) {
    if (!a || !b || !output) return false;
    S0Query result = {.kind = BALL_CONVEX_PENETRATION_3D_SEPARATED};
    for (size_t i = 0; i < a->compound->child_count; ++i) {
        BallGjkShape3D shape_a;
        if (!ball_rigid3d_compound_body_child_shape(a, i, &shape_a)) return false;
        for (size_t j = 0; j < b->compound->child_count; ++j) {
            BallGjkShape3D shape_b;
            BallConvexPenetrationResult3D penetration;
            if (!ball_rigid3d_compound_body_child_shape(b, j, &shape_b) ||
                !ball_convex_penetration_3d(&shape_a, &shape_b, 0, &penetration))
                return false;
            if (penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT ||
                penetration.kind == BALL_CONVEX_PENETRATION_3D_INVALID)
                return false;
            if (penetration.kind > result.kind ||
                (penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP &&
                 penetration.penetration_depth_m > result.depth_m)) {
                result.kind = penetration.kind;
                result.depth_m = penetration.penetration_depth_m;
                result.child_a = i;
                result.child_b = j;
            }
        }
    }
    *output = result;
    return true;
}

static double axis_value(BallCollisionVec3 value, int axis) {
    return axis == 0 ? value.x : axis == 1 ? value.y : value.z;
}

static BallCollisionVec3 axis_vector(int axis, double value) {
    BallCollisionVec3 result = {0};
    if (axis == 0) result.x = value;
    else if (axis == 1) result.y = value;
    else result.z = value;
    return result;
}

static bool same_query(const S0Query* a, const S0Query* b, double tolerance) {
    return a->kind == b->kind && fabs(a->depth_m - b->depth_m) <= tolerance;
}

bool ball_rigid_collision_scenario_s0_run_3d(
    const BallRigidCollisionScenarioDescriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS0Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS0Result3D result = {0};
    result.descriptor = *descriptor;
    result.acceptance.required_checks =
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SWAP_INVARIANCE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_TRANSLATION_INVARIANCE;
    if (!ball_rigid_collision_scenario_descriptor_3d_validate(descriptor) ||
        descriptor->kind != BALL_RIGID_COLLISION_SCENARIO_3D_S0_FIXED_QUERY ||
        descriptor->fixture_id != set->fixture->id) {
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
    if (!ball_rigid_collision_scenario_representation_set_3d_validate(
            set, descriptor->required_representation_capabilities)) {
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST;
    const BallCollisionRepresentationView3D* view =
        ball_collision_representation_set_3d_view(set, descriptor->representation_role);
    if (!view || !view->compound) return false;
    const double extent = axis_value(view->compound->local_aabb.max_m,
                                     descriptor->placement_axis) -
                          axis_value(view->compound->local_aabb.min_m,
                                     descriptor->placement_axis);
    if (!(extent > 0.0) || !isfinite(extent)) return false;
    result.characteristic_length_m = extent;
    const double center_distance = extent * (1.0 + descriptor->surface_offset_relative);
    BallCollisionVec3 position_a = {0};
    BallCollisionVec3 position_b = axis_vector(descriptor->placement_axis, center_distance);
    BallRigid3DCompoundBody body_a, body_b;
    const BallCollisionQuat3D identity = {1.0, 0.0, 0.0, 0.0};
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.0, 0.5);
    if (!ball_rigid3d_compound_body_init_static(&body_a, 3900, view->compound,
                                                position_a, identity, material) ||
        !ball_rigid3d_compound_body_init_static(&body_b, 3901, view->compound,
                                                position_b, identity, material))
        return false;
    result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    BallRigidCollisionScenarioEvent3D initial = {
        .tick = 0,
        .kind = BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
        .query_kind = BALL_CONVEX_PENETRATION_3D_INVALID
    };
    if (!ball_rigid_collision_scenario_trace_3d_append(&result.trace, &initial)) return false;
    S0Query baseline, swapped, translated;
    if (!classify(&body_a, &body_b, &baseline) ||
        !classify(&body_b, &body_a, &swapped)) return false;
    body_a.body.position_m = ball_collision_geometry_vec3_add(
        body_a.body.position_m, descriptor->common_translation_m);
    body_b.body.position_m = ball_collision_geometry_vec3_add(
        body_b.body.position_m, descriptor->common_translation_m);
    if (!classify(&body_a, &body_b, &translated)) return false;
    result.observed_query_kind = baseline.kind;
    result.observed_penetration_depth_m = baseline.depth_m;
    BallRigidCollisionScenarioEvent3D query = {
        .tick = 0,
        .kind = BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_QUERY_CLASSIFIED,
        .query_kind = baseline.kind,
        .penetration_depth_m = baseline.depth_m
    };
    const char* role_token = descriptor->representation_role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "reference_region" : "compiler_child";
    snprintf(query.child_a_id, sizeof(query.child_a_id), "%s_%s_%02zu",
             set->fixture->asset_id, role_token, baseline.child_a);
    snprintf(query.child_b_id, sizeof(query.child_b_id), "%s_%s_%02zu",
             set->fixture->asset_id, role_token, baseline.child_b);
    if (!ball_rigid_collision_scenario_trace_3d_append(&result.trace, &query) ||
        !ball_rigid_collision_scenario_trace_3d_validate(&result.trace)) return false;
    if (baseline.kind == descriptor->expected_query_kind)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    const double relative_depth = baseline.depth_m / extent;
    if (relative_depth + 1e-10 >= descriptor->minimum_overlap_depth_relative &&
        relative_depth <= descriptor->maximum_overlap_depth_relative + 1e-10)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    const double tolerance = fmax(1e-10, extent * 1e-8);
    if (same_query(&baseline, &swapped, tolerance))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SWAP_INVARIANCE;
    if (same_query(&baseline, &translated, tolerance))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_TRANSLATION_INVARIANCE;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    *output = result;
    return true;
}
