#include "physics/rigid2d/rigid_contact_behavior_diagnostics_2d.h"

#include <math.h>
#include <string.h>

#include "physics/rigid2d/rigid_contact_world_2d.h"

static BallRigidContactBehaviorDiagnosticCase2D* ball_rigid_contact_behavior_append_case(
    BallRigidContactBehaviorDiagnostics2D* diagnostics,
    const char* name,
    const char* issue,
    const char* next_action) {
    if (diagnostics == NULL ||
        diagnostics->case_count < 0 ||
        diagnostics->case_count >= BALL_RIGID_CONTACT_BEHAVIOR_DIAGNOSTIC_MAX_CASES_2D) {
        return NULL;
    }

    BallRigidContactBehaviorDiagnosticCase2D* result = &diagnostics->cases[diagnostics->case_count];
    memset(result, 0, sizeof(*result));
    result->name = name;
    result->issue = issue;
    result->next_action = next_action;
    ++diagnostics->case_count;
    return result;
}

static const BallRigidContactVelocityPointSummary2D* ball_rigid_contact_behavior_find_point(
    const BallRigidContactVelocitySolveSummary2D* velocity_summary,
    int body_a_id,
    int body_b_id) {
    if (velocity_summary == NULL) {
        return NULL;
    }
    for (int i = 0; i < velocity_summary->point_count; ++i) {
        const BallRigidContactVelocityPointSummary2D* point = &velocity_summary->points[i];
        if (point->body_a_id == body_a_id && point->body_b_id == body_b_id) {
            return point;
        }
    }
    return NULL;
}

static const BallRigidContactVelocityPointSummary2D* ball_rigid_contact_behavior_find_max_normal_point(
    const BallRigidContactVelocitySolveSummary2D* velocity_summary,
    int body_a_id,
    int body_b_id) {
    const BallRigidContactVelocityPointSummary2D* best_point = NULL;
    if (velocity_summary == NULL) {
        return NULL;
    }
    for (int i = 0; i < velocity_summary->point_count; ++i) {
        const BallRigidContactVelocityPointSummary2D* point = &velocity_summary->points[i];
        if (point->body_a_id == body_a_id && point->body_b_id == body_b_id) {
            if (best_point == NULL ||
                point->applied_normal_impulse > best_point->applied_normal_impulse) {
                best_point = point;
            }
        }
    }
    return best_point;
}

static const BallRigidContactSleepBodySummary2D* ball_rigid_contact_behavior_find_sleep_body(
    const struct BallRigidContactSleepClassificationSummary2D* sleep_summary,
    int body_id) {
    if (sleep_summary == NULL) {
        return NULL;
    }
    for (int i = 0; i < sleep_summary->tracked_bodies; ++i) {
        const BallRigidContactSleepBodySummary2D* body = &sleep_summary->bodies[i];
        if (body->body_id == body_id) {
            return body;
        }
    }
    return NULL;
}

static int ball_rigid_contact_behavior_contact_points(
    const struct BallRigidContactWorldCollectionSummary2D* collection,
    int body_a_id,
    int body_b_id) {
    if (collection == NULL) {
        return 0;
    }
    for (int i = 0; i < collection->contact_count; ++i) {
        const BallContactManifold2D* manifold = &collection->contacts[i].manifold;
        if (manifold->body_a_id == body_a_id && manifold->body_b_id == body_b_id) {
            return manifold->contact_point_count;
        }
    }
    return 0;
}

static int ball_rigid_contact_behavior_proxy_contact(
    const struct BallRigidContactWorldCollectionSummary2D* collection,
    int body_a_id,
    int body_b_id) {
    if (collection == NULL) {
        return 0;
    }
    for (int i = 0; i < collection->contact_count; ++i) {
        const BallRigidContactWorldContact2D* contact = &collection->contacts[i];
        const BallContactManifold2D* manifold = &contact->manifold;
        if (manifold->body_a_id == body_a_id && manifold->body_b_id == body_b_id) {
            return contact->source_detail != NULL &&
                strcmp(contact->source_detail, "proxy_aabb") == 0;
        }
    }
    return 0;
}

static void ball_rigid_contact_behavior_fill_velocity_case(
    BallRigidContactBehaviorDiagnosticCase2D* behavior_case,
    const BallRigidContactVelocityPointSummary2D* point,
    double friction_coefficient) {
    if (behavior_case == NULL || point == NULL) {
        return;
    }

    behavior_case->body_a_id = point->body_a_id;
    behavior_case->body_b_id = point->body_b_id;
    behavior_case->normal_speed_before_mps = point->normal_speed_before_mps;
    behavior_case->normal_speed_after_mps = point->normal_speed_after_mps;
    behavior_case->restitution_bias_mps = point->velocity_bias;
    behavior_case->restitution_suppressed = point->restitution_suppressed;
    behavior_case->applied_normal_impulse_kg_mps = point->applied_normal_impulse;
    behavior_case->tangent_speed_before_mps = point->tangent_speed_before_mps;
    behavior_case->tangent_speed_after_mps = point->tangent_speed_after_mps;
    behavior_case->applied_tangent_impulse_kg_mps = point->applied_tangent_impulse;
    behavior_case->coulomb_limit_kg_mps = friction_coefficient * point->applied_normal_impulse;
    behavior_case->restitution_bias_missing =
        point->normal_speed_before_mps < -0.500 &&
        fabs(point->velocity_bias) <= 0.000000001 &&
        fabs(point->normal_speed_after_mps) <= 0.010;
    behavior_case->friction_clamped =
        point->applied_normal_impulse > 0.0 &&
        fabs(point->applied_tangent_impulse) >= behavior_case->coulomb_limit_kg_mps - 0.000000001;
}

bool ball_rigid_contact_behavior_diagnostics_init(
    const struct BallRigidContactWorldCollectionSummary2D* collection,
    const BallRigidContactVelocitySolveSummary2D* velocity_summary,
    const BallRigidContactPositionCorrectionSummary2D* position_summary,
    const struct BallRigidContactSleepClassificationSummary2D* sleep_summary,
    BallRigidContactBehaviorDiagnostics2D* out_diagnostics) {
    if (collection == NULL ||
        velocity_summary == NULL ||
        position_summary == NULL ||
        sleep_summary == NULL ||
        out_diagnostics == NULL) {
        return false;
    }

    memset(out_diagnostics, 0, sizeof(*out_diagnostics));
    out_diagnostics->two_point_support_cases = collection->two_point_manifold_count;
    out_diagnostics->one_point_awake_cases = sleep_summary->awake_one_point_support_bodies;
    out_diagnostics->linear_only_position_correction = position_summary->corrected_contacts > 0 ? 1 : 0;
    out_diagnostics->angular_position_correction_missing =
        out_diagnostics->linear_only_position_correction && position_summary->angular_position_edits == 0;
    out_diagnostics->sleep_hides_solver_errors = sleep_summary->asleep_mutations != 0 ? 1 : 0;
    out_diagnostics->low_speed_restitution_suppressed_points =
        velocity_summary->restitution_suppressed_points;

    out_diagnostics->proxy_contact_cases = collection->proxy_aabb_contact_count;
    for (int i = 0; i < velocity_summary->point_count; ++i) {
        const BallRigidContactVelocityPointSummary2D* point = &velocity_summary->points[i];
        const int restitution_missing =
            point->normal_speed_before_mps < -0.500 &&
            fabs(point->velocity_bias) <= 0.000000001 &&
            fabs(point->normal_speed_after_mps) <= 0.010;
        if (restitution_missing) {
            ++out_diagnostics->restitution_bias_missing_points;
        }
        if (point->applied_normal_impulse > 0.0 &&
            fabs(point->applied_tangent_impulse) >=
                velocity_summary->friction_coefficient * point->applied_normal_impulse - 0.000000001) {
            ++out_diagnostics->friction_clamp_cases;
        }
    }

    const BallRigidContactVelocityPointSummary2D* floor_point =
        ball_rigid_contact_behavior_find_point(velocity_summary, 4101, 9002);
    const int floor_bias_active = floor_point != NULL && floor_point->velocity_bias > 0.0;
    BallRigidContactBehaviorDiagnosticCase2D* floor_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "box_drop_floor_bounce_v1",
        floor_bias_active ? "floor_impact_restitution_bias_active" : "floor_impact_solved_to_zero_normal_speed",
        floor_bias_active
            ? "P27-S14 use shape/contact fidelity diagnostics for settling"
            : "P27-S13 add restitution velocity bias with low-speed suppression");
    ball_rigid_contact_behavior_fill_velocity_case(floor_case, floor_point, velocity_summary->friction_coefficient);
    if (floor_case != NULL) {
        floor_case->contact_points = ball_rigid_contact_behavior_contact_points(collection, 4101, 9002);
        floor_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4101, 9002);
        if (floor_case->restitution_bias_missing) {
            out_diagnostics->floor_impact_no_bounce = 1;
        }
    }

    const BallRigidContactVelocityPointSummary2D* side_point =
        ball_rigid_contact_behavior_find_max_normal_point(velocity_summary, 4501, 4502);
    BallRigidContactBehaviorDiagnosticCase2D* side_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "side_contact_non_stick_v1",
        "side_contact_friction_hits_coulomb_limit",
        "P27-S12/P27-S13 keep readback separating friction clamp from fake glue");
    ball_rigid_contact_behavior_fill_velocity_case(side_case, side_point, velocity_summary->friction_coefficient);
    if (side_case != NULL) {
        side_case->contact_points = ball_rigid_contact_behavior_contact_points(collection, 4501, 4502);
        side_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4501, 4502);
    }

    const BallRigidContactSleepBodySummary2D* shifted_sleep =
        ball_rigid_contact_behavior_find_sleep_body(sleep_summary, 4302);
    BallRigidContactBehaviorDiagnosticCase2D* shifted_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "tilted_box_floor_settle_v1",
        shifted_sleep != NULL && shifted_sleep->support_geometry_valid
            ? "two_point_support_valid_but_awake_motion"
            : "two_point_support_geometry_invalid_or_unsettled",
        shifted_sleep != NULL && shifted_sleep->support_geometry_valid
            ? "P27-S18 add angular-aware settlement proof after exact support source promotion"
            : "P27-S17 promote shifted support contact source before angular settlement");
    if (shifted_case != NULL && shifted_sleep != NULL) {
        shifted_case->body_a_id = shifted_sleep->body_id;
        shifted_case->contact_points = shifted_sleep->contact_points;
        shifted_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4301, 4302);
        shifted_case->sleep_eligible = shifted_sleep->sleep_eligible;
    }

    const BallRigidContactSleepBodySummary2D* one_point_sleep =
        ball_rigid_contact_behavior_find_sleep_body(sleep_summary, 4401);
    BallRigidContactBehaviorDiagnosticCase2D* one_point_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "one_corner_support_awake_v1",
        "one_point_support_kept_awake",
        "keep sleep as classification until support geometry is valid");
    if (one_point_case != NULL && one_point_sleep != NULL) {
        one_point_case->body_a_id = one_point_sleep->body_id;
        one_point_case->contact_points = one_point_sleep->contact_points;
        one_point_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4401, 9002);
        one_point_case->sleep_eligible = one_point_sleep->sleep_eligible;
    }

    BallRigidContactBehaviorDiagnosticCase2D* correction_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "box_on_box_two_point_support_v1",
        "position_correction_is_linear_only",
        "P27-S14 decide angular position correction vs stronger manifold contact generation");
    if (correction_case != NULL) {
        correction_case->contact_points = ball_rigid_contact_behavior_contact_points(collection, 4201, 4202);
        correction_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4201, 4202);
        correction_case->linear_only_correction = out_diagnostics->linear_only_position_correction;
    }

    const BallRigidContactVelocityPointSummary2D* low_speed_point =
        ball_rigid_contact_behavior_find_point(velocity_summary, 4701, 9002);
    BallRigidContactBehaviorDiagnosticCase2D* low_speed_case = ball_rigid_contact_behavior_append_case(
        out_diagnostics,
        "low_speed_floor_support_v1",
        "low_speed_restitution_suppressed",
        "P27-S15 improve contact source and settling fidelity beyond restitution proof");
    ball_rigid_contact_behavior_fill_velocity_case(
        low_speed_case,
        low_speed_point,
        velocity_summary->friction_coefficient);
    if (low_speed_case != NULL) {
        const BallRigidContactSleepBodySummary2D* low_speed_sleep =
            ball_rigid_contact_behavior_find_sleep_body(sleep_summary, 4701);
        low_speed_case->contact_points = ball_rigid_contact_behavior_contact_points(collection, 4701, 9002);
        low_speed_case->proxy_contact = ball_rigid_contact_behavior_proxy_contact(collection, 4701, 9002);
        if (low_speed_sleep != NULL) {
            low_speed_case->sleep_eligible = low_speed_sleep->sleep_eligible;
        }
    }

    return true;
}
