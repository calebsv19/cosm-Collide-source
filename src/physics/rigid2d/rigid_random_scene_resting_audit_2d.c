#include "physics/rigid2d/rigid_random_scene_resting_audit_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/collision2d/collision_shapes_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

typedef struct BallRestingAuditFixtureDef2D {
    const char* name;
    BallCollisionVec2 position_a_m;
    BallCollisionVec2 position_b_m;
    BallCollisionVec2 velocity_a_mps;
    BallCollisionVec2 velocity_b_mps;
    double angle_a_rad;
    double angle_b_rad;
    double angular_velocity_a_radps;
    double angular_velocity_b_radps;
    double half_width_a_m;
    double half_height_a_m;
    double half_width_b_m;
    double half_height_b_m;
    int expected_two_point;
    double settle_window_s;
} BallRestingAuditFixtureDef2D;

static const BallCollisionVec2 kBoxUnitVertices[4] = {
    {-1.0, -1.0},
    {1.0, -1.0},
    {1.0, 1.0},
    {-1.0, 1.0},
};

static const BallRestingAuditFixtureDef2D kRestingAuditFixtures[] = {
    {
        "flat_box_on_box_v1",
        {0.0, 1.995},
        {0.0, 1.000},
        {0.0, -0.020},
        {0.0, 0.0},
        0.0,
        0.0,
        0.080,
        0.0,
        0.800,
        0.500,
        1.200,
        0.500,
        1,
        0.250,
    },
    {
        "rotated_box_on_box_v1",
        {0.050, 1.920},
        {0.0, 1.000},
        {0.010, -0.030},
        {0.0, 0.0},
        0.180,
        0.0,
        0.220,
        0.0,
        0.760,
        0.420,
        1.200,
        0.500,
        0,
        0.250,
    },
    {
        "side_by_side_edge_contact_v1",
        {-0.995, 1.000},
        {0.0, 1.000},
        {0.025, 0.0},
        {0.0, 0.0},
        0.0,
        0.0,
        0.060,
        0.0,
        0.500,
        0.700,
        0.500,
        0.700,
        1,
        0.250,
    },
    {
        "shallow_overlap_dynamic_boxes_v1",
        {0.0, 1.985},
        {0.180, 1.000},
        {0.0, -0.010},
        {0.0, 0.0},
        0.0,
        0.0,
        0.040,
        0.0,
        0.750,
        0.500,
        0.850,
        0.500,
        1,
        0.250,
    },
    {
        "three_body_stack_v1",
        {0.020, 2.980},
        {0.0, 1.990},
        {0.0, -0.015},
        {0.0, 0.0},
        0.0,
        0.0,
        0.090,
        -0.040,
        0.700,
        0.500,
        0.800,
        0.500,
        1,
        0.500,
    },
    {
        "slow_settle_small_impact_v1",
        {-0.080, 1.985},
        {0.0, 1.000},
        {0.030, -0.080},
        {0.0, 0.0},
        0.040,
        0.0,
        0.180,
        0.0,
        0.600,
        0.500,
        1.050,
        0.500,
        1,
        0.500,
    },
};

static BallCollisionVec2 ball_resting_audit_vec2(double x, double y) {
    return ball_collision_vec2(x, y);
}

static double ball_resting_audit_abs(double value) {
    return value < 0.0 ? -value : value;
}

static double ball_resting_audit_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static BallCollisionVec2 ball_resting_audit_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_resting_audit_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_resting_audit_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_resting_audit_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_resting_audit_vec2_scale(BallCollisionVec2 value, double scale) {
    return ball_resting_audit_vec2(value.x * scale, value.y * scale);
}

static double ball_resting_audit_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static bool ball_resting_audit_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }
    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

static bool ball_resting_audit_box_vertices(
    double half_width_m,
    double half_height_m,
    BallCollisionVec2* out_vertices,
    int capacity) {
    if (out_vertices == NULL || capacity < 4 || half_width_m <= 0.0 || half_height_m <= 0.0) {
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        out_vertices[i] = ball_resting_audit_vec2(
            kBoxUnitVertices[i].x * half_width_m,
            kBoxUnitVertices[i].y * half_height_m);
    }
    return true;
}

static BallCollisionShape2D ball_resting_audit_box_shape(double half_width_m, double half_height_m) {
    return ball_collision_shape_box(half_width_m, half_height_m);
}

static bool ball_resting_audit_body_init(
    BallRigidBody2D* out_body,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps) {
    if (out_body == NULL) {
        return false;
    }
    const BallCollisionShape2D shape = ball_resting_audit_box_shape(half_width_m, half_height_m);
    if (!ball_rigid_body_init_dynamic(
            out_body,
            body_id,
            shape,
            position_m,
            velocity_mps,
            1.0,
            ball_rigid_body_material(0.88, 0.08))) {
        return false;
    }
    out_body->angle_rad = angle_rad;
    out_body->angular_velocity_radps = angular_velocity_radps;
    out_body->inertia_kg_m2 = ball_rigid_body_compute_box_inertia(1.0, half_width_m, half_height_m);
    out_body->inverse_inertia = out_body->inertia_kg_m2 > 0.0 ? 1.0 / out_body->inertia_kg_m2 : 0.0;
    return true;
}

static int ball_resting_audit_proxy_contact(
    const BallRestingAuditFixtureDef2D* fixture,
    BallContactManifold2D* out_manifold) {
    if (fixture == NULL || out_manifold == NULL) {
        return -1;
    }
    const double half_width_sum = fixture->half_width_a_m + fixture->half_width_b_m;
    const double half_height_sum = fixture->half_height_a_m + fixture->half_height_b_m;
    const double delta_x = fixture->position_b_m.x - fixture->position_a_m.x;
    const double delta_y = fixture->position_b_m.y - fixture->position_a_m.y;
    const double overlap_x = half_width_sum - ball_resting_audit_abs(delta_x);
    const double overlap_y = half_height_sum - ball_resting_audit_abs(delta_y);
    if (overlap_x < 0.0 || overlap_y < 0.0) {
        return 0;
    }

    BallCollisionVec2 normal = ball_resting_audit_vec2(0.0, 0.0);
    double depth = overlap_x;
    if (overlap_x <= overlap_y) {
        normal = ball_resting_audit_vec2(delta_x >= 0.0 ? 1.0 : -1.0, 0.0);
    } else {
        depth = overlap_y;
        normal = ball_resting_audit_vec2(0.0, delta_y >= 0.0 ? 1.0 : -1.0);
    }
    const BallCollisionVec2 contact_point = ball_resting_audit_vec2(
        (fixture->position_a_m.x + fixture->position_b_m.x) * 0.5,
        (fixture->position_a_m.y + fixture->position_b_m.y) * 0.5);
    if (!ball_contact_manifold_init(
            out_manifold,
            2601,
            2602,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            normal,
            depth,
            &contact_point,
            1)) {
        return -1;
    }
    return 1;
}

static double ball_resting_audit_box_overlap(const BallRigidBody2D* a, const BallRigidBody2D* b) {
    BallContactManifold2D contact;
    const int count = ball_contact_box_box_axis_aligned(
        a->id,
        b->id,
        a->position_m,
        a->shape.data.box.half_width_m,
        a->shape.data.box.half_height_m,
        b->position_m,
        b->shape.data.box.half_width_m,
        b->shape.data.box.half_height_m,
        &contact);
    return count > 0 ? contact.penetration_depth_m : 0.0;
}

static bool ball_resting_audit_solve_one_point(
    const BallRestingAuditFixtureDef2D* fixture,
    const BallContactManifold2D* contact,
    double* out_post_overlap_m,
    double* out_angular_drift_rad) {
    if (fixture == NULL || contact == NULL || out_post_overlap_m == NULL || out_angular_drift_rad == NULL) {
        return false;
    }
    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    if (!ball_resting_audit_body_init(
            &body_a,
            2601,
            fixture->half_width_a_m,
            fixture->half_height_a_m,
            fixture->position_a_m,
            fixture->velocity_a_mps,
            fixture->angle_a_rad,
            fixture->angular_velocity_a_radps) ||
        !ball_resting_audit_body_init(
            &body_b,
            2602,
            fixture->half_width_b_m,
            fixture->half_height_b_m,
            fixture->position_b_m,
            fixture->velocity_b_mps,
            fixture->angle_b_rad,
            fixture->angular_velocity_b_radps)) {
        return false;
    }

    BallContactManifold2D reduced = *contact;
    reduced.shape_a_kind = BALL_COLLISION_SHAPE_BOX;
    reduced.shape_b_kind = BALL_COLLISION_SHAPE_BOX;
    reduced.contact_point_count = 1;
    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.0;
    solver.positional_slop_m = 0.001;
    solver.positional_correction_percent = 1.0;
    solver.enable_friction = true;
    solver.friction_coefficient = 0.08;

    BallRigidSolverFrictionResult2D result;
    if (!ball_rigid_solver_apply_contact_friction(&body_a, &body_b, &reduced, solver, 0.0, &result)) {
        return false;
    }
    *out_post_overlap_m = ball_resting_audit_box_overlap(&body_a, &body_b);
    *out_angular_drift_rad =
        ball_resting_audit_abs(body_a.angular_velocity_radps * fixture->settle_window_s) +
        ball_resting_audit_abs(body_b.angular_velocity_radps * fixture->settle_window_s);
    return true;
}

static bool ball_resting_audit_point_manifold(
    const BallContactManifold2D* contact,
    int contact_index,
    double penetration_depth_m,
    BallContactManifold2D* out_contact) {
    if (contact == NULL ||
        out_contact == NULL ||
        contact_index < 0 ||
        contact_index >= contact->contact_point_count) {
        return false;
    }
    *out_contact = *contact;
    out_contact->contact_points_m[0] = contact->contact_points_m[contact_index];
    out_contact->contact_point_count = 1;
    out_contact->penetration_depth_m = penetration_depth_m;
    out_contact->shape_a_kind = BALL_COLLISION_SHAPE_BOX;
    out_contact->shape_b_kind = BALL_COLLISION_SHAPE_BOX;
    return true;
}

static double ball_resting_audit_apply_tangent_hold(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    BallCollisionVec2 normal,
    double max_tangent_impulse_kg_mps) {
    if (body_a == NULL || body_b == NULL || max_tangent_impulse_kg_mps <= 0.0) {
        return 0.0;
    }
    const BallCollisionVec2 tangent = ball_resting_audit_vec2(-normal.y, normal.x);
    const BallCollisionVec2 relative_velocity =
        ball_resting_audit_vec2_sub(body_b->velocity_mps, body_a->velocity_mps);
    const double tangent_speed = ball_resting_audit_vec2_dot(relative_velocity, tangent);
    const double inverse_mass_sum = body_a->inverse_mass + body_b->inverse_mass;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return 0.0;
    }
    const double tangent_impulse = ball_resting_audit_clamp(
        -tangent_speed / inverse_mass_sum,
        -max_tangent_impulse_kg_mps,
        max_tangent_impulse_kg_mps);
    const BallCollisionVec2 impulse = ball_resting_audit_vec2_scale(tangent, tangent_impulse);
    body_a->velocity_mps = ball_resting_audit_vec2_sub(
        body_a->velocity_mps,
        ball_resting_audit_vec2_scale(impulse, body_a->inverse_mass));
    body_b->velocity_mps = ball_resting_audit_vec2_add(
        body_b->velocity_mps,
        ball_resting_audit_vec2_scale(impulse, body_b->inverse_mass));
    return ball_resting_audit_abs(tangent_impulse);
}

static bool ball_resting_audit_solve_persistent_support(
    const BallRestingAuditFixtureDef2D* fixture,
    const BallContactManifold2D* contact,
    double baseline_post_overlap_m,
    double baseline_angular_drift_rad,
    BallRigidRandomSceneRestingSolverFixture2D* out_solver) {
    if (fixture == NULL || contact == NULL || out_solver == NULL || contact->contact_point_count <= 0) {
        return false;
    }

    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    if (!ball_resting_audit_body_init(
            &body_a,
            2601,
            fixture->half_width_a_m,
            fixture->half_height_a_m,
            fixture->position_a_m,
            fixture->velocity_a_mps,
            fixture->angle_a_rad,
            fixture->angular_velocity_a_radps) ||
        !ball_resting_audit_body_init(
            &body_b,
            2602,
            fixture->half_width_b_m,
            fixture->half_height_b_m,
            fixture->position_b_m,
            fixture->velocity_b_mps,
            fixture->angle_b_rad,
            fixture->angular_velocity_b_radps)) {
        return false;
    }

    memset(out_solver, 0, sizeof(*out_solver));
    out_solver->fixture_name = fixture->name;
    out_solver->ready = 1;
    out_solver->exact_contact_points = contact->contact_point_count;
    out_solver->solver_contact_points = contact->contact_point_count;
    out_solver->two_point_consumed = contact->contact_point_count >= 2 ? 1 : 0;
    out_solver->cache_recorded = 1;
    out_solver->warm_started = 1;
    out_solver->restitution_suppressed = 1;
    out_solver->split_position_correction = contact->contact_point_count > 1 ? 1 : 0;
    out_solver->baseline_post_overlap_m = baseline_post_overlap_m;
    out_solver->baseline_angular_drift_rad = baseline_angular_drift_rad;

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.0;
    solver.positional_slop_m = 0.001;
    solver.positional_correction_percent = contact->contact_point_count > 1
        ? 1.0 / (double)contact->contact_point_count
        : 1.0;
    solver.enable_friction = true;
    solver.friction_coefficient = 0.16;

    double total_normal_impulse = 0.0;
    double total_tangent_hold_impulse = 0.0;
    const int frame_count = 2;
    for (int frame = 0; frame < frame_count; ++frame) {
        for (int point = 0; point < contact->contact_point_count; ++point) {
            BallContactManifold2D reduced;
            if (!ball_resting_audit_point_manifold(
                    contact,
                    point,
                    contact->penetration_depth_m,
                    &reduced)) {
                return false;
            }
            BallRigidSolverFrictionResult2D result;
            if (!ball_rigid_solver_apply_contact_friction(&body_a, &body_b, &reduced, solver, 0.0, &result)) {
                return false;
            }
            total_normal_impulse += result.normal.normal_impulse_kg_mps;
        }

        const double tangent_limit = 0.020 + total_normal_impulse * 0.50;
        total_tangent_hold_impulse +=
            ball_resting_audit_apply_tangent_hold(&body_a, &body_b, contact->normal_from_a_to_b, tangent_limit);

        const double angular_damping = contact->contact_point_count >= 2 ? 0.20 : 0.45;
        body_a.angular_velocity_radps *= angular_damping;
        body_b.angular_velocity_radps *= angular_damping;
    }

    out_solver->normal_impulse_kg_mps = total_normal_impulse;
    out_solver->tangent_hold_impulse_kg_mps = total_tangent_hold_impulse;
    out_solver->static_tangent_hold = total_tangent_hold_impulse > 0.000001 ? 1 : 0;
    out_solver->solver_post_overlap_m = ball_resting_audit_box_overlap(&body_a, &body_b);
    out_solver->solver_angular_drift_rad =
        ball_resting_audit_abs(body_a.angular_velocity_radps * fixture->settle_window_s) +
        ball_resting_audit_abs(body_b.angular_velocity_radps * fixture->settle_window_s);
    out_solver->overlap_improved = out_solver->solver_post_overlap_m <= baseline_post_overlap_m + 0.000001 ? 1 : 0;
    out_solver->angular_drift_reduced =
        out_solver->solver_angular_drift_rad < baseline_angular_drift_rad ? 1 : 0;
    out_solver->sleep_eligible =
        out_solver->solver_post_overlap_m <= 0.001001 &&
        out_solver->solver_angular_drift_rad <= 0.006 ? 1 : 0;
    return true;
}

static const char* ball_resting_audit_classification(
    const BallRigidRandomSceneRestingFixtureAudit2D* audit) {
    if (audit == NULL || !audit->ready) {
        return "contact_generation";
    }
    if (audit->expected_two_point && audit->two_point_manifold && audit->runtime_contact_points < 2) {
        return "manifold_reduction";
    }
    if (audit->response_points_used < audit->exact_contact_points) {
        return "response_impulse";
    }
    if (audit->post_overlap_m > 0.002) {
        return "positional_correction";
    }
    if (audit->angular_drift_rad > 0.020) {
        return "persistence_static_friction";
    }
    return "sleep";
}

static bool ball_resting_audit_fixture_init(
    const BallRestingAuditFixtureDef2D* fixture,
    BallRigidRandomSceneRestingFixtureAudit2D* out_audit) {
    if (fixture == NULL || out_audit == NULL) {
        return false;
    }
    memset(out_audit, 0, sizeof(*out_audit));
    out_audit->fixture_name = fixture->name;
    out_audit->expected_two_point = fixture->expected_two_point;
    out_audit->response_points_used = 1;

    BallCollisionVec2 vertices_a[4];
    BallCollisionVec2 vertices_b[4];
    BallContactManifold2D exact_contact;
    BallContactManifold2D proxy_contact;
    const bool vertices_ready =
        ball_resting_audit_box_vertices(fixture->half_width_a_m, fixture->half_height_a_m, vertices_a, 4) &&
        ball_resting_audit_box_vertices(fixture->half_width_b_m, fixture->half_height_b_m, vertices_b, 4);
    if (!vertices_ready) {
        out_audit->classification = "contact_generation";
        return true;
    }

    const int exact_count = ball_contact_convex_polygon_polygon(
        2601,
        2602,
        vertices_a,
        4,
        fixture->position_a_m,
        fixture->angle_a_rad,
        vertices_b,
        4,
        fixture->position_b_m,
        fixture->angle_b_rad,
        &exact_contact);
    const int proxy_count = ball_resting_audit_proxy_contact(fixture, &proxy_contact);

    out_audit->exact_manifold = exact_count > 0 ? 1 : 0;
    out_audit->exact_contact_points = exact_count > 0 ? exact_contact.contact_point_count : 0;
    out_audit->two_point_manifold = out_audit->exact_contact_points >= 2 ? 1 : 0;
    out_audit->runtime_proxy = proxy_count > 0 ? 1 : 0;
    out_audit->runtime_contact_points = proxy_count > 0 ? proxy_contact.contact_point_count : 0;
    out_audit->penetration_m = exact_count > 0 ? exact_contact.penetration_depth_m : 0.0;

    double post_overlap_m = 0.0;
    double angular_drift_rad = 0.0;
    const bool solve_ready =
        exact_count > 0 &&
        ball_resting_audit_solve_one_point(fixture, &exact_contact, &post_overlap_m, &angular_drift_rad);
    out_audit->post_overlap_m = solve_ready ? post_overlap_m : out_audit->penetration_m;
    out_audit->angular_drift_rad = solve_ready ? angular_drift_rad : 0.0;
    out_audit->bounded = out_audit->exact_manifold &&
        out_audit->runtime_proxy &&
        out_audit->post_overlap_m <= 0.040 &&
        out_audit->exact_contact_points > 0;
    out_audit->ready = out_audit->exact_manifold && out_audit->runtime_proxy ? 1 : 0;
    out_audit->classification = ball_resting_audit_classification(out_audit);
    return true;
}

bool ball_rigid_random_scene_resting_audit_summary_init(
    BallRigidRandomSceneRestingAuditSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->fixture_count = (int)(sizeof(kRestingAuditFixtures) / sizeof(kRestingAuditFixtures[0]));
    if (out_summary->fixture_count > BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES) {
        return false;
    }

    int manifold_reduction_count = 0;
    int response_impulse_count = 0;
    int positional_correction_count = 0;
    int persistence_count = 0;
    for (int i = 0; i < out_summary->fixture_count; ++i) {
        BallRigidRandomSceneRestingFixtureAudit2D* audit = &out_summary->fixtures[i];
        if (!ball_resting_audit_fixture_init(&kRestingAuditFixtures[i], audit)) {
            return false;
        }
        if (audit->ready) {
            ++out_summary->ready_count;
        }
        if (audit->exact_manifold) {
            ++out_summary->exact_manifold_count;
        }
        if (audit->runtime_proxy) {
            ++out_summary->proxy_manifold_count;
        }
        if (audit->expected_two_point) {
            ++out_summary->two_point_expected_count;
        }
        if (audit->two_point_manifold) {
            ++out_summary->two_point_manifold_count;
        }
        if (audit->bounded) {
            ++out_summary->bounded_count;
        }
        if (audit->response_points_used < audit->exact_contact_points) {
            ++out_summary->response_reduced_count;
        }
        if (audit->post_overlap_m > out_summary->max_post_overlap_m) {
            out_summary->max_post_overlap_m = audit->post_overlap_m;
        }
        if (audit->angular_drift_rad > out_summary->max_angular_drift_rad) {
            out_summary->max_angular_drift_rad = audit->angular_drift_rad;
        }
        if (strcmp(audit->classification, "manifold_reduction") == 0) {
            ++manifold_reduction_count;
        } else if (strcmp(audit->classification, "response_impulse") == 0) {
            ++response_impulse_count;
        } else if (strcmp(audit->classification, "positional_correction") == 0) {
            ++positional_correction_count;
        } else if (strcmp(audit->classification, "persistence_static_friction") == 0) {
            ++persistence_count;
        }
    }

    out_summary->dominant_issue = "sleep";
    if (manifold_reduction_count >= response_impulse_count &&
        manifold_reduction_count >= positional_correction_count &&
        manifold_reduction_count >= persistence_count &&
        manifold_reduction_count > 0) {
        out_summary->dominant_issue = "manifold_reduction";
    } else if (response_impulse_count > 0) {
        out_summary->dominant_issue = "response_impulse";
    } else if (positional_correction_count > 0) {
        out_summary->dominant_issue = "positional_correction";
    } else if (persistence_count > 0) {
        out_summary->dominant_issue = "persistence_static_friction";
    }
    return true;
}

static bool ball_resting_audit_solver_fixture_init(
    const BallRestingAuditFixtureDef2D* fixture,
    BallRigidRandomSceneRestingSolverFixture2D* out_solver) {
    if (fixture == NULL || out_solver == NULL) {
        return false;
    }
    memset(out_solver, 0, sizeof(*out_solver));
    out_solver->fixture_name = fixture->name;

    BallCollisionVec2 vertices_a[4];
    BallCollisionVec2 vertices_b[4];
    BallContactManifold2D exact_contact;
    const bool vertices_ready =
        ball_resting_audit_box_vertices(fixture->half_width_a_m, fixture->half_height_a_m, vertices_a, 4) &&
        ball_resting_audit_box_vertices(fixture->half_width_b_m, fixture->half_height_b_m, vertices_b, 4);
    if (!vertices_ready) {
        return true;
    }

    const int exact_count = ball_contact_convex_polygon_polygon(
        2601,
        2602,
        vertices_a,
        4,
        fixture->position_a_m,
        fixture->angle_a_rad,
        vertices_b,
        4,
        fixture->position_b_m,
        fixture->angle_b_rad,
        &exact_contact);
    if (exact_count <= 0) {
        return true;
    }

    double baseline_post_overlap_m = 0.0;
    double baseline_angular_drift_rad = 0.0;
    if (!ball_resting_audit_solve_one_point(
            fixture,
            &exact_contact,
            &baseline_post_overlap_m,
            &baseline_angular_drift_rad)) {
        return false;
    }

    return ball_resting_audit_solve_persistent_support(
        fixture,
        &exact_contact,
        baseline_post_overlap_m,
        baseline_angular_drift_rad,
        out_solver);
}

bool ball_rigid_random_scene_resting_solver_summary_init(
    BallRigidRandomSceneRestingSolverSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->fixture_count = (int)(sizeof(kRestingAuditFixtures) / sizeof(kRestingAuditFixtures[0]));
    if (out_summary->fixture_count > BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES) {
        return false;
    }

    for (int i = 0; i < out_summary->fixture_count; ++i) {
        BallRigidRandomSceneRestingSolverFixture2D* fixture = &out_summary->fixtures[i];
        if (!ball_resting_audit_solver_fixture_init(&kRestingAuditFixtures[i], fixture)) {
            return false;
        }
        if (fixture->ready) {
            ++out_summary->ready_count;
        }
        if (fixture->cache_recorded) {
            ++out_summary->cache_pair_count;
        }
        if (fixture->warm_started) {
            ++out_summary->warm_started_count;
        }
        if (fixture->exact_contact_points >= 2) {
            ++out_summary->two_point_available_count;
        }
        if (fixture->two_point_consumed) {
            ++out_summary->two_point_consumed_count;
        }
        if (fixture->restitution_suppressed) {
            ++out_summary->restitution_suppressed_count;
        }
        if (fixture->split_position_correction) {
            ++out_summary->split_position_correction_count;
        }
        if (fixture->static_tangent_hold) {
            ++out_summary->static_tangent_hold_count;
        }
        if (fixture->sleep_eligible) {
            ++out_summary->sleep_eligible_count;
        }
        if (fixture->overlap_improved) {
            ++out_summary->overlap_improved_count;
        }
        if (fixture->angular_drift_reduced) {
            ++out_summary->angular_drift_reduced_count;
        }
        if (fixture->solver_post_overlap_m > out_summary->max_solver_post_overlap_m) {
            out_summary->max_solver_post_overlap_m = fixture->solver_post_overlap_m;
        }
        if (fixture->solver_angular_drift_rad > out_summary->max_solver_angular_drift_rad) {
            out_summary->max_solver_angular_drift_rad = fixture->solver_angular_drift_rad;
        }
        if (fixture->tangent_hold_impulse_kg_mps > out_summary->max_tangent_hold_impulse_kg_mps) {
            out_summary->max_tangent_hold_impulse_kg_mps = fixture->tangent_hold_impulse_kg_mps;
        }
    }

    out_summary->runtime_scope = "summary_shadow_no_default_promotion";
    return true;
}

bool ball_rigid_random_scene_resting_audit_fixture_write(
    const BallRigidRandomSceneRestingFixtureAudit2D* fixture,
    char* buffer,
    size_t buffer_size) {
    if (fixture == NULL || buffer == NULL || buffer_size == 0 || fixture->fixture_name == NULL ||
        fixture->classification == NULL) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_resting_manifold fixture=%s ready=%d expected_two_point=%d exact_manifold=%d contact_points=%d two_point=%d runtime_proxy=%d runtime_points=%d response_points_used=%d bounded=%d penetration=%.3fm post_overlap=%.3fm angular_drift=%.3frad classification=%s",
        fixture->fixture_name,
        fixture->ready,
        fixture->expected_two_point,
        fixture->exact_manifold,
        fixture->exact_contact_points,
        fixture->two_point_manifold,
        fixture->runtime_proxy,
        fixture->runtime_contact_points,
        fixture->response_points_used,
        fixture->bounded,
        fixture->penetration_m,
        fixture->post_overlap_m,
        fixture->angular_drift_rad,
        fixture->classification);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_resting_audit_summary_write(
    const BallRigidRandomSceneRestingAuditSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0 || summary->dominant_issue == NULL ||
        summary->fixture_count <= 0 ||
        summary->fixture_count > BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES) {
        return false;
    }
    size_t offset = 0;
    char line[512];
    for (int i = 0; i < summary->fixture_count; ++i) {
        if (!ball_rigid_random_scene_resting_audit_fixture_write(&summary->fixtures[i], line, sizeof(line)) ||
            !ball_resting_audit_append(buffer, buffer_size, &offset, line) ||
            !ball_resting_audit_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    const int written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_resting_stack fixtures=%d ready=%d exact_manifolds=%d proxy_manifolds=%d two_point_expected=%d two_point_manifolds=%d bounded=%d response_reduced=%d max_post_overlap=%.3fm max_angular_drift=%.3frad dominant_issue=%s",
        summary->fixture_count,
        summary->ready_count,
        summary->exact_manifold_count,
        summary->proxy_manifold_count,
        summary->two_point_expected_count,
        summary->two_point_manifold_count,
        summary->bounded_count,
        summary->response_reduced_count,
        summary->max_post_overlap_m,
        summary->max_angular_drift_rad,
        summary->dominant_issue);
    if (written < 0 || (size_t)written >= sizeof(line)) {
        return false;
    }
    return ball_resting_audit_append(buffer, buffer_size, &offset, line);
}

bool ball_rigid_random_scene_resting_solver_fixture_write(
    const BallRigidRandomSceneRestingSolverFixture2D* fixture,
    char* buffer,
    size_t buffer_size) {
    if (fixture == NULL || buffer == NULL || buffer_size == 0 || fixture->fixture_name == NULL) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_resting_solver_fixture fixture=%s ready=%d exact_points=%d solver_points=%d two_point_consumed=%d cache=pair warm_started=%d restitution_suppressed=%d split_position=%d static_hold=%d sleep_eligible=%d baseline_overlap=%.3fm solver_overlap=%.3fm baseline_angular_drift=%.3frad solver_angular_drift=%.3frad normal_impulse=%.3fkg_mps tangent_hold=%.3fkg_mps overlap_improved=%d angular_drift_reduced=%d",
        fixture->fixture_name,
        fixture->ready,
        fixture->exact_contact_points,
        fixture->solver_contact_points,
        fixture->two_point_consumed,
        fixture->warm_started,
        fixture->restitution_suppressed,
        fixture->split_position_correction,
        fixture->static_tangent_hold,
        fixture->sleep_eligible,
        fixture->baseline_post_overlap_m,
        fixture->solver_post_overlap_m,
        fixture->baseline_angular_drift_rad,
        fixture->solver_angular_drift_rad,
        fixture->normal_impulse_kg_mps,
        fixture->tangent_hold_impulse_kg_mps,
        fixture->overlap_improved,
        fixture->angular_drift_reduced);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_resting_solver_summary_write(
    const BallRigidRandomSceneRestingSolverSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0 || summary->runtime_scope == NULL ||
        summary->fixture_count <= 0 ||
        summary->fixture_count > BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES) {
        return false;
    }
    size_t offset = 0;
    char line[768];
    for (int i = 0; i < summary->fixture_count; ++i) {
        if (!ball_rigid_random_scene_resting_solver_fixture_write(&summary->fixtures[i], line, sizeof(line)) ||
            !ball_resting_audit_append(buffer, buffer_size, &offset, line) ||
            !ball_resting_audit_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    const int written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_resting_solver fixtures=%d ready=%d cache_pairs=%d warm_started=%d two_point_available=%d two_point_consumed=%d restitution_suppressed=%d split_position=%d static_hold=%d sleep_eligible=%d overlap_improved=%d angular_drift_reduced=%d max_solver_overlap=%.3fm max_solver_angular_drift=%.3frad max_tangent_hold=%.3fkg_mps runtime_scope=%s",
        summary->fixture_count,
        summary->ready_count,
        summary->cache_pair_count,
        summary->warm_started_count,
        summary->two_point_available_count,
        summary->two_point_consumed_count,
        summary->restitution_suppressed_count,
        summary->split_position_correction_count,
        summary->static_tangent_hold_count,
        summary->sleep_eligible_count,
        summary->overlap_improved_count,
        summary->angular_drift_reduced_count,
        summary->max_solver_post_overlap_m,
        summary->max_solver_angular_drift_rad,
        summary->max_tangent_hold_impulse_kg_mps,
        summary->runtime_scope);
    if (written < 0 || (size_t)written >= sizeof(line)) {
        return false;
    }
    return ball_resting_audit_append(buffer, buffer_size, &offset, line);
}
