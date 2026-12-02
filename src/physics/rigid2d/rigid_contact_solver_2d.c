#include "physics/rigid2d/rigid_contact_solver_2d.h"

#include <math.h>
#include <string.h>

typedef struct BallRigidContactVelocityConstraintPoint2D {
    int body_a_index;
    int body_b_index;
    int point_summary_index;
    BallCollisionVec2 normal;
    BallCollisionVec2 tangent;
    BallCollisionVec2 r_a_m;
    BallCollisionVec2 r_b_m;
    double normal_mass;
    double tangent_mass;
    double normal_impulse;
    double tangent_impulse;
} BallRigidContactVelocityConstraintPoint2D;

static BallCollisionVec2 ball_rigid_contact_solver_vec2(double x, double y) {
    return ball_collision_vec2(x, y);
}

static BallCollisionVec2 ball_rigid_contact_solver_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_rigid_contact_solver_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_rigid_contact_solver_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_rigid_contact_solver_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_rigid_contact_solver_vec2_scale(BallCollisionVec2 value, double scale) {
    return ball_rigid_contact_solver_vec2(value.x * scale, value.y * scale);
}

static double ball_rigid_contact_solver_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static double ball_rigid_contact_solver_vec2_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

static BallCollisionVec2 ball_rigid_contact_solver_cross_scalar_vec2(double scalar, BallCollisionVec2 value) {
    return ball_rigid_contact_solver_vec2(-scalar * value.y, scalar * value.x);
}

static double ball_rigid_contact_solver_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static int ball_rigid_contact_solver_find_body(const BallRigidBody2D* bodies, int body_count, int body_id) {
    if (bodies == NULL || body_count <= 0) {
        return -1;
    }
    for (int i = 0; i < body_count; ++i) {
        if (bodies[i].id == body_id) {
            return i;
        }
    }
    return -1;
}

static BallCollisionVec2 ball_rigid_contact_solver_velocity_at_point(
    const BallRigidBody2D* body,
    BallCollisionVec2 r_m) {
    return ball_rigid_contact_solver_vec2_add(
        body->velocity_mps,
        ball_rigid_contact_solver_cross_scalar_vec2(body->angular_velocity_radps, r_m));
}

static BallCollisionVec2 ball_rigid_contact_solver_relative_velocity(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallCollisionVec2 r_a_m,
    BallCollisionVec2 r_b_m) {
    return ball_rigid_contact_solver_vec2_sub(
        ball_rigid_contact_solver_velocity_at_point(body_b, r_b_m),
        ball_rigid_contact_solver_velocity_at_point(body_a, r_a_m));
}

static double ball_rigid_contact_solver_effective_mass(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallCollisionVec2 r_a_m,
    BallCollisionVec2 r_b_m,
    BallCollisionVec2 axis) {
    const double r_a_cross_axis = ball_rigid_contact_solver_vec2_cross(r_a_m, axis);
    const double r_b_cross_axis = ball_rigid_contact_solver_vec2_cross(r_b_m, axis);
    const double inverse_mass =
        body_a->inverse_mass +
        body_b->inverse_mass +
        r_a_cross_axis * r_a_cross_axis * (body_a->lock_rotation ? 0.0 : body_a->inverse_inertia) +
        r_b_cross_axis * r_b_cross_axis * (body_b->lock_rotation ? 0.0 : body_b->inverse_inertia);
    if (!isfinite(inverse_mass) || inverse_mass <= 0.0) {
        return 0.0;
    }
    return 1.0 / inverse_mass;
}

static void ball_rigid_contact_solver_apply_impulse(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    BallCollisionVec2 r_a_m,
    BallCollisionVec2 r_b_m,
    BallCollisionVec2 impulse) {
    body_a->velocity_mps = ball_rigid_contact_solver_vec2_sub(
        body_a->velocity_mps,
        ball_rigid_contact_solver_vec2_scale(impulse, body_a->inverse_mass));
    body_b->velocity_mps = ball_rigid_contact_solver_vec2_add(
        body_b->velocity_mps,
        ball_rigid_contact_solver_vec2_scale(impulse, body_b->inverse_mass));
    if (!body_a->lock_rotation) {
        body_a->angular_velocity_radps -=
            ball_rigid_contact_solver_vec2_cross(r_a_m, impulse) * body_a->inverse_inertia;
    }
    if (!body_b->lock_rotation) {
        body_b->angular_velocity_radps +=
            ball_rigid_contact_solver_vec2_cross(r_b_m, impulse) * body_b->inverse_inertia;
    }
}

BallRigidContactSolverConfig2D ball_rigid_contact_solver_config_default(void) {
    BallRigidContactSolverConfig2D config = {0};
    config.velocity_iterations = 64;
    config.position_iterations = 4;
    config.position_slop_m = 0.0005;
    config.restitution_threshold_mps = 0.500;
    return config;
}

bool ball_rigid_contact_solver_solve_velocity(
    BallRigidBody2D* bodies,
    int body_count,
    const BallContactManifold2D* contacts,
    int contact_count,
    BallRigidContactSolverConfig2D config,
    double restitution_coefficient,
    double friction_coefficient,
    BallRigidContactVelocitySolveSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));

    if (bodies == NULL ||
        body_count <= 0 ||
        contacts == NULL ||
        contact_count <= 0 ||
        config.velocity_iterations <= 0 ||
        config.velocity_iterations > 64 ||
        !isfinite(config.restitution_threshold_mps) ||
        config.restitution_threshold_mps < 0.0 ||
        !isfinite(restitution_coefficient) ||
        restitution_coefficient < 0.0 ||
        !isfinite(friction_coefficient) ||
        friction_coefficient < 0.0) {
        return false;
    }

    for (int i = 0; i < body_count; ++i) {
        if (!ball_rigid_body_validate(&bodies[i])) {
            return false;
        }
    }

    BallRigidContactVelocityConstraintPoint2D constraints[BALL_RIGID_CONTACT_SOLVER_MAX_POINTS_2D];
    int point_count = 0;
    for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
        const BallContactManifold2D* contact = &contacts[contact_index];
        if (!ball_contact_manifold_validate(contact)) {
            return false;
        }

        const int body_a_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_a_id);
        const int body_b_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_b_id);
        if (body_a_index < 0 ||
            body_b_index < 0 ||
            bodies[body_a_index].shape.kind != contact->shape_a_kind ||
            bodies[body_b_index].shape.kind != contact->shape_b_kind) {
            return false;
        }

        for (int point_index = 0; point_index < contact->contact_point_count; ++point_index) {
            if (point_count >= BALL_RIGID_CONTACT_SOLVER_MAX_POINTS_2D) {
                return false;
            }

            BallRigidBody2D* body_a = &bodies[body_a_index];
            BallRigidBody2D* body_b = &bodies[body_b_index];
            const BallCollisionVec2 contact_point = contact->contact_points_m[point_index];
            const BallCollisionVec2 r_a_m =
                ball_rigid_contact_solver_vec2_sub(contact_point, body_a->position_m);
            const BallCollisionVec2 r_b_m =
                ball_rigid_contact_solver_vec2_sub(contact_point, body_b->position_m);
            const BallCollisionVec2 normal = contact->normal_from_a_to_b;
            const BallCollisionVec2 tangent = ball_rigid_contact_solver_vec2(-normal.y, normal.x);
            const double normal_mass =
                ball_rigid_contact_solver_effective_mass(body_a, body_b, r_a_m, r_b_m, normal);
            const double tangent_mass =
                ball_rigid_contact_solver_effective_mass(body_a, body_b, r_a_m, r_b_m, tangent);
            if (normal_mass <= 0.0 || tangent_mass <= 0.0) {
                return false;
            }

            const BallCollisionVec2 relative_velocity =
                ball_rigid_contact_solver_relative_velocity(body_a, body_b, r_a_m, r_b_m);
            BallRigidContactVelocityConstraintPoint2D* constraint = &constraints[point_count];
            constraint->body_a_index = body_a_index;
            constraint->body_b_index = body_b_index;
            constraint->point_summary_index = point_count;
            constraint->normal = normal;
            constraint->tangent = tangent;
            constraint->r_a_m = r_a_m;
            constraint->r_b_m = r_b_m;
            constraint->normal_mass = normal_mass;
            constraint->tangent_mass = tangent_mass;
            constraint->normal_impulse = 0.0;
            constraint->tangent_impulse = 0.0;

            BallRigidContactVelocityPointSummary2D* point_summary = &out_summary->points[point_count];
            point_summary->body_a_id = contact->body_a_id;
            point_summary->body_b_id = contact->body_b_id;
            point_summary->point_index = point_index;
            point_summary->contact_point_m = contact_point;
            point_summary->r_a_m = r_a_m;
            point_summary->r_b_m = r_b_m;
            point_summary->normal_mass = normal_mass;
            point_summary->tangent_mass = tangent_mass;
            point_summary->normal_speed_before_mps =
                ball_rigid_contact_solver_vec2_dot(relative_velocity, normal);
            point_summary->velocity_bias =
                point_summary->normal_speed_before_mps < -config.restitution_threshold_mps
                    ? -restitution_coefficient * point_summary->normal_speed_before_mps
                    : 0.0;
            point_summary->restitution_suppressed =
                point_summary->normal_speed_before_mps < 0.0 &&
                point_summary->velocity_bias == 0.0;
            point_summary->cached_normal_impulse = 0.0;
            point_summary->cached_tangent_impulse = 0.0;
            point_summary->tangent_speed_before_mps =
                ball_rigid_contact_solver_vec2_dot(relative_velocity, tangent);
            ++point_count;
        }
    }

    double angular_snapshot[64];
    if (body_count > 64) {
        return false;
    }
    for (int i = 0; i < body_count; ++i) {
        angular_snapshot[i] = bodies[i].angular_velocity_radps;
    }

    for (int iteration = 0; iteration < config.velocity_iterations; ++iteration) {
        for (int point_index = 0; point_index < point_count; ++point_index) {
            BallRigidContactVelocityConstraintPoint2D* constraint = &constraints[point_index];
            BallRigidBody2D* body_a = &bodies[constraint->body_a_index];
            BallRigidBody2D* body_b = &bodies[constraint->body_b_index];
            BallRigidContactVelocityPointSummary2D* point_summary =
                &out_summary->points[constraint->point_summary_index];

            BallCollisionVec2 relative_velocity = ball_rigid_contact_solver_relative_velocity(
                body_a,
                body_b,
                constraint->r_a_m,
                constraint->r_b_m);
            const double normal_speed =
                ball_rigid_contact_solver_vec2_dot(relative_velocity, constraint->normal);
            double normal_delta = constraint->normal_mass * (-normal_speed + point_summary->velocity_bias);
            const double old_normal_impulse = constraint->normal_impulse;
            constraint->normal_impulse = fmax(old_normal_impulse + normal_delta, 0.0);
            normal_delta = constraint->normal_impulse - old_normal_impulse;
            if (normal_delta != 0.0) {
                ball_rigid_contact_solver_apply_impulse(
                    body_a,
                    body_b,
                    constraint->r_a_m,
                    constraint->r_b_m,
                    ball_rigid_contact_solver_vec2_scale(constraint->normal, normal_delta));
            }

            relative_velocity = ball_rigid_contact_solver_relative_velocity(
                body_a,
                body_b,
                constraint->r_a_m,
                constraint->r_b_m);
            const double tangent_speed =
                ball_rigid_contact_solver_vec2_dot(relative_velocity, constraint->tangent);
            double tangent_delta = constraint->tangent_mass * (-tangent_speed);
            const double old_tangent_impulse = constraint->tangent_impulse;
            const double max_tangent_impulse = friction_coefficient * constraint->normal_impulse;
            constraint->tangent_impulse = ball_rigid_contact_solver_clamp(
                old_tangent_impulse + tangent_delta,
                -max_tangent_impulse,
                max_tangent_impulse);
            tangent_delta = constraint->tangent_impulse - old_tangent_impulse;
            if (tangent_delta != 0.0) {
                ball_rigid_contact_solver_apply_impulse(
                    body_a,
                    body_b,
                    constraint->r_a_m,
                    constraint->r_b_m,
                    ball_rigid_contact_solver_vec2_scale(constraint->tangent, tangent_delta));
            }
        }
    }

    for (int point_index = 0; point_index < point_count; ++point_index) {
        BallRigidContactVelocityConstraintPoint2D* constraint = &constraints[point_index];
        const BallRigidBody2D* body_a = &bodies[constraint->body_a_index];
        const BallRigidBody2D* body_b = &bodies[constraint->body_b_index];
        BallRigidContactVelocityPointSummary2D* point_summary =
            &out_summary->points[constraint->point_summary_index];
        const BallCollisionVec2 relative_velocity = ball_rigid_contact_solver_relative_velocity(
            body_a,
            body_b,
            constraint->r_a_m,
            constraint->r_b_m);

        point_summary->applied_normal_impulse = constraint->normal_impulse;
        point_summary->applied_tangent_impulse = constraint->tangent_impulse;
        point_summary->normal_speed_after_mps =
            ball_rigid_contact_solver_vec2_dot(relative_velocity, constraint->normal);
        point_summary->tangent_speed_after_mps =
            ball_rigid_contact_solver_vec2_dot(relative_velocity, constraint->tangent);
        out_summary->total_normal_impulse_kg_mps += constraint->normal_impulse;
        out_summary->total_abs_tangent_impulse_kg_mps += fabs(constraint->tangent_impulse);
        if (constraint->normal_impulse > 0.0) {
            ++out_summary->normal_impulse_points;
        }
        if (fabs(constraint->tangent_impulse) > 0.0) {
            ++out_summary->tangent_impulse_points;
        }
        if (fabs(constraint->tangent_impulse) >=
            friction_coefficient * constraint->normal_impulse - 0.000000001 &&
            constraint->normal_impulse > 0.0) {
            ++out_summary->friction_clamp_count;
        }
    }

    for (int i = 0; i < body_count; ++i) {
        if (fabs(bodies[i].angular_velocity_radps - angular_snapshot[i]) > 0.000000001) {
            ++out_summary->angular_velocity_changed_bodies;
        }
    }

    out_summary->contact_count = contact_count;
    out_summary->point_count = point_count;
    out_summary->velocity_iterations = config.velocity_iterations;
    out_summary->prepared_constraints = point_count;
    out_summary->warm_started_points = 0;
    out_summary->manual_angular_edits = 0;
    out_summary->position_corrections = 0;
    out_summary->restitution_coefficient = restitution_coefficient;
    out_summary->restitution_threshold_mps = config.restitution_threshold_mps;
    out_summary->friction_coefficient = friction_coefficient;
    for (int point_index = 0; point_index < point_count; ++point_index) {
        if (out_summary->points[point_index].velocity_bias > 0.0) {
            ++out_summary->restitution_bias_points;
        }
        if (out_summary->points[point_index].restitution_suppressed) {
            ++out_summary->restitution_suppressed_points;
        }
    }
    return true;
}

bool ball_rigid_contact_solver_solve_position(
    BallRigidBody2D* bodies,
    int body_count,
    const BallContactManifold2D* contacts,
    int contact_count,
    BallRigidContactSolverConfig2D config,
    BallRigidContactPositionCorrectionSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));

    if (bodies == NULL ||
        body_count <= 0 ||
        contacts == NULL ||
        contact_count <= 0 ||
        config.position_iterations <= 0 ||
        config.position_iterations > 32 ||
        !isfinite(config.position_slop_m) ||
        config.position_slop_m < 0.0) {
        return false;
    }

    for (int i = 0; i < body_count; ++i) {
        if (!ball_rigid_body_validate(&bodies[i])) {
            return false;
        }
    }

    double remaining_depths[BALL_RIGID_CONTACT_SOLVER_MAX_CONTACTS_2D];
    bool corrected_contact_flags[BALL_RIGID_CONTACT_SOLVER_MAX_CONTACTS_2D];
    if (contact_count > BALL_RIGID_CONTACT_SOLVER_MAX_CONTACTS_2D) {
        return false;
    }

    for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
        const BallContactManifold2D* contact = &contacts[contact_index];
        if (!ball_contact_manifold_validate(contact)) {
            return false;
        }
        const int body_a_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_a_id);
        const int body_b_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_b_id);
        if (body_a_index < 0 ||
            body_b_index < 0 ||
            bodies[body_a_index].shape.kind != contact->shape_a_kind ||
            bodies[body_b_index].shape.kind != contact->shape_b_kind) {
            return false;
        }

        remaining_depths[contact_index] = contact->penetration_depth_m;
        corrected_contact_flags[contact_index] = false;
        out_summary->point_count += contact->contact_point_count;
        if (contact->penetration_depth_m > out_summary->max_depth_before_m) {
            out_summary->max_depth_before_m = contact->penetration_depth_m;
        }
    }

    for (int iteration = 0; iteration < config.position_iterations; ++iteration) {
        for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
            const BallContactManifold2D* contact = &contacts[contact_index];
            const double depth = remaining_depths[contact_index];
            if (depth <= config.position_slop_m + 0.000000001) {
                continue;
            }

            const int body_a_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_a_id);
            const int body_b_index = ball_rigid_contact_solver_find_body(bodies, body_count, contact->body_b_id);
            BallRigidBody2D* body_a = &bodies[body_a_index];
            BallRigidBody2D* body_b = &bodies[body_b_index];
            const double inverse_mass_sum = body_a->inverse_mass + body_b->inverse_mass;
            if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
                continue;
            }

            const double correction = depth - config.position_slop_m;
            const BallCollisionVec2 correction_vector =
                ball_rigid_contact_solver_vec2_scale(contact->normal_from_a_to_b, correction);
            body_a->position_m = ball_rigid_contact_solver_vec2_sub(
                body_a->position_m,
                ball_rigid_contact_solver_vec2_scale(correction_vector, body_a->inverse_mass / inverse_mass_sum));
            body_b->position_m = ball_rigid_contact_solver_vec2_add(
                body_b->position_m,
                ball_rigid_contact_solver_vec2_scale(correction_vector, body_b->inverse_mass / inverse_mass_sum));
            remaining_depths[contact_index] -= correction;
            out_summary->total_linear_correction_m += correction;
            ++out_summary->correction_events;
            if (!corrected_contact_flags[contact_index]) {
                corrected_contact_flags[contact_index] = true;
                ++out_summary->corrected_contacts;
            }
        }
    }

    for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
        if (remaining_depths[contact_index] > out_summary->max_depth_after_m) {
            out_summary->max_depth_after_m = remaining_depths[contact_index];
        }
    }

    out_summary->contact_count = contact_count;
    out_summary->position_iterations = config.position_iterations;
    out_summary->prepared_constraints = contact_count;
    out_summary->manual_velocity_edits = 0;
    out_summary->angular_position_edits = 0;
    out_summary->position_slop_m = config.position_slop_m;
    return true;
}
