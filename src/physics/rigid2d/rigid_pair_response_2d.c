// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_pair_response_2d.h"

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>

enum {
    BALL_RIGID_PAIR_CIRCLE_BODY_A_ID = 701,
    BALL_RIGID_PAIR_CIRCLE_BODY_B_ID = 702,
    BALL_RIGID_PAIR_SQUARE_BODY_A_ID = 711,
    BALL_RIGID_PAIR_SQUARE_BODY_B_ID = 712,
    BALL_RIGID_PAIR_HEX_BODY_A_ID = 721,
    BALL_RIGID_PAIR_HEX_BODY_B_ID = 722,
    BALL_RIGID_PAIR_COMPOUND_BODY_A_ID = 731,
    BALL_RIGID_PAIR_COMPOUND_BODY_B_ID = 732,
    BALL_RIGID_PAIR_COMPOUND_SELECTED_PART_INDEX = 2
};

static const BallCollisionVec2 BALL_RIGID_PAIR_HEX_VERTICES[6] = {
    {0.8660254037844386, -0.5},
    {0.8660254037844386, 0.5},
    {0.0, 1.0},
    {-0.8660254037844386, 0.5},
    {-0.8660254037844386, -0.5},
    {0.0, -1.0},
};

static double ball_rigid_pair_vec_dot(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.x + a.y * b.y;
}

static double ball_rigid_pair_vec_cross(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.y - a.y * b.x;
}

static double ball_rigid_pair_vec_length(BallCollisionVec2 v) {
    return sqrt(ball_rigid_pair_vec_dot(v, v));
}

static BallCollisionVec2 ball_rigid_pair_vec_sub(BallCollisionVec2 a, BallCollisionVec2 b) {
    return ball_collision_vec2(a.x - b.x, a.y - b.y);
}

static void ball_rigid_pair_init_dynamic_circle(
    BallRigidBody2D* out_body,
    int id,
    double radius_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg) {
    BallRigidBody2D body = {0};
    body.id = id;
    body.shape.kind = BALL_COLLISION_SHAPE_CIRCLE;
    body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
    body.shape.data.circle.radius_m = radius_m;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = 0.5 * mass_kg * radius_m * radius_m;
    body.inverse_inertia = 1.0 / body.inertia_kg_m2;
    body.material.restitution = 0.8;
    body.material.friction = 0.5;
    body.is_static = false;
    body.lock_rotation = false;
    *out_body = body;
}

static void ball_rigid_pair_init_dynamic_box(
    BallRigidBody2D* out_body,
    int id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg) {
    BallRigidBody2D body = {0};
    body.id = id;
    body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
    body.shape.data.box.half_width_m = half_width_m;
    body.shape.data.box.half_height_m = half_height_m;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = mass_kg * (half_width_m * half_width_m + half_height_m * half_height_m) / 3.0;
    body.inverse_inertia = 1.0 / body.inertia_kg_m2;
    body.material.restitution = 0.8;
    body.material.friction = 0.5;
    body.is_static = false;
    body.lock_rotation = false;
    *out_body = body;
}

static void ball_rigid_pair_init_dynamic_box_with_mass_properties(
    BallRigidBody2D* out_body,
    int id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 offset_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    double inertia_kg_m2) {
    BallRigidBody2D body = {0};
    body.id = id;
    body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    body.shape.offset_m = offset_m;
    body.shape.data.box.half_width_m = half_width_m;
    body.shape.data.box.half_height_m = half_height_m;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = inertia_kg_m2;
    body.inverse_inertia = 1.0 / inertia_kg_m2;
    body.material.restitution = 0.8;
    body.material.friction = 0.5;
    body.is_static = false;
    body.lock_rotation = false;
    *out_body = body;
}

static void ball_rigid_pair_init_dynamic_polygon(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg) {
    BallRigidBody2D body = {0};
    body.id = id;
    body.shape.kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
    body.shape.data.polygon.vertex_count = vertex_count;
    for (int i = 0; i < vertex_count && i < BALL_COLLISION_MAX_POLYGON_VERTICES; ++i) {
        body.shape.data.polygon.vertices[i] = vertices[i];
    }
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = ball_rigid_body_compute_polygon_inertia(mass_kg, vertices, vertex_count);
    body.inverse_inertia = 1.0 / body.inertia_kg_m2;
    body.material.restitution = 0.8;
    body.material.friction = 0.5;
    body.is_static = false;
    body.lock_rotation = false;
    *out_body = body;
}

static BallCollisionVec2 ball_rigid_pair_linear_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return ball_collision_vec2(0.0, 0.0);
    }
    return ball_collision_vec2(
        body->velocity_mps.x * body->mass_kg,
        body->velocity_mps.y * body->mass_kg);
}

static BallCollisionVec2 ball_rigid_pair_total_linear_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    const BallCollisionVec2 momentum_a = ball_rigid_pair_linear_momentum(body_a);
    const BallCollisionVec2 momentum_b = ball_rigid_pair_linear_momentum(body_b);
    return ball_collision_vec2(momentum_a.x + momentum_b.x, momentum_a.y + momentum_b.y);
}

static double ball_rigid_pair_body_angular_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const BallCollisionVec2 linear_momentum = ball_rigid_pair_linear_momentum(body);
    return ball_rigid_pair_vec_cross(body->position_m, linear_momentum) +
           body->inertia_kg_m2 * body->angular_velocity_radps;
}

static double ball_rigid_pair_total_angular_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return ball_rigid_pair_body_angular_momentum(body_a) +
           ball_rigid_pair_body_angular_momentum(body_b);
}

static double ball_rigid_pair_body_kinetic_energy(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const double linear_speed_sq = ball_rigid_pair_vec_dot(body->velocity_mps, body->velocity_mps);
    const double angular_speed = body->angular_velocity_radps;
    return 0.5 * body->mass_kg * linear_speed_sq +
           0.5 * body->inertia_kg_m2 * angular_speed * angular_speed;
}

static double ball_rigid_pair_total_kinetic_energy(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return ball_rigid_pair_body_kinetic_energy(body_a) +
           ball_rigid_pair_body_kinetic_energy(body_b);
}

static double ball_rigid_pair_shape_extent_along_normal(
    const BallRigidBody2D* body,
    BallCollisionVec2 normal) {
    if (body == NULL) {
        return 0.0;
    }
    switch (body->shape.kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return ball_rigid_pair_vec_dot(
                       ball_collision_geometry_rotate(body->shape.offset_m, body->angle_rad),
                       normal) +
                   body->shape.data.circle.radius_m;
        case BALL_COLLISION_SHAPE_BOX: {
            const BallCollisionVec2 rotated_offset =
                ball_collision_geometry_rotate(body->shape.offset_m, body->angle_rad);
            const BallCollisionVec2 local_x =
                ball_collision_geometry_rotate(ball_collision_vec2(1.0, 0.0), body->angle_rad);
            const BallCollisionVec2 local_y =
                ball_collision_geometry_rotate(ball_collision_vec2(0.0, 1.0), body->angle_rad);
            return ball_rigid_pair_vec_dot(rotated_offset, normal) +
                   fabs(ball_rigid_pair_vec_dot(local_x, normal)) * body->shape.data.box.half_width_m +
                   fabs(ball_rigid_pair_vec_dot(local_y, normal)) * body->shape.data.box.half_height_m;
        }
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            const int vertex_count = body->shape.data.polygon.vertex_count;
            if (vertex_count <= 0 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
                return 0.0;
            }
            double max_projection = ball_rigid_pair_vec_dot(
                ball_collision_geometry_transform_point(
                    body->shape.data.polygon.vertices[0],
                    body->shape.offset_m,
                    body->angle_rad),
                normal);
            for (int i = 1; i < vertex_count; ++i) {
                const double projection = ball_rigid_pair_vec_dot(
                    ball_collision_geometry_transform_point(
                        body->shape.data.polygon.vertices[i],
                        body->shape.offset_m,
                        body->angle_rad),
                    normal);
                if (projection > max_projection) {
                    max_projection = projection;
                }
            }
            return max_projection;
        }
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return 0.0;
    }
}

static double ball_rigid_pair_post_separation_along_contact_normal(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* contact) {
    if (body_a == NULL || body_b == NULL || contact == NULL) {
        return 0.0;
    }
    const BallCollisionVec2 center_delta = ball_rigid_pair_vec_sub(body_b->position_m, body_a->position_m);
    const double center_distance_along_normal = ball_rigid_pair_vec_dot(
        center_delta,
        contact->normal_from_a_to_b);
    return center_distance_along_normal -
           ball_rigid_pair_shape_extent_along_normal(body_a, contact->normal_from_a_to_b) -
           ball_rigid_pair_shape_extent_along_normal(
               body_b,
               ball_collision_vec2(-contact->normal_from_a_to_b.x, -contact->normal_from_a_to_b.y));
}

static void ball_rigid_pair_finalize_metrics(BallRigidPairResponseSummary2D* summary) {
    summary->linear_momentum_pre_kg_mps = ball_rigid_pair_total_linear_momentum(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->linear_momentum_post_kg_mps = ball_rigid_pair_total_linear_momentum(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->linear_momentum_drift_kg_mps = ball_rigid_pair_vec_length(ball_rigid_pair_vec_sub(
        summary->linear_momentum_post_kg_mps,
        summary->linear_momentum_pre_kg_mps));

    summary->angular_momentum_pre_kg_m2ps = ball_rigid_pair_total_angular_momentum(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->angular_momentum_post_kg_m2ps = ball_rigid_pair_total_angular_momentum(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->angular_momentum_drift_kg_m2ps = fabs(
        summary->angular_momentum_post_kg_m2ps - summary->angular_momentum_pre_kg_m2ps);

    summary->kinetic_energy_pre_j = ball_rigid_pair_total_kinetic_energy(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->kinetic_energy_post_j = ball_rigid_pair_total_kinetic_energy(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->kinetic_energy_ratio = summary->kinetic_energy_pre_j > 0.0 ?
        summary->kinetic_energy_post_j / summary->kinetic_energy_pre_j :
        0.0;

    const BallCollisionVec2 relative_velocity_post = ball_collision_vec2(
        summary->body_b_post.velocity_mps.x - summary->body_a_post.velocity_mps.x,
        summary->body_b_post.velocity_mps.y - summary->body_a_post.velocity_mps.y);
    summary->normal_speed_after_mps = ball_rigid_pair_vec_dot(
        relative_velocity_post,
        summary->contact.normal_from_a_to_b);
    summary->restitution_measured = summary->solver_result.normal_speed_before_mps < 0.0 ?
        summary->normal_speed_after_mps / -summary->solver_result.normal_speed_before_mps :
        0.0;
    summary->post_separation_m = ball_rigid_pair_post_separation_along_contact_normal(
        &summary->body_a_post,
        &summary->body_b_post,
        &summary->contact);
    summary->penetration_reduced = -summary->post_separation_m < summary->contact.penetration_depth_m;
    summary->separating_velocity = summary->normal_speed_after_mps > 0.0;
    summary->linear_momentum_within_tolerance =
        summary->linear_momentum_drift_kg_mps <= summary->tolerances.linear_momentum_tolerance_kg_mps;
    summary->angular_momentum_within_tolerance =
        summary->angular_momentum_drift_kg_m2ps <= summary->tolerances.angular_momentum_tolerance_kg_m2ps;
    summary->kinetic_energy_within_tolerance =
        summary->kinetic_energy_ratio >= summary->tolerances.energy_ratio_min &&
        summary->kinetic_energy_ratio <= summary->tolerances.energy_ratio_max;
}

BallRigidPairResponseTolerances2D ball_rigid_pair_response_tolerances_default(void) {
    BallRigidPairResponseTolerances2D tolerances;
    tolerances.linear_momentum_tolerance_kg_mps = 0.000001;
    tolerances.angular_momentum_tolerance_kg_m2ps = 0.000001;
    tolerances.energy_ratio_min = 0.999999;
    tolerances.energy_ratio_max = 1.000001;
    tolerances.separation_slop_m = 0.000001;
    return tolerances;
}

bool ball_rigid_pair_circle_response_summary_init(BallRigidPairCircleResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidPairCircleResponseSummary2D summary = {0};
    BallRigidBody2D body_a_pre = {0};
    BallRigidBody2D body_b_pre = {0};
    BallContactManifold2D contact = ball_contact_manifold_zero();

    *out_summary = summary;
    summary.fixture_name = "rigid_pair_circle_head_on_equal_mass_v1";
    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    ball_rigid_pair_init_dynamic_circle(
        &body_a_pre,
        BALL_RIGID_PAIR_CIRCLE_BODY_A_ID,
        0.5,
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        1.0);
    ball_rigid_pair_init_dynamic_circle(
        &body_b_pre,
        BALL_RIGID_PAIR_CIRCLE_BODY_B_ID,
        0.5,
        ball_collision_vec2(0.5, 0.0),
        ball_collision_vec2(-1.0, 0.0),
        1.0);

    const int contact_count = ball_contact_circle_circle(
        body_a_pre.id,
        body_b_pre.id,
        body_a_pre.position_m,
        body_a_pre.shape.data.circle.radius_m,
        body_b_pre.position_m,
        body_b_pre.shape.data.circle.radius_m,
        &contact);
    if (contact_count != 1) {
        return false;
    }

    summary.body_a_pre = body_a_pre;
    summary.body_b_pre = body_b_pre;
    summary.contact = contact;
    summary.body_a_post = body_a_pre;
    summary.body_b_post = body_b_pre;
    if (!ball_rigid_solver_apply_contact(
            &summary.body_a_post,
            &summary.body_b_post,
            &summary.contact,
            summary.solver_config,
            &summary.solver_result)) {
        return false;
    }

    ball_rigid_pair_finalize_metrics(&summary);

    *out_summary = summary;

    return true;
}

bool ball_rigid_pair_square_response_summary_init(BallRigidPairSquareResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidPairSquareResponseSummary2D summary = {0};
    BallRigidBody2D body_a_pre = {0};
    BallRigidBody2D body_b_pre = {0};
    BallContactManifold2D contact = ball_contact_manifold_zero();

    *out_summary = summary;
    summary.fixture_name = "rigid_pair_square_head_on_equal_mass_v1";
    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    ball_rigid_pair_init_dynamic_box(
        &body_a_pre,
        BALL_RIGID_PAIR_SQUARE_BODY_A_ID,
        0.5,
        0.5,
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        1.0);
    ball_rigid_pair_init_dynamic_box(
        &body_b_pre,
        BALL_RIGID_PAIR_SQUARE_BODY_B_ID,
        0.5,
        0.5,
        ball_collision_vec2(0.5, 0.0),
        ball_collision_vec2(-1.0, 0.0),
        1.0);

    const int contact_count = ball_contact_box_box_axis_aligned(
        body_a_pre.id,
        body_b_pre.id,
        body_a_pre.position_m,
        body_a_pre.shape.data.box.half_width_m,
        body_a_pre.shape.data.box.half_height_m,
        body_b_pre.position_m,
        body_b_pre.shape.data.box.half_width_m,
        body_b_pre.shape.data.box.half_height_m,
        &contact);
    if (contact_count != 1) {
        return false;
    }

    summary.body_a_pre = body_a_pre;
    summary.body_b_pre = body_b_pre;
    summary.contact = contact;
    summary.body_a_post = body_a_pre;
    summary.body_b_post = body_b_pre;
    if (!ball_rigid_solver_apply_contact(
            &summary.body_a_post,
            &summary.body_b_post,
            &summary.contact,
            summary.solver_config,
            &summary.solver_result)) {
        return false;
    }

    ball_rigid_pair_finalize_metrics(&summary);
    *out_summary = summary;
    return true;
}

bool ball_rigid_pair_hex_response_summary_init(BallRigidPairHexResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidPairHexResponseSummary2D summary = {0};
    BallRigidBody2D body_a_pre = {0};
    BallRigidBody2D body_b_pre = {0};
    BallContactManifold2D contact = ball_contact_manifold_zero();

    *out_summary = summary;
    summary.fixture_name = "rigid_pair_hex_head_on_equal_mass_v1";
    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    ball_rigid_pair_init_dynamic_polygon(
        &body_a_pre,
        BALL_RIGID_PAIR_HEX_BODY_A_ID,
        BALL_RIGID_PAIR_HEX_VERTICES,
        6,
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        1.0);
    ball_rigid_pair_init_dynamic_polygon(
        &body_b_pre,
        BALL_RIGID_PAIR_HEX_BODY_B_ID,
        BALL_RIGID_PAIR_HEX_VERTICES,
        6,
        ball_collision_vec2(1.2320508075688772, 0.0),
        ball_collision_vec2(-1.0, 0.0),
        1.0);

    const int contact_count = ball_contact_convex_polygon_polygon(
        body_a_pre.id,
        body_b_pre.id,
        body_a_pre.shape.data.polygon.vertices,
        body_a_pre.shape.data.polygon.vertex_count,
        body_a_pre.position_m,
        body_a_pre.angle_rad,
        body_b_pre.shape.data.polygon.vertices,
        body_b_pre.shape.data.polygon.vertex_count,
        body_b_pre.position_m,
        body_b_pre.angle_rad,
        &contact);
    if (contact_count != 1) {
        return false;
    }

    summary.body_a_pre = body_a_pre;
    summary.body_b_pre = body_b_pre;
    summary.contact = contact;
    summary.body_a_post = body_a_pre;
    summary.body_b_post = body_b_pre;
    if (!ball_rigid_solver_apply_contact(
            &summary.body_a_post,
            &summary.body_b_post,
            &summary.contact,
            summary.solver_config,
            &summary.solver_result)) {
        return false;
    }

    ball_rigid_pair_finalize_metrics(&summary);
    *out_summary = summary;
    return true;
}

bool ball_rigid_pair_compound_response_summary_init(BallRigidPairCompoundResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidPairCompoundResponseSummary2D summary = {0};
    BallCollisionCompoundShape2D compound = ball_collision_compound_shape_zero();
    BallCollisionCompoundMassProperties2D mass_properties = {0};
    BallRigidBody2D body_a_pre = {0};
    BallRigidBody2D body_b_pre = {0};
    BallContactManifold2D contact = ball_contact_manifold_zero();

    *out_summary = summary;
    summary.fixture_name = "rigid_pair_compound_control_box_part_head_on_equal_mass_v1";
    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    if (!ball_collision_compound_shape_tumbler_fixture(&compound) ||
        !ball_collision_compound_shape_compute_mass_properties(&compound, 1.0, &mass_properties) ||
        compound.part_count <= BALL_RIGID_PAIR_COMPOUND_SELECTED_PART_INDEX ||
        compound.parts[BALL_RIGID_PAIR_COMPOUND_SELECTED_PART_INDEX].shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return false;
    }

    const BallCollisionShape2D selected_part =
        compound.parts[BALL_RIGID_PAIR_COMPOUND_SELECTED_PART_INDEX].shape;
    const double square_half_extent_m = selected_part.data.box.half_height_m;
    const BallCollisionVec2 selected_part_center_m = selected_part.offset_m;
    const BallCollisionVec2 square_position_m = ball_collision_vec2(
        selected_part_center_m.x +
            selected_part.data.box.half_width_m +
            square_half_extent_m -
            0.100,
        0.0);
    const double square_inertia_kg_m2 = ball_rigid_body_compute_box_inertia(
        mass_properties.total_mass_kg,
        square_half_extent_m,
        square_half_extent_m);

    ball_rigid_pair_init_dynamic_box_with_mass_properties(
        &body_a_pre,
        BALL_RIGID_PAIR_COMPOUND_BODY_A_ID,
        selected_part.data.box.half_width_m,
        selected_part.data.box.half_height_m,
        selected_part.offset_m,
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        mass_properties.total_mass_kg,
        mass_properties.inertia_kg_m2);
    ball_rigid_pair_init_dynamic_box_with_mass_properties(
        &body_b_pre,
        BALL_RIGID_PAIR_COMPOUND_BODY_B_ID,
        square_half_extent_m,
        square_half_extent_m,
        ball_collision_vec2(0.0, 0.0),
        square_position_m,
        ball_collision_vec2(-1.0, 0.0),
        mass_properties.total_mass_kg,
        square_inertia_kg_m2);

    const int contact_count = ball_contact_box_box_axis_aligned(
        body_a_pre.id,
        body_b_pre.id,
        ball_collision_geometry_transform_point(
            selected_part.offset_m,
            body_a_pre.position_m,
            body_a_pre.angle_rad),
        selected_part.data.box.half_width_m,
        selected_part.data.box.half_height_m,
        body_b_pre.position_m,
        body_b_pre.shape.data.box.half_width_m,
        body_b_pre.shape.data.box.half_height_m,
        &contact);
    if (contact_count != 1) {
        return false;
    }

    summary.has_compound_context = true;
    summary.compound_body_id = body_a_pre.id;
    summary.compound_part_count = compound.part_count;
    summary.selected_part_index = BALL_RIGID_PAIR_COMPOUND_SELECTED_PART_INDEX;
    summary.selected_part_shape_kind = selected_part.kind;
    summary.compound_center_of_mass_local_m = mass_properties.center_of_mass_m;
    summary.compound_area_m2 = mass_properties.total_area_m2;
    summary.compound_mass_kg = mass_properties.total_mass_kg;
    summary.compound_inertia_kg_m2 = mass_properties.inertia_kg_m2;
    summary.body_a_pre = body_a_pre;
    summary.body_b_pre = body_b_pre;
    summary.contact = contact;
    summary.body_a_post = body_a_pre;
    summary.body_b_post = body_b_pre;
    if (!ball_rigid_solver_apply_contact(
            &summary.body_a_post,
            &summary.body_b_post,
            &summary.contact,
            summary.solver_config,
            &summary.solver_result)) {
        return false;
    }

    ball_rigid_pair_finalize_metrics(&summary);
    *out_summary = summary;
    return true;
}

static bool ball_rigid_pair_response_write_summary_named(
    const BallRigidPairResponseSummary2D* summary,
    const char* summary_name,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        summary_name == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->fixture_name == NULL) {
        return false;
    }

    char contact_summary[512];
    char solver_summary[512];
    char compound_summary[512];
    compound_summary[0] = '\0';
    if (!ball_contact_manifold_write_summary(&summary->contact, contact_summary, sizeof(contact_summary)) ||
        !ball_rigid_solver_result_write_summary(
            &summary->solver_result,
            summary->body_a_post.id,
            summary->body_b_post.id,
            solver_summary,
            sizeof(solver_summary))) {
        return false;
    }
    if (summary->has_compound_context) {
        const int compound_written = snprintf(
            compound_summary,
            sizeof(compound_summary),
            "pair_compound body=%d parts=%d selected_part=%d selected_shape=%s center_of_mass_local=(%.3f,%.3f)m area=%.3fm2 mass=%.3fkg inertia=%.3fkg_m2\n",
            summary->compound_body_id,
            summary->compound_part_count,
            summary->selected_part_index,
            ball_collision_shape_kind_name(summary->selected_part_shape_kind),
            summary->compound_center_of_mass_local_m.x,
            summary->compound_center_of_mass_local_m.y,
            summary->compound_area_m2,
            summary->compound_mass_kg,
            summary->compound_inertia_kg_m2);
        if (compound_written < 0 || (size_t)compound_written >= sizeof(compound_summary)) {
            return false;
        }
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "%s fixture=%s bodies=%d/%d restitution=%.3f correction_percent=%.3f friction=%d tolerance_linear_momentum=%.6f tolerance_angular_momentum=%.6f energy_ratio_min=%.6f energy_ratio_max=%.6f separation_slop=%.6fm\n"
        "pair_pre body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2 body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2\n"
        "%s"
        "pair_contact %s\n"
        "pair_solve %s\n"
        "pair_post body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "pair_metrics linear_momentum_pre=(%.3f,%.3f)kg_mps linear_momentum_post=(%.3f,%.3f)kg_mps drift=%.6fkg_mps angular_momentum_pre=%.3fkg_m2ps angular_momentum_post=%.3fkg_m2ps drift=%.6fkg_m2ps kinetic_energy_pre=%.3fJ kinetic_energy_post=%.3fJ ratio=%.6f normal_speed_before=%.3fm/s normal_speed_after=%.3fm/s restitution_measured=%.3f post_separation=%.3fm\n"
        "pair_flags impulse_applied=%d penetration_reduced=%d separating_velocity=%d linear_momentum_within_tolerance=%d angular_momentum_within_tolerance=%d energy_within_tolerance=%d runtime_behavior=summary_only",
        summary_name,
        summary->fixture_name,
        summary->body_a_pre.id,
        summary->body_b_pre.id,
        summary->solver_config.restitution,
        summary->solver_config.positional_correction_percent,
        summary->solver_config.enable_friction ? 1 : 0,
        summary->tolerances.linear_momentum_tolerance_kg_mps,
        summary->tolerances.angular_momentum_tolerance_kg_m2ps,
        summary->tolerances.energy_ratio_min,
        summary->tolerances.energy_ratio_max,
        summary->tolerances.separation_slop_m,
        summary->body_a_pre.position_m.x,
        summary->body_a_pre.position_m.y,
        summary->body_a_pre.velocity_mps.x,
        summary->body_a_pre.velocity_mps.y,
        summary->body_a_pre.angle_rad,
        summary->body_a_pre.angular_velocity_radps,
        summary->body_a_pre.mass_kg,
        summary->body_a_pre.inertia_kg_m2,
        summary->body_b_pre.position_m.x,
        summary->body_b_pre.position_m.y,
        summary->body_b_pre.velocity_mps.x,
        summary->body_b_pre.velocity_mps.y,
        summary->body_b_pre.angle_rad,
        summary->body_b_pre.angular_velocity_radps,
        summary->body_b_pre.mass_kg,
        summary->body_b_pre.inertia_kg_m2,
        compound_summary,
        contact_summary,
        solver_summary,
        summary->body_a_post.position_m.x,
        summary->body_a_post.position_m.y,
        summary->body_a_post.velocity_mps.x,
        summary->body_a_post.velocity_mps.y,
        summary->body_a_post.angle_rad,
        summary->body_a_post.angular_velocity_radps,
        summary->body_b_post.position_m.x,
        summary->body_b_post.position_m.y,
        summary->body_b_post.velocity_mps.x,
        summary->body_b_post.velocity_mps.y,
        summary->body_b_post.angle_rad,
        summary->body_b_post.angular_velocity_radps,
        summary->linear_momentum_pre_kg_mps.x,
        summary->linear_momentum_pre_kg_mps.y,
        summary->linear_momentum_post_kg_mps.x,
        summary->linear_momentum_post_kg_mps.y,
        summary->linear_momentum_drift_kg_mps,
        summary->angular_momentum_pre_kg_m2ps,
        summary->angular_momentum_post_kg_m2ps,
        summary->angular_momentum_drift_kg_m2ps,
        summary->kinetic_energy_pre_j,
        summary->kinetic_energy_post_j,
        summary->kinetic_energy_ratio,
        summary->solver_result.normal_speed_before_mps,
        summary->normal_speed_after_mps,
        summary->restitution_measured,
        summary->post_separation_m,
        summary->solver_result.impulse_applied ? 1 : 0,
        summary->penetration_reduced ? 1 : 0,
        summary->separating_velocity ? 1 : 0,
        summary->linear_momentum_within_tolerance ? 1 : 0,
        summary->angular_momentum_within_tolerance ? 1 : 0,
        summary->kinetic_energy_within_tolerance ? 1 : 0);

    return written > 0 && (size_t)written < buffer_size;
}

bool ball_rigid_pair_circle_response_write_summary(
    const BallRigidPairCircleResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    return ball_rigid_pair_response_write_summary_named(
        summary,
        "rigid_pair_circle_response",
        buffer,
        buffer_size);
}

bool ball_rigid_pair_square_response_write_summary(
    const BallRigidPairSquareResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    return ball_rigid_pair_response_write_summary_named(
        summary,
        "rigid_pair_square_response",
        buffer,
        buffer_size);
}

bool ball_rigid_pair_hex_response_write_summary(
    const BallRigidPairHexResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    return ball_rigid_pair_response_write_summary_named(
        summary,
        "rigid_pair_hex_response",
        buffer,
        buffer_size);
}

bool ball_rigid_pair_compound_response_write_summary(
    const BallRigidPairCompoundResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    return ball_rigid_pair_response_write_summary_named(
        summary,
        "rigid_pair_compound_response",
        buffer,
        buffer_size);
}
