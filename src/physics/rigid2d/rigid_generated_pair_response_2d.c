// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_generated_pair_response_2d.h"

#include "physics/rigid2d/rigid_generated_pair_internal_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_rigid_generated_pair_valid_contact_summary(
    const BallRigidGeneratedPairContactSummary2D* summary) {
    return summary != NULL &&
           ball_rigid_generated_pair_fixture_summary_valid(&summary->fixture_summary) &&
           summary->selected_part_index >= 0 &&
           summary->selected_part_index < summary->fixture_summary.compound_shape.part_count &&
           summary->selected_part_shape_kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
           summary->contact_count == 1 &&
           ball_contact_manifold_validate(&summary->contact);
}

static void ball_rigid_generated_pair_box_vertices(
    double half_width_m,
    double half_height_m,
    BallCollisionVec2* out_vertices) {
    out_vertices[0] = ball_collision_vec2(-half_width_m, -half_height_m);
    out_vertices[1] = ball_collision_vec2(half_width_m, -half_height_m);
    out_vertices[2] = ball_collision_vec2(half_width_m, half_height_m);
    out_vertices[3] = ball_collision_vec2(-half_width_m, half_height_m);
}

static double ball_rigid_generated_pair_vec_dot(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.x + a.y * b.y;
}

static double ball_rigid_generated_pair_vec_cross(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.y - a.y * b.x;
}

static double ball_rigid_generated_pair_vec_length(BallCollisionVec2 value) {
    return sqrt(ball_rigid_generated_pair_vec_dot(value, value));
}

static double ball_rigid_generated_pair_polygon_max_x(const BallCollisionShape2D* shape) {
    if (shape == NULL ||
        shape->kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON ||
        shape->data.polygon.vertex_count <= 0) {
        return 0.0;
    }

    double max_x = shape->data.polygon.vertices[0].x;
    for (int i = 1; i < shape->data.polygon.vertex_count; ++i) {
        if (shape->data.polygon.vertices[i].x > max_x) {
            max_x = shape->data.polygon.vertices[i].x;
        }
    }
    return max_x;
}

static BallCollisionVec2 ball_rigid_generated_pair_vec_sub(BallCollisionVec2 a, BallCollisionVec2 b) {
    return ball_collision_vec2(a.x - b.x, a.y - b.y);
}

static BallCollisionVec2 ball_rigid_generated_pair_linear_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return ball_collision_vec2(0.0, 0.0);
    }
    return ball_collision_vec2(body->velocity_mps.x * body->mass_kg, body->velocity_mps.y * body->mass_kg);
}

static BallCollisionVec2 ball_rigid_generated_pair_total_linear_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    const BallCollisionVec2 momentum_a = ball_rigid_generated_pair_linear_momentum(body_a);
    const BallCollisionVec2 momentum_b = ball_rigid_generated_pair_linear_momentum(body_b);
    return ball_collision_vec2(momentum_a.x + momentum_b.x, momentum_a.y + momentum_b.y);
}

static double ball_rigid_generated_pair_body_angular_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const BallCollisionVec2 linear_momentum = ball_rigid_generated_pair_linear_momentum(body);
    return ball_rigid_generated_pair_vec_cross(body->position_m, linear_momentum) +
           body->inertia_kg_m2 * body->angular_velocity_radps;
}

static double ball_rigid_generated_pair_total_angular_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return ball_rigid_generated_pair_body_angular_momentum(body_a) +
           ball_rigid_generated_pair_body_angular_momentum(body_b);
}

static double ball_rigid_generated_pair_body_kinetic_energy(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const double speed_sq = ball_rigid_generated_pair_vec_dot(body->velocity_mps, body->velocity_mps);
    return 0.5 * body->mass_kg * speed_sq +
           0.5 * body->inertia_kg_m2 * body->angular_velocity_radps * body->angular_velocity_radps;
}

static double ball_rigid_generated_pair_total_kinetic_energy(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return ball_rigid_generated_pair_body_kinetic_energy(body_a) +
           ball_rigid_generated_pair_body_kinetic_energy(body_b);
}

static double ball_rigid_generated_pair_shape_extent_along_normal(
    const BallRigidBody2D* body,
    BallCollisionVec2 normal) {
    if (body == NULL) {
        return 0.0;
    }
    switch (body->shape.kind) {
        case BALL_COLLISION_SHAPE_BOX: {
            const BallCollisionVec2 local_x =
                ball_collision_geometry_rotate(ball_collision_vec2(1.0, 0.0), body->angle_rad);
            const BallCollisionVec2 local_y =
                ball_collision_geometry_rotate(ball_collision_vec2(0.0, 1.0), body->angle_rad);
            return fabs(ball_rigid_generated_pair_vec_dot(local_x, normal)) * body->shape.data.box.half_width_m +
                   fabs(ball_rigid_generated_pair_vec_dot(local_y, normal)) * body->shape.data.box.half_height_m;
        }
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            const int vertex_count = body->shape.data.polygon.vertex_count;
            if (vertex_count <= 0 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
                return 0.0;
            }
            double max_projection = ball_rigid_generated_pair_vec_dot(
                body->shape.data.polygon.vertices[0],
                normal);
            for (int i = 1; i < vertex_count; ++i) {
                const double projection = ball_rigid_generated_pair_vec_dot(
                    body->shape.data.polygon.vertices[i],
                    normal);
                if (projection > max_projection) {
                    max_projection = projection;
                }
            }
            return max_projection;
        }
        case BALL_COLLISION_SHAPE_CIRCLE:
            return body->shape.data.circle.radius_m;
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return 0.0;
    }
}

static double ball_rigid_generated_pair_post_separation_along_contact_normal(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* contact) {
    if (body_a == NULL || body_b == NULL || contact == NULL) {
        return 0.0;
    }
    const BallCollisionVec2 center_delta = ball_rigid_generated_pair_vec_sub(body_b->position_m, body_a->position_m);
    const double center_distance_along_normal = ball_rigid_generated_pair_vec_dot(
        center_delta,
        contact->normal_from_a_to_b);
    return center_distance_along_normal -
           ball_rigid_generated_pair_shape_extent_along_normal(body_a, contact->normal_from_a_to_b) -
           ball_rigid_generated_pair_shape_extent_along_normal(
               body_b,
               ball_collision_vec2(-contact->normal_from_a_to_b.x, -contact->normal_from_a_to_b.y));
}

static bool ball_rigid_generated_pair_init_response_body_a(
    const BallRigidGeneratedPairContactSummary2D* contact_summary,
    BallRigidBody2D* out_body) {
    if (contact_summary == NULL || out_body == NULL) {
        return false;
    }
    const BallCollisionShape2D selected_part =
        contact_summary->fixture_summary.compound_shape.parts[contact_summary->selected_part_index].shape;
    BallRigidBody2D body = {0};
    body.id = contact_summary->fixture_summary.body_a.body_id;
    body.shape = selected_part;
    body.position_m = contact_summary->contact_pose_body_a_position_m;
    body.velocity_mps = contact_summary->fixture_summary.body_a.velocity_mps;
    body.angle_rad = contact_summary->contact_pose_body_a_angle_rad;
    body.angular_velocity_radps = contact_summary->fixture_summary.body_a.angular_velocity_radps;
    body.mass_kg = contact_summary->fixture_summary.compound_mass.total_mass_kg;
    body.inverse_mass = contact_summary->fixture_summary.compound_mass.inverse_mass;
    body.inertia_kg_m2 = contact_summary->fixture_summary.compound_mass.inertia_kg_m2;
    body.inverse_inertia = contact_summary->fixture_summary.compound_mass.inverse_inertia;
    body.material = ball_rigid_body_material(
        contact_summary->fixture_summary.restitution,
        contact_summary->fixture_summary.friction);
    body.is_static = false;
    body.lock_rotation = false;
    if (!ball_rigid_body_validate(&body)) {
        return false;
    }
    *out_body = body;
    return true;
}

static bool ball_rigid_generated_pair_init_response_body_b(
    const BallRigidGeneratedPairContactSummary2D* contact_summary,
    BallRigidBody2D* out_body) {
    if (contact_summary == NULL || out_body == NULL) {
        return false;
    }
    BallRigidBody2D body = {0};
    BallCollisionVec2 box_vertices[4];
    ball_rigid_generated_pair_box_vertices(
        contact_summary->fixture_summary.body_b.half_width_m,
        contact_summary->fixture_summary.body_b.half_height_m,
        box_vertices);
    body.id = contact_summary->fixture_summary.body_b.body_id;
    body.shape = ball_collision_shape_convex_polygon(box_vertices, 4);
    body.position_m = contact_summary->contact_pose_body_b_position_m;
    body.velocity_mps = contact_summary->fixture_summary.body_b.velocity_mps;
    body.angle_rad = contact_summary->contact_pose_body_b_angle_rad;
    body.angular_velocity_radps = contact_summary->fixture_summary.body_b.angular_velocity_radps;
    body.mass_kg = contact_summary->fixture_summary.body_b.mass_kg;
    body.inverse_mass = contact_summary->fixture_summary.body_b.inverse_mass;
    body.inertia_kg_m2 = contact_summary->fixture_summary.body_b.inertia_kg_m2;
    body.inverse_inertia = contact_summary->fixture_summary.body_b.inverse_inertia;
    body.material = ball_rigid_body_material(
        contact_summary->fixture_summary.restitution,
        contact_summary->fixture_summary.friction);
    body.is_static = false;
    body.lock_rotation = false;
    if (!ball_rigid_body_validate(&body)) {
        return false;
    }
    *out_body = body;
    return true;
}

static void ball_rigid_generated_pair_finalize_response_metrics(
    BallRigidGeneratedPairResponseSummary2D* summary) {
    summary->linear_momentum_pre_kg_mps = ball_rigid_generated_pair_total_linear_momentum(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->linear_momentum_post_kg_mps = ball_rigid_generated_pair_total_linear_momentum(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->linear_momentum_drift_kg_mps = ball_rigid_generated_pair_vec_length(
        ball_rigid_generated_pair_vec_sub(
            summary->linear_momentum_post_kg_mps,
            summary->linear_momentum_pre_kg_mps));
    summary->angular_momentum_pre_kg_m2ps = ball_rigid_generated_pair_total_angular_momentum(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->angular_momentum_post_kg_m2ps = ball_rigid_generated_pair_total_angular_momentum(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->angular_momentum_drift_kg_m2ps = fabs(
        summary->angular_momentum_post_kg_m2ps - summary->angular_momentum_pre_kg_m2ps);
    summary->kinetic_energy_pre_j = ball_rigid_generated_pair_total_kinetic_energy(
        &summary->body_a_pre,
        &summary->body_b_pre);
    summary->kinetic_energy_post_j = ball_rigid_generated_pair_total_kinetic_energy(
        &summary->body_a_post,
        &summary->body_b_post);
    summary->kinetic_energy_ratio = summary->kinetic_energy_pre_j > 0.0 ?
        summary->kinetic_energy_post_j / summary->kinetic_energy_pre_j :
        0.0;

    const BallCollisionVec2 relative_velocity_post = ball_collision_vec2(
        summary->body_b_post.velocity_mps.x - summary->body_a_post.velocity_mps.x,
        summary->body_b_post.velocity_mps.y - summary->body_a_post.velocity_mps.y);
    summary->normal_speed_after_mps = ball_rigid_generated_pair_vec_dot(
        relative_velocity_post,
        summary->contact_summary.contact.normal_from_a_to_b);
    summary->restitution_measured = summary->solver_result.normal_speed_before_mps < 0.0 ?
        summary->normal_speed_after_mps / -summary->solver_result.normal_speed_before_mps :
        0.0;
    summary->post_separation_m = ball_rigid_generated_pair_post_separation_along_contact_normal(
        &summary->body_a_post,
        &summary->body_b_post,
        &summary->contact_summary.contact);
    summary->penetration_reduced =
        -summary->post_separation_m < summary->contact_summary.contact.penetration_depth_m;
    summary->separating_velocity = summary->normal_speed_after_mps > 0.0;
    summary->linear_momentum_within_tolerance =
        summary->linear_momentum_drift_kg_mps <= summary->tolerances.linear_momentum_tolerance_kg_mps;
    summary->angular_momentum_within_tolerance =
        summary->angular_momentum_drift_kg_m2ps <= summary->tolerances.angular_momentum_tolerance_kg_m2ps;
    summary->kinetic_energy_within_tolerance =
        summary->kinetic_energy_ratio >= summary->tolerances.energy_ratio_min &&
        summary->kinetic_energy_ratio <= summary->tolerances.energy_ratio_max;
}

static bool ball_rigid_generated_pair_contact_summary_init_descriptor(
    const char* set_name,
    const BallRigidGeneratedPairDescriptor2D* descriptor,
    BallRigidGeneratedPairContactSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidGeneratedPairContactSummary2D summary = {0};
    if (!ball_rigid_generated_pair_fixture_summary_init_descriptor(set_name, descriptor, &summary.fixture_summary)) {
        return false;
    }

    const BallCollisionCompoundShape2D* compound_shape = &summary.fixture_summary.compound_shape;
    if (descriptor->selected_part_index < 0 ||
        compound_shape->part_count <= descriptor->selected_part_index) {
        return false;
    }

    const BallCollisionShape2D* selected_part =
        &compound_shape->parts[descriptor->selected_part_index].shape;
    if (selected_part->kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        return false;
    }

    BallCollisionVec2 box_vertices[4];
    ball_rigid_generated_pair_box_vertices(
        summary.fixture_summary.body_b.half_width_m,
        summary.fixture_summary.body_b.half_height_m,
        box_vertices);

    summary.selected_part_index = descriptor->selected_part_index;
    summary.selected_part_shape_kind = selected_part->kind;
    summary.contact_pose_body_a_position_m = ball_collision_vec2(0.000, 0.000);
    summary.contact_pose_body_b_position_m = ball_collision_vec2(
        ball_rigid_generated_pair_polygon_max_x(selected_part) +
            summary.fixture_summary.body_b.half_width_m -
            0.150,
        0.000);
    summary.contact_pose_body_a_angle_rad = 0.000;
    summary.contact_pose_body_b_angle_rad = 0.000;

    const int contact_count = ball_contact_convex_polygon_polygon(
        summary.fixture_summary.body_a.body_id,
        summary.fixture_summary.body_b.body_id,
        selected_part->data.polygon.vertices,
        selected_part->data.polygon.vertex_count,
        summary.contact_pose_body_a_position_m,
        summary.contact_pose_body_a_angle_rad,
        box_vertices,
        4,
        summary.contact_pose_body_b_position_m,
        summary.contact_pose_body_b_angle_rad,
        &summary.contact);
    if (contact_count < 0) {
        return false;
    }

    summary.contact_count = contact_count;
    *out_summary = summary;
    return true;
}

bool ball_rigid_generated_pair_contact_summary_init(
    const char* set_name,
    BallRigidGeneratedPairContactSummary2D* out_summary) {
    return ball_rigid_generated_pair_contact_summary_init_descriptor(
        set_name,
        ball_rigid_generated_pair_descriptor_at(0),
        out_summary);
}

bool ball_rigid_generated_pair_curated_contact_summary_init(
    const char* set_name,
    BallRigidGeneratedPairCuratedContactSummary2D* out_summary) {
    if (out_summary == NULL ||
        set_name == NULL ||
        strcmp(set_name, ball_rigid_generated_pair_set_name()) != 0 ||
        ball_rigid_generated_pair_descriptor_count() > BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX) {
        return false;
    }

    BallRigidGeneratedPairCuratedContactSummary2D summary = {0};
    summary.set_name = ball_rigid_generated_pair_set_name();
    summary.contact_summary_count = ball_rigid_generated_pair_descriptor_count();
    for (int i = 0; i < summary.contact_summary_count; ++i) {
        if (!ball_rigid_generated_pair_contact_summary_init_descriptor(
                set_name,
                ball_rigid_generated_pair_descriptor_at(i),
                &summary.contacts[i])) {
            return false;
        }
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_generated_pair_contact_write_summary(
    const BallRigidGeneratedPairContactSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid_generated_pair_valid_contact_summary(summary) ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    char contact_summary[256];
    if (!ball_contact_manifold_write_summary(&summary->contact, contact_summary, sizeof(contact_summary))) {
        return false;
    }

    const BallCollisionShape2D* selected_part =
        &summary->fixture_summary.compound_shape.parts[summary->selected_part_index].shape;
    const int written = snprintf(
        buffer,
        buffer_size,
        "generated_pair_contact set=%s fixtures=1\n"
        "generated_pair[0]=%s source_fixture=%s generated_fixture=%s body_a=%d body_b=%d\n"
        "generated_pair_contact_pose body_a_pos=(%.3f,%.3f)m body_b_pos=(%.3f,%.3f)m body_a_angle=%.3frad body_b_angle=%.3frad body_a_vel=(%.3f,%.3f)m/s body_b_vel=(%.3f,%.3f)m/s\n"
        "generated_pair_selected_part body=%d part=%d shape=%s vertices=%d v0=(%.3f,%.3f)m v1=(%.3f,%.3f)m v2=(%.3f,%.3f)m v3=(%.3f,%.3f)m\n"
        "generated_pair_contact_count total=%d selected_part_contacts=%d\n"
        "generated_pair_contact[0]=part=%d part_shape=%s %s\n"
        "generated_pair_contact_scope response=deferred visual=deferred worker=deferred runtime_default=unchanged runtime_behavior=summary_only",
        summary->fixture_summary.set_name,
        summary->fixture_summary.fixture_name,
        summary->fixture_summary.source_fixture_name,
        summary->fixture_summary.generated_fixture_name,
        summary->fixture_summary.body_a.body_id,
        summary->fixture_summary.body_b.body_id,
        summary->contact_pose_body_a_position_m.x,
        summary->contact_pose_body_a_position_m.y,
        summary->contact_pose_body_b_position_m.x,
        summary->contact_pose_body_b_position_m.y,
        summary->contact_pose_body_a_angle_rad,
        summary->contact_pose_body_b_angle_rad,
        summary->fixture_summary.body_a.velocity_mps.x,
        summary->fixture_summary.body_a.velocity_mps.y,
        summary->fixture_summary.body_b.velocity_mps.x,
        summary->fixture_summary.body_b.velocity_mps.y,
        summary->fixture_summary.body_a.body_id,
        summary->selected_part_index,
        ball_collision_shape_kind_name(summary->selected_part_shape_kind),
        selected_part->data.polygon.vertex_count,
        selected_part->data.polygon.vertices[0].x,
        selected_part->data.polygon.vertices[0].y,
        selected_part->data.polygon.vertices[1].x,
        selected_part->data.polygon.vertices[1].y,
        selected_part->data.polygon.vertices[2].x,
        selected_part->data.polygon.vertices[2].y,
        selected_part->data.polygon.vertices[3].x,
        selected_part->data.polygon.vertices[3].y,
        summary->contact_count,
        summary->contact_count,
        summary->selected_part_index,
        ball_collision_shape_kind_name(summary->selected_part_shape_kind),
        contact_summary);

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_generated_pair_curated_contact_write_summary(
    const BallRigidGeneratedPairCuratedContactSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        summary->set_name == NULL ||
        summary->contact_summary_count <= 0 ||
        summary->contact_summary_count > BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t used = 0;
    int written = snprintf(
        buffer + used,
        buffer_size - used,
        "generated_pair_curated_contact set=%s fixtures=%d canonical_fixture=%s\n",
        summary->set_name,
        summary->contact_summary_count,
        summary->contacts[0].fixture_summary.fixture_name);
    if (written < 0 || (size_t)written >= buffer_size - used) {
        return false;
    }
    used += (size_t)written;

    for (int i = 0; i < summary->contact_summary_count; ++i) {
        const BallRigidGeneratedPairContactSummary2D* contact = &summary->contacts[i];
        if (!ball_rigid_generated_pair_valid_contact_summary(contact)) {
            return false;
        }
        const BallContactManifold2D* manifold = &contact->contact;
        written = snprintf(
            buffer + used,
            buffer_size - used,
            "curated_generated_contact[%d]=%s source_fixture=%s generated_fixture=%s selected_part=%d selected_shape=%s bodies=%d/%d pose_b=(%.3f,%.3f)m contacts=%d normal=(%.3f,%.3f) depth=%.3fm p0=(%.3f,%.3f)m p1=(%.3f,%.3f)m\n",
            i,
            contact->fixture_summary.fixture_name,
            contact->fixture_summary.source_fixture_name,
            contact->fixture_summary.generated_fixture_name,
            contact->selected_part_index,
            ball_collision_shape_kind_name(contact->selected_part_shape_kind),
            contact->fixture_summary.body_a.body_id,
            contact->fixture_summary.body_b.body_id,
            contact->contact_pose_body_b_position_m.x,
            contact->contact_pose_body_b_position_m.y,
            contact->contact_count,
            manifold->normal_from_a_to_b.x,
            manifold->normal_from_a_to_b.y,
            manifold->penetration_depth_m,
            manifold->contact_points_m[0].x,
            manifold->contact_points_m[0].y,
            manifold->contact_points_m[1].x,
            manifold->contact_points_m[1].y);
        if (written < 0 || (size_t)written >= buffer_size - used) {
            return false;
        }
        used += (size_t)written;
    }

    written = snprintf(
        buffer + used,
        buffer_size - used,
        "generated_pair_curated_contact_scope response=deferred visual=deferred worker=deferred runtime_default=unchanged runtime_behavior=summary_only");
    return written >= 0 && (size_t)written < buffer_size - used;
}

static bool ball_rigid_generated_pair_response_summary_init_descriptor(
    const char* set_name,
    const BallRigidGeneratedPairDescriptor2D* descriptor,
    BallRigidGeneratedPairResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidGeneratedPairResponseSummary2D summary = {0};
    if (!ball_rigid_generated_pair_contact_summary_init_descriptor(set_name, descriptor, &summary.contact_summary) ||
        !ball_rigid_generated_pair_init_response_body_a(&summary.contact_summary, &summary.body_a_pre) ||
        !ball_rigid_generated_pair_init_response_body_b(&summary.contact_summary, &summary.body_b_pre)) {
        return false;
    }

    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    summary.solver_config.restitution = summary.contact_summary.fixture_summary.restitution;
    summary.solver_config.positional_correction_percent =
        summary.contact_summary.fixture_summary.positional_correction_percent;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = summary.contact_summary.fixture_summary.friction;
    summary.body_a_post = summary.body_a_pre;
    summary.body_b_post = summary.body_b_pre;

    if (!ball_rigid_solver_apply_contact(
            &summary.body_a_post,
            &summary.body_b_post,
            &summary.contact_summary.contact,
            summary.solver_config,
            &summary.solver_result)) {
        return false;
    }

    ball_rigid_generated_pair_finalize_response_metrics(&summary);
    *out_summary = summary;
    return true;
}

bool ball_rigid_generated_pair_response_summary_init(
    const char* set_name,
    BallRigidGeneratedPairResponseSummary2D* out_summary) {
    return ball_rigid_generated_pair_response_summary_init_descriptor(
        set_name,
        ball_rigid_generated_pair_descriptor_at(0),
        out_summary);
}

bool ball_rigid_generated_pair_response_write_summary(
    const BallRigidGeneratedPairResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        !ball_rigid_generated_pair_valid_contact_summary(&summary->contact_summary) ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    char contact_summary[256];
    char solve_summary[256];
    if (!ball_contact_manifold_write_summary(
            &summary->contact_summary.contact,
            contact_summary,
            sizeof(contact_summary)) ||
        !ball_rigid_solver_result_write_summary(
            &summary->solver_result,
            summary->body_a_pre.id,
            summary->body_b_pre.id,
            solve_summary,
            sizeof(solve_summary))) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "generated_pair_response fixture=%s bodies=%d/%d selected_part=%d selected_shape=%s restitution=%.3f correction_percent=%.3f friction=%d tolerance_linear_momentum=%.6f tolerance_angular_momentum=%.6f energy_ratio_min=%.6f energy_ratio_max=%.6f separation_slop=%.6fm\n"
        "generated_pair_pre body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2 body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2\n"
        "generated_pair_contact %s\n"
        "generated_pair_solve %s\n"
        "generated_pair_post body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "generated_pair_metrics linear_momentum_pre=(%.3f,%.3f)kg_mps linear_momentum_post=(%.3f,%.3f)kg_mps drift=%.6fkg_mps angular_momentum_pre=%.3fkg_m2ps angular_momentum_post=%.3fkg_m2ps drift=%.6fkg_m2ps kinetic_energy_pre=%.3fJ kinetic_energy_post=%.3fJ ratio=%.6f normal_speed_before=%.3fm/s normal_speed_after=%.3fm/s restitution_measured=%.3f post_separation=%.3fm\n"
        "generated_pair_flags impulse_applied=%d penetration_reduced=%d separating_velocity=%d linear_momentum_within_tolerance=%d angular_momentum_within_tolerance=%d energy_within_tolerance=%d runtime_behavior=summary_only",
        summary->contact_summary.fixture_summary.fixture_name,
        summary->body_a_pre.id,
        summary->body_b_pre.id,
        summary->contact_summary.selected_part_index,
        ball_collision_shape_kind_name(summary->contact_summary.selected_part_shape_kind),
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
        contact_summary,
        solve_summary,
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

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_generated_pair_curated_response_summary_init(
    const char* set_name,
    BallRigidGeneratedPairCuratedResponseSummary2D* out_summary) {
    if (out_summary == NULL ||
        set_name == NULL ||
        strcmp(set_name, ball_rigid_generated_pair_set_name()) != 0 ||
        ball_rigid_generated_pair_descriptor_count() > BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX) {
        return false;
    }

    BallRigidGeneratedPairCuratedResponseSummary2D summary = {0};
    summary.set_name = ball_rigid_generated_pair_set_name();
    summary.response_count = ball_rigid_generated_pair_descriptor_count();
    for (int i = 0; i < summary.response_count; ++i) {
        if (!ball_rigid_generated_pair_response_summary_init_descriptor(
                set_name,
                ball_rigid_generated_pair_descriptor_at(i),
                &summary.responses[i])) {
            return false;
        }
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_generated_pair_curated_response_write_summary(
    const BallRigidGeneratedPairCuratedResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        summary->set_name == NULL ||
        summary->response_count <= 0 ||
        summary->response_count > BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t used = 0;
    int written = snprintf(
        buffer + used,
        buffer_size - used,
        "generated_pair_curated_response set=%s fixtures=%d canonical_fixture=%s\n",
        summary->set_name,
        summary->response_count,
        summary->responses[0].contact_summary.fixture_summary.fixture_name);
    if (written < 0 || (size_t)written >= buffer_size - used) {
        return false;
    }
    used += (size_t)written;

    for (int i = 0; i < summary->response_count; ++i) {
        const BallRigidGeneratedPairResponseSummary2D* response = &summary->responses[i];
        if (!ball_rigid_generated_pair_valid_contact_summary(&response->contact_summary)) {
            return false;
        }
        written = snprintf(
            buffer + used,
            buffer_size - used,
            "curated_generated_response[%d]=%s source_fixture=%s generated_fixture=%s selected_part=%d bodies=%d/%d mass_a=%.3fkg mass_b=%.3fkg normal_speed_before=%.3fm/s normal_speed_after=%.3fm/s impulse=%.3fkg_mps energy_ratio=%.6f linear_drift=%.6fkg_mps angular_drift=%.6fkg_m2ps post_separation=%.3fm flags=impulse:%d,penetration:%d,separating:%d,linear:%d,angular:%d,energy:%d\n",
            i,
            response->contact_summary.fixture_summary.fixture_name,
            response->contact_summary.fixture_summary.source_fixture_name,
            response->contact_summary.fixture_summary.generated_fixture_name,
            response->contact_summary.selected_part_index,
            response->body_a_pre.id,
            response->body_b_pre.id,
            response->body_a_pre.mass_kg,
            response->body_b_pre.mass_kg,
            response->solver_result.normal_speed_before_mps,
            response->normal_speed_after_mps,
            response->solver_result.normal_impulse_kg_mps,
            response->kinetic_energy_ratio,
            response->linear_momentum_drift_kg_mps,
            response->angular_momentum_drift_kg_m2ps,
            response->post_separation_m,
            response->solver_result.impulse_applied ? 1 : 0,
            response->penetration_reduced ? 1 : 0,
            response->separating_velocity ? 1 : 0,
            response->linear_momentum_within_tolerance ? 1 : 0,
            response->angular_momentum_within_tolerance ? 1 : 0,
            response->kinetic_energy_within_tolerance ? 1 : 0);
        if (written < 0 || (size_t)written >= buffer_size - used) {
            return false;
        }
        used += (size_t)written;
    }

    written = snprintf(
        buffer + used,
        buffer_size - used,
        "generated_pair_curated_scope single_fixture_gate=generated_pair_response_summary_v1 visual=deferred worker=deferred runtime_default=unchanged runtime_behavior=summary_only");
    return written >= 0 && (size_t)written < buffer_size - used;
}
