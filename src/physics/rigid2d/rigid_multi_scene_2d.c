#include "physics/rigid2d/rigid_multi_scene_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int ball_rigid_multi_scene_part_count_for_body(
    const BallRigidMultiSceneBodyDescriptor2D* body) {
    if (body == NULL) {
        return -1;
    }
    if (ball_rigid_multi_scene_body_is_generated_compound(body)) {
        return body->compound_part_count;
    }
    if (strcmp(body->shape_family, "box") == 0 || strcmp(body->shape_family, "convex_polygon") == 0) {
        return 1;
    }
    return -1;
}

static int ball_rigid_multi_scene_contact_count_for_pair(
    const BallRigidMultiSceneContactCensus2D* census,
    int pair_index) {
    int contact_count = 0;
    if (census == NULL || pair_index < 0) {
        return -1;
    }
    for (int i = 0; i < census->contact_count; ++i) {
        if (census->contacts[i].pair_index == pair_index) {
            ++contact_count;
        }
    }
    return contact_count;
}

bool ball_rigid_multi_scene_part_collection_review_init(
    const char* set_name,
    BallRigidMultiScenePartCollectionReview2D* out_review) {
    if (out_review == NULL) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census;
    if (!ball_rigid_multi_scene_contact_census_init(set_name, &census)) {
        return false;
    }

    BallRigidMultiScenePartCollectionReview2D review = {0};
    review.census = census;
    review.stored_contact_count = census.contact_count;
    review.generated_collection_count = census.generated_compound_contact_count;
    review.control_collection_count = census.control_contact_count;
    review.app_local_helper_candidate = true;

    int pair_index = 0;
    for (int body_a_index = 0; body_a_index < review.census.descriptor.body_count; ++body_a_index) {
        for (int body_b_index = body_a_index + 1;
             body_b_index < review.census.descriptor.body_count;
             ++body_b_index) {
            if (pair_index >= BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES) {
                return false;
            }

            const BallRigidMultiSceneBodyDescriptor2D* body_a =
                &review.census.descriptor.bodies[body_a_index];
            const BallRigidMultiSceneBodyDescriptor2D* body_b =
                &review.census.descriptor.bodies[body_b_index];
            const int part_count_a = ball_rigid_multi_scene_part_count_for_body(body_a);
            const int part_count_b = ball_rigid_multi_scene_part_count_for_body(body_b);
            const int stored_contact_count =
                ball_rigid_multi_scene_contact_count_for_pair(&review.census, pair_index);
            if (part_count_a <= 0 || part_count_b <= 0 || stored_contact_count < 0) {
                return false;
            }

            BallRigidMultiScenePartCollectionRecord2D* record = &review.pairs[pair_index];
            record->pair_index = pair_index;
            record->body_a_index = body_a_index;
            record->body_b_index = body_b_index;
            record->body_a_role = body_a->role;
            record->body_b_role = body_b->role;
            record->body_a_shape_family = body_a->shape_family;
            record->body_b_shape_family = body_b->shape_family;
            record->part_count_a = part_count_a;
            record->part_count_b = part_count_b;
            record->enumerated_part_pair_count = part_count_a * part_count_b;
            record->stored_contact_count = stored_contact_count;
            record->compound_pair =
                ball_rigid_multi_scene_body_is_generated_compound(body_a) ||
                ball_rigid_multi_scene_body_is_generated_compound(body_b);
            record->app_local_helper_candidate = true;

            if (record->compound_pair) {
                ++review.compound_pair_count;
            } else {
                ++review.control_pair_count;
            }
            review.enumerated_part_pair_count += record->enumerated_part_pair_count;
            ++pair_index;
        }
    }
    review.pair_count = pair_index;

    *out_review = review;
    return true;
}

bool ball_rigid_multi_scene_part_collection_review_write_summary(
    const BallRigidMultiScenePartCollectionReview2D* review,
    char* buffer,
    size_t buffer_size) {
    if (review == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&review->census.descriptor.expectation) ||
        review->census.descriptor.body_count != 5 ||
        review->pair_count != 10 ||
        review->pair_count > BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES ||
        review->compound_pair_count + review->control_pair_count != review->pair_count ||
        review->stored_contact_count != review->census.contact_count ||
        review->generated_collection_count != review->census.generated_compound_contact_count ||
        review->control_collection_count != review->census.control_contact_count ||
        !review->app_local_helper_candidate ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    int enumerated_part_pair_count = 0;
    int stored_contact_count = 0;
    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_part_collection set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d compound_pairs=%d control_pairs=%d enumerated_part_pairs=%d stored_contacts=%d generated_contacts=%d control_contacts=%d helper_candidate=app_local\n",
            review->census.descriptor.expectation.set_name,
            review->census.descriptor.expectation.scene_name,
            review->census.descriptor.expectation.expectation_profile,
            review->census.descriptor.body_count,
            review->pair_count,
            review->compound_pair_count,
            review->control_pair_count,
            review->enumerated_part_pair_count,
            review->stored_contact_count,
            review->generated_collection_count,
            review->control_collection_count)) {
        return false;
    }

    for (int i = 0; i < review->pair_count; ++i) {
        const BallRigidMultiScenePartCollectionRecord2D* record = &review->pairs[i];
        if (record->pair_index != i ||
            record->body_a_index < 0 ||
            record->body_b_index <= record->body_a_index ||
            record->body_b_index >= review->census.descriptor.body_count ||
            record->part_count_a <= 0 ||
            record->part_count_b <= 0 ||
            record->enumerated_part_pair_count != record->part_count_a * record->part_count_b ||
            record->stored_contact_count < 0 ||
            !record->app_local_helper_candidate ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_part_pair[%d]=pair=%d body_a_index=%d body_a_role=%s body_a_shape=%s part_count_a=%d body_b_index=%d body_b_role=%s body_b_shape=%s part_count_b=%d enumerated_part_pairs=%d stored_contacts=%d collection=%s helper_candidate=1\n",
                i,
                record->pair_index,
                record->body_a_index,
                record->body_a_role,
                record->body_a_shape_family,
                record->part_count_a,
                record->body_b_index,
                record->body_b_role,
                record->body_b_shape_family,
                record->part_count_b,
                record->enumerated_part_pair_count,
                record->stored_contact_count,
                record->compound_pair ? "compound_part_pairs" : "control_pair")) {
            return false;
        }
        enumerated_part_pair_count += record->enumerated_part_pair_count;
        stored_contact_count += record->stored_contact_count;
    }

    if (enumerated_part_pair_count != review->enumerated_part_pair_count ||
        stored_contact_count != review->stored_contact_count) {
        return false;
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_part_collection_scope contact_math=unchanged response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred factor_boundary=app_local_helper_candidate runtime_behavior=review_summary_only");
}

static BallCollisionVec2 ball_rigid_multi_scene_vec_sub(BallCollisionVec2 a, BallCollisionVec2 b) {
    return ball_collision_vec2(a.x - b.x, a.y - b.y);
}

static double ball_rigid_multi_scene_vec_length(BallCollisionVec2 value) {
    return sqrt(value.x * value.x + value.y * value.y);
}

static double ball_rigid_multi_scene_vec_cross(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.y - a.y * b.x;
}

static bool ball_rigid_multi_scene_box_polygon_shape(BallCollisionShape2D* out_shape) {
    BallCollisionShape2D box;
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count = 0;
    if (out_shape == NULL ||
        !ball_rigid_multi_scene_box_shape(&box) ||
        !ball_rigid_multi_scene_shape_vertices(
            &box,
            vertices,
            BALL_COLLISION_MAX_POLYGON_VERTICES,
            &vertex_count) ||
        vertex_count != 4) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.polygon.vertex_count = vertex_count;
    for (int i = 0; i < vertex_count; ++i) {
        out_shape->data.polygon.vertices[i] = vertices[i];
    }
    return true;
}

static bool ball_rigid_multi_scene_contact_shape_for_body(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    int part_index,
    BallCollisionShapeKind2D contact_shape_kind,
    BallCollisionShape2D* out_shape) {
    if (body == NULL || out_shape == NULL) {
        return false;
    }

    if (ball_rigid_multi_scene_body_is_generated_compound(body)) {
        BallCollisionCompoundShape2D compound;
        if (part_index < 0 ||
            !ball_rigid_multi_scene_compound_shape(body, &compound) ||
            part_index >= compound.part_count ||
            compound.parts[part_index].shape.kind != contact_shape_kind) {
            return false;
        }
        *out_shape = compound.parts[part_index].shape;
        return true;
    }

    if (contact_shape_kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
        strcmp(body->shape_family, "box") == 0) {
        return ball_rigid_multi_scene_box_polygon_shape(out_shape);
    }
    if (contact_shape_kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
        strcmp(body->shape_family, "convex_polygon") == 0) {
        return ball_rigid_multi_scene_polygon_shape(out_shape);
    }
    return ball_rigid_multi_scene_body_shape(body, out_shape) &&
           out_shape->kind == contact_shape_kind;
}

static bool ball_rigid_multi_scene_body_from_descriptor(
    const BallRigidMultiSceneBodyDescriptor2D* descriptor,
    BallRigidBody2D* out_body) {
    if (descriptor == NULL || out_body == NULL) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = descriptor->body_id;
    body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
    body.shape.data.box.half_width_m = 0.1;
    body.shape.data.box.half_height_m = 0.1;
    body.position_m = descriptor->position_m;
    body.velocity_mps = descriptor->velocity_mps;
    body.angle_rad = descriptor->angle_rad;
    body.angular_velocity_radps = descriptor->angular_velocity_radps;
    body.mass_kg = descriptor->mass_kg;
    body.inverse_mass = descriptor->inverse_mass;
    body.inertia_kg_m2 = descriptor->inertia_kg_m2;
    body.inverse_inertia = descriptor->inverse_inertia;
    body.material.restitution = 1.0;
    body.material.friction = 0.0;
    body.is_static = false;
    body.lock_rotation = false;

    *out_body = body;
    return true;
}

static BallCollisionVec2 ball_rigid_multi_scene_body_linear_momentum(
    const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return ball_collision_vec2(0.0, 0.0);
    }
    return ball_collision_vec2(
        body->velocity_mps.x * body->mass_kg,
        body->velocity_mps.y * body->mass_kg);
}

static double ball_rigid_multi_scene_body_angular_momentum(
    const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const BallCollisionVec2 linear_momentum = ball_rigid_multi_scene_body_linear_momentum(body);
    return ball_rigid_multi_scene_vec_cross(body->position_m, linear_momentum) +
           body->inertia_kg_m2 * body->angular_velocity_radps;
}

static double ball_rigid_multi_scene_body_kinetic_energy(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const double linear_speed_sq =
        body->velocity_mps.x * body->velocity_mps.x +
        body->velocity_mps.y * body->velocity_mps.y;
    const double angular_speed = body->angular_velocity_radps;
    return 0.5 * body->mass_kg * linear_speed_sq +
           0.5 * body->inertia_kg_m2 * angular_speed * angular_speed;
}

static void ball_rigid_multi_scene_compute_metrics(
    const BallRigidBody2D* bodies,
    int body_count,
    BallCollisionVec2* out_linear_momentum,
    double* out_angular_momentum,
    double* out_kinetic_energy) {
    BallCollisionVec2 linear_momentum = ball_collision_vec2(0.0, 0.0);
    double angular_momentum = 0.0;
    double kinetic_energy = 0.0;

    for (int i = 0; i < body_count; ++i) {
        const BallCollisionVec2 body_momentum =
            ball_rigid_multi_scene_body_linear_momentum(&bodies[i]);
        linear_momentum.x += body_momentum.x;
        linear_momentum.y += body_momentum.y;
        angular_momentum += ball_rigid_multi_scene_body_angular_momentum(&bodies[i]);
        kinetic_energy += ball_rigid_multi_scene_body_kinetic_energy(&bodies[i]);
    }

    if (out_linear_momentum != NULL) {
        *out_linear_momentum = linear_momentum;
    }
    if (out_angular_momentum != NULL) {
        *out_angular_momentum = angular_momentum;
    }
    if (out_kinetic_energy != NULL) {
        *out_kinetic_energy = kinetic_energy;
    }
}

bool ball_rigid_multi_scene_response_summary_init(
    const char* set_name,
    BallRigidMultiSceneResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidMultiSceneResponseSummary2D summary = {0};
    BallRigidBody2D bodies[BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS];
    BallCollisionVec2 linear_momentum_pre = ball_collision_vec2(0.0, 0.0);
    BallCollisionVec2 linear_momentum_post = ball_collision_vec2(0.0, 0.0);
    double angular_momentum_pre = 0.0;
    double angular_momentum_post = 0.0;
    double kinetic_energy_pre = 0.0;
    double kinetic_energy_post = 0.0;

    if (!ball_rigid_multi_scene_contact_census_init(set_name, &summary.census)) {
        return false;
    }
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    for (int i = 0; i < summary.census.descriptor.body_count; ++i) {
        if (!ball_rigid_multi_scene_body_from_descriptor(
                &summary.census.descriptor.bodies[i],
                &bodies[i])) {
            return false;
        }
    }
    ball_rigid_multi_scene_compute_metrics(
        bodies,
        summary.census.descriptor.body_count,
        &linear_momentum_pre,
        &angular_momentum_pre,
        &kinetic_energy_pre);

    for (int i = 0; i < summary.census.contact_count; ++i) {
        const BallRigidMultiSceneContactRecord2D* contact_record = &summary.census.contacts[i];
        BallRigidBody2D* body_a = &bodies[contact_record->body_a_index];
        BallRigidBody2D* body_b = &bodies[contact_record->body_b_index];
        BallRigidMultiSceneResponseRecord2D* response = &summary.responses[summary.response_count];

        if (summary.response_count >= BALL_RIGID_MULTI_SCENE_MAX_CONTACTS ||
            !ball_rigid_multi_scene_contact_shape_for_body(
                &summary.census.descriptor.bodies[contact_record->body_a_index],
                contact_record->part_a_index,
                contact_record->contact.shape_a_kind,
                &body_a->shape) ||
            !ball_rigid_multi_scene_contact_shape_for_body(
                &summary.census.descriptor.bodies[contact_record->body_b_index],
                contact_record->part_b_index,
                contact_record->contact.shape_b_kind,
                &body_b->shape)) {
            return false;
        }

        response->contact_record = *contact_record;
        response->body_a_velocity_pre_mps = body_a->velocity_mps;
        response->body_b_velocity_pre_mps = body_b->velocity_mps;
        response->body_a_angular_velocity_pre_radps = body_a->angular_velocity_radps;
        response->body_b_angular_velocity_pre_radps = body_b->angular_velocity_radps;

        if (!ball_rigid_solver_apply_contact_friction(
                body_a,
                body_b,
                &contact_record->contact,
                summary.solver_config,
                summary.census.descriptor.expectation.fixed_dt_s,
                &response->solver_result)) {
            return false;
        }

        response->body_a_velocity_post_mps = body_a->velocity_mps;
        response->body_b_velocity_post_mps = body_b->velocity_mps;
        response->body_a_angular_velocity_post_radps = body_a->angular_velocity_radps;
        response->body_b_angular_velocity_post_radps = body_b->angular_velocity_radps;
        summary.total_normal_impulse_kg_mps += response->solver_result.normal.normal_impulse_kg_mps;
        summary.total_correction_depth_m += response->solver_result.normal.correction_depth_m;
        ++summary.response_count;
    }

    ball_rigid_multi_scene_compute_metrics(
        bodies,
        summary.census.descriptor.body_count,
        &linear_momentum_post,
        &angular_momentum_post,
        &kinetic_energy_post);
    summary.linear_momentum_pre_kg_mps = linear_momentum_pre;
    summary.linear_momentum_post_kg_mps = linear_momentum_post;
    summary.linear_momentum_drift_kg_mps =
        ball_rigid_multi_scene_vec_length(ball_rigid_multi_scene_vec_sub(linear_momentum_post, linear_momentum_pre));
    summary.angular_momentum_pre_kg_m2ps = angular_momentum_pre;
    summary.angular_momentum_post_kg_m2ps = angular_momentum_post;
    summary.angular_momentum_drift_kg_m2ps = fabs(angular_momentum_post - angular_momentum_pre);
    summary.kinetic_energy_pre_j = kinetic_energy_pre;
    summary.kinetic_energy_post_j = kinetic_energy_post;
    summary.kinetic_energy_ratio = kinetic_energy_pre > 0.0 ? kinetic_energy_post / kinetic_energy_pre : 0.0;
    summary.linear_momentum_within_tolerance =
        summary.linear_momentum_drift_kg_mps <= summary.census.descriptor.tolerances.linear_momentum_tolerance_kg_mps;
    summary.angular_momentum_within_tolerance =
        summary.angular_momentum_drift_kg_m2ps <= summary.census.descriptor.tolerances.angular_momentum_tolerance_kg_m2ps;
    summary.kinetic_energy_within_tolerance =
        summary.kinetic_energy_ratio >= summary.census.descriptor.tolerances.energy_ratio_min &&
        summary.kinetic_energy_ratio <= summary.census.descriptor.tolerances.energy_ratio_max;

    *out_summary = summary;
    return true;
}

bool ball_rigid_multi_scene_response_write_summary(
    const BallRigidMultiSceneResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        summary->response_count != summary->census.contact_count ||
        summary->response_count < 0 ||
        summary->response_count > BALL_RIGID_MULTI_SCENE_MAX_CONTACTS ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_response set=%s scene=%s contacts=%d responses=%d restitution=%.3f friction=%.3f fixed_dt=%.6fs\n",
            summary->census.descriptor.expectation.set_name,
            summary->census.descriptor.expectation.scene_name,
            summary->census.contact_count,
            summary->response_count,
            summary->solver_config.restitution,
            summary->solver_config.friction_coefficient,
            summary->census.descriptor.expectation.fixed_dt_s)) {
        return false;
    }

    for (int i = 0; i < summary->response_count; ++i) {
        const BallRigidMultiSceneResponseRecord2D* response = &summary->responses[i];
        if (!ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_response[%d]=pair=%d body_a=%d body_b=%d part_a=%d part_b=%d normal_speed_before=%.3fm/s impulse=%.3fkg_mps correction_depth=%.3fm a_vel_pre=(%.3f,%.3f)m/s a_vel_post=(%.3f,%.3f)m/s b_vel_pre=(%.3f,%.3f)m/s b_vel_post=(%.3f,%.3f)m/s a_ang_pre=%.3frad/s a_ang_post=%.3frad/s b_ang_pre=%.3frad/s b_ang_post=%.3frad/s applied_impulse=%d applied_position=%d integrated_angle=%d\n",
                i,
                response->contact_record.pair_index,
                response->contact_record.contact.body_a_id,
                response->contact_record.contact.body_b_id,
                response->contact_record.part_a_index,
                response->contact_record.part_b_index,
                response->solver_result.normal.normal_speed_before_mps,
                response->solver_result.normal.normal_impulse_kg_mps,
                response->solver_result.normal.correction_depth_m,
                response->body_a_velocity_pre_mps.x,
                response->body_a_velocity_pre_mps.y,
                response->body_a_velocity_post_mps.x,
                response->body_a_velocity_post_mps.y,
                response->body_b_velocity_pre_mps.x,
                response->body_b_velocity_pre_mps.y,
                response->body_b_velocity_post_mps.x,
                response->body_b_velocity_post_mps.y,
                response->body_a_angular_velocity_pre_radps,
                response->body_a_angular_velocity_post_radps,
                response->body_b_angular_velocity_pre_radps,
                response->body_b_angular_velocity_post_radps,
                response->solver_result.normal.impulse_applied ? 1 : 0,
                response->solver_result.normal.positional_correction_applied ? 1 : 0,
                response->solver_result.normal.angle_integrated ? 1 : 0)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_response_metrics linear_momentum_pre=(%.3f,%.3f)kg_mps linear_momentum_post=(%.3f,%.3f)kg_mps linear_drift=%.6fkg_mps angular_momentum_pre=%.3fkg_m2ps angular_momentum_post=%.3fkg_m2ps angular_drift=%.6fkg_m2ps kinetic_energy_pre=%.3fJ kinetic_energy_post=%.3fJ energy_ratio=%.6f total_normal_impulse=%.3fkg_mps total_correction_depth=%.3fm flags linear=%d angular=%d energy=%d\n"
        "multi_scene_response_scope timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged runtime_behavior=one_tick_response_only",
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
        summary->total_normal_impulse_kg_mps,
        summary->total_correction_depth_m,
        summary->linear_momentum_within_tolerance ? 1 : 0,
        summary->angular_momentum_within_tolerance ? 1 : 0,
        summary->kinetic_energy_within_tolerance ? 1 : 0);
}

static void ball_rigid_multi_scene_sync_descriptor_from_bodies(
    BallRigidMultiSceneDescriptorSummary2D* descriptor,
    const BallRigidBody2D* bodies) {
    if (descriptor == NULL || bodies == NULL) {
        return;
    }
    for (int i = 0; i < descriptor->body_count; ++i) {
        descriptor->bodies[i].position_m = bodies[i].position_m;
        descriptor->bodies[i].velocity_mps = bodies[i].velocity_mps;
        descriptor->bodies[i].angle_rad = bodies[i].angle_rad;
        descriptor->bodies[i].angular_velocity_radps = bodies[i].angular_velocity_radps;
    }
}

static bool ball_rigid_multi_scene_collect_body_contacts(
    const BallRigidMultiSceneDescriptorSummary2D* base_descriptor,
    const BallRigidBody2D* bodies,
    BallRigidMultiSceneContactCensus2D* out_census) {
    if (base_descriptor == NULL || bodies == NULL || out_census == NULL) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census = {0};
    census.descriptor = *base_descriptor;
    ball_rigid_multi_scene_sync_descriptor_from_bodies(&census.descriptor, bodies);

    int pair_index = 0;
    for (int body_a_index = 0; body_a_index < census.descriptor.body_count; ++body_a_index) {
        for (int body_b_index = body_a_index + 1; body_b_index < census.descriptor.body_count; ++body_b_index) {
            BallCollisionAabb2D body_a_world_aabb;
            BallCollisionAabb2D body_b_world_aabb;
            if (!ball_rigid_multi_scene_body_world_aabb_for_pose(
                    &census.descriptor.bodies[body_a_index],
                    &body_a_world_aabb) ||
                !ball_rigid_multi_scene_body_world_aabb_for_pose(
                    &census.descriptor.bodies[body_b_index],
                    &body_b_world_aabb)) {
                return false;
            }

            if (ball_rigid_multi_scene_aabb_overlap(body_a_world_aabb, body_b_world_aabb) &&
                !ball_rigid_multi_scene_contact_body_pair(
                    &census,
                    pair_index,
                    body_a_index,
                    body_b_index)) {
                return false;
            }
            ++pair_index;
        }
    }
    census.pair_count = pair_index;

    *out_census = census;
    return true;
}

static void ball_rigid_multi_scene_integrate_bodies(
    BallRigidBody2D* bodies,
    int body_count,
    double dt_s) {
    if (bodies == NULL) {
        return;
    }
    for (int i = 0; i < body_count; ++i) {
        bodies[i].position_m.x += bodies[i].velocity_mps.x * dt_s;
        bodies[i].position_m.y += bodies[i].velocity_mps.y * dt_s;
        bodies[i].angle_rad += bodies[i].angular_velocity_radps * dt_s;
    }
}

static bool ball_rigid_multi_scene_store_timeline_sample(
    BallRigidMultiSceneTimelineSummary2D* summary,
    int frame_index,
    int contact_count,
    const BallRigidBody2D* bodies) {
    if (summary == NULL ||
        bodies == NULL ||
        summary->sample_count < 0 ||
        summary->sample_count >= BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_SAMPLES) {
        return false;
    }

    BallRigidMultiSceneTimelineSample2D* sample = &summary->samples[summary->sample_count++];
    sample->frame_index = frame_index;
    sample->time_s = (double)frame_index * summary->fixed_dt_s;
    sample->contact_count = contact_count;
    for (int i = 0; i < summary->descriptor.body_count; ++i) {
        sample->bodies[i] = bodies[i];
    }
    return true;
}

static bool ball_rigid_multi_scene_store_timeline_frame(
    BallRigidMultiSceneTimelineSummary2D* summary,
    int frame_index,
    const BallRigidMultiSceneContactCensus2D* census,
    const BallRigidBody2D* bodies) {
    if (summary == NULL ||
        census == NULL ||
        bodies == NULL ||
        summary->frame_record_count < 0 ||
        summary->frame_record_count >= BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_FRAMES ||
        census->contact_count < 0 ||
        census->contact_count > BALL_RIGID_MULTI_SCENE_MAX_CONTACTS) {
        return false;
    }

    BallRigidMultiSceneTimelineFrame2D* frame = &summary->frames[summary->frame_record_count++];
    frame->frame_index = frame_index;
    frame->time_s = (double)frame_index * summary->fixed_dt_s;
    frame->contact_count = census->contact_count;
    for (int i = 0; i < summary->descriptor.body_count; ++i) {
        frame->bodies[i] = bodies[i];
    }
    for (int i = 0; i < census->contact_count; ++i) {
        frame->contacts[i] = census->contacts[i];
    }
    return true;
}

static bool ball_rigid_multi_scene_apply_census_contacts(
    BallRigidMultiSceneTimelineSummary2D* summary,
    BallRigidBody2D* bodies,
    const BallRigidMultiSceneContactCensus2D* census) {
    if (summary == NULL || bodies == NULL || census == NULL) {
        return false;
    }

    for (int i = 0; i < census->contact_count; ++i) {
        const BallRigidMultiSceneContactRecord2D* contact_record = &census->contacts[i];
        BallRigidBody2D* body_a = &bodies[contact_record->body_a_index];
        BallRigidBody2D* body_b = &bodies[contact_record->body_b_index];
        BallRigidSolverFrictionResult2D result = {0};

        if (!ball_rigid_multi_scene_contact_shape_for_body(
                &summary->descriptor.bodies[contact_record->body_a_index],
                contact_record->part_a_index,
                contact_record->contact.shape_a_kind,
                &body_a->shape) ||
            !ball_rigid_multi_scene_contact_shape_for_body(
                &summary->descriptor.bodies[contact_record->body_b_index],
                contact_record->part_b_index,
                contact_record->contact.shape_b_kind,
                &body_b->shape) ||
            !ball_rigid_solver_apply_contact_friction(
                body_a,
                body_b,
                &contact_record->contact,
                summary->solver_config,
                summary->fixed_dt_s,
                &result)) {
            return false;
        }

        ++summary->total_contacts_solved;
        summary->total_normal_impulse_kg_mps += result.normal.normal_impulse_kg_mps;
        summary->total_correction_depth_m += result.normal.correction_depth_m;
    }
    return true;
}

static double ball_rigid_multi_scene_max_contact_depth(
    const BallRigidMultiSceneContactCensus2D* census) {
    double max_depth = 0.0;
    if (census == NULL) {
        return 0.0;
    }
    for (int i = 0; i < census->contact_count; ++i) {
        if (census->contacts[i].contact.penetration_depth_m > max_depth) {
            max_depth = census->contacts[i].contact.penetration_depth_m;
        }
    }
    return max_depth;
}

bool ball_rigid_multi_scene_timeline_summary_init(
    const char* set_name,
    BallRigidMultiSceneTimelineSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidMultiSceneTimelineSummary2D summary = {0};
    BallRigidBody2D bodies[BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS];
    BallCollisionVec2 linear_momentum_initial = ball_collision_vec2(0.0, 0.0);
    BallCollisionVec2 linear_momentum_final = ball_collision_vec2(0.0, 0.0);
    double angular_momentum_initial = 0.0;
    double angular_momentum_final = 0.0;
    double kinetic_energy_initial = 0.0;
    double kinetic_energy_final = 0.0;

    if (!ball_rigid_multi_scene_descriptor_summary_init(set_name, &summary.descriptor)) {
        return false;
    }

    summary.frame_count = summary.descriptor.expectation.timeline_frame_count;
    summary.fixed_tick_hz = 60;
    summary.fixed_dt_s = summary.descriptor.expectation.fixed_dt_s;
    summary.sample_stride = 30;
    summary.first_contact_frame = -1;
    summary.first_contact_time_s = -1.0;
    summary.solver_config.restitution = 1.0;
    summary.solver_config.positional_correction_percent = 0.8;
    summary.solver_config.positional_slop_m = 0.0;
    summary.solver_config.enable_friction = false;
    summary.solver_config.friction_coefficient = 0.0;

    for (int i = 0; i < summary.descriptor.body_count; ++i) {
        if (!ball_rigid_multi_scene_body_from_descriptor(&summary.descriptor.bodies[i], &bodies[i])) {
            return false;
        }
    }

    ball_rigid_multi_scene_compute_metrics(
        bodies,
        summary.descriptor.body_count,
        &linear_momentum_initial,
        &angular_momentum_initial,
        &kinetic_energy_initial);

    for (int frame = 0; frame <= summary.frame_count; ++frame) {
        BallRigidMultiSceneContactCensus2D census = {0};
        if (!ball_rigid_multi_scene_collect_body_contacts(&summary.descriptor, bodies, &census)) {
            return false;
        }

        if (census.contact_count > summary.max_contact_count) {
            summary.max_contact_count = census.contact_count;
        }
        if (census.contact_count > 0) {
            ++summary.frames_with_contacts;
            if (summary.first_contact_frame < 0) {
                summary.first_contact_frame = frame;
                summary.first_contact_time_s = (double)frame * summary.fixed_dt_s;
            }
        }

        if (!ball_rigid_multi_scene_store_timeline_frame(&summary, frame, &census, bodies)) {
            return false;
        }

        if (frame == 0 ||
            (frame % summary.sample_stride) == 0 ||
            frame == summary.frame_count) {
            if (!ball_rigid_multi_scene_store_timeline_sample(&summary, frame, census.contact_count, bodies)) {
                return false;
            }
        }

        if (frame == summary.frame_count) {
            summary.final_contact_count = census.contact_count;
            summary.final_max_overlap_m = ball_rigid_multi_scene_max_contact_depth(&census);
            break;
        }

        ball_rigid_multi_scene_sync_descriptor_from_bodies(&summary.descriptor, bodies);
        if (!ball_rigid_multi_scene_apply_census_contacts(&summary, bodies, &census)) {
            return false;
        }
        ball_rigid_multi_scene_integrate_bodies(bodies, summary.descriptor.body_count, summary.fixed_dt_s);
    }

    ball_rigid_multi_scene_compute_metrics(
        bodies,
        summary.descriptor.body_count,
        &linear_momentum_final,
        &angular_momentum_final,
        &kinetic_energy_final);
    summary.linear_momentum_initial_kg_mps = linear_momentum_initial;
    summary.linear_momentum_final_kg_mps = linear_momentum_final;
    summary.linear_momentum_drift_kg_mps =
        ball_rigid_multi_scene_vec_length(ball_rigid_multi_scene_vec_sub(linear_momentum_final, linear_momentum_initial));
    summary.angular_momentum_initial_kg_m2ps = angular_momentum_initial;
    summary.angular_momentum_final_kg_m2ps = angular_momentum_final;
    summary.angular_momentum_drift_kg_m2ps = fabs(angular_momentum_final - angular_momentum_initial);
    summary.kinetic_energy_initial_j = kinetic_energy_initial;
    summary.kinetic_energy_final_j = kinetic_energy_final;
    summary.kinetic_energy_ratio = kinetic_energy_initial > 0.0 ? kinetic_energy_final / kinetic_energy_initial : 0.0;
    summary.linear_momentum_within_tolerance =
        summary.linear_momentum_drift_kg_mps <= summary.descriptor.tolerances.linear_momentum_tolerance_kg_mps;
    summary.angular_momentum_within_tolerance =
        summary.angular_momentum_drift_kg_m2ps <= summary.descriptor.tolerances.angular_momentum_tolerance_kg_m2ps;
    summary.kinetic_energy_within_tolerance =
        summary.kinetic_energy_ratio >= summary.descriptor.tolerances.energy_ratio_min &&
        summary.kinetic_energy_ratio <= summary.descriptor.tolerances.energy_ratio_max;
    summary.final_clear = summary.final_contact_count == 0;

    *out_summary = summary;
    return true;
}

static bool ball_rigid_multi_scene_write_timeline_sample(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    const BallRigidMultiSceneTimelineSample2D* sample,
    int sample_index,
    char* buffer,
    size_t buffer_size,
    size_t* offset) {
    if (summary == NULL || sample == NULL) {
        return false;
    }
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            offset,
            "multi_scene_timeline_sample[%d]=frame=%d time=%.6fs contacts=%d",
            sample_index,
            sample->frame_index,
            sample->time_s,
            sample->contact_count)) {
        return false;
    }
    for (int body_index = 0; body_index < summary->descriptor.body_count; ++body_index) {
        const BallRigidBody2D* body = &sample->bodies[body_index];
        if (!ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                offset,
                " b%d=%d pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s",
                body_index,
                body->id,
                body->position_m.x,
                body->position_m.y,
                body->velocity_mps.x,
                body->velocity_mps.y,
                body->angle_rad,
                body->angular_velocity_radps)) {
            return false;
        }
    }
    return ball_rigid_multi_scene_append(buffer, buffer_size, offset, "\n");
}

bool ball_rigid_multi_scene_timeline_write_summary(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&summary->descriptor.expectation) ||
        summary->descriptor.body_count != 5 ||
        summary->frame_count != 120 ||
        summary->sample_count <= 0 ||
        summary->sample_count > BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_SAMPLES ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_timeline set=%s scene=%s frames=%d fixed_tick_hz=%d fixed_dt=%.6fs sample_stride=%d samples=%d bodies=%d restitution=%.3f friction=%.3f\n",
            summary->descriptor.expectation.set_name,
            summary->descriptor.expectation.scene_name,
            summary->frame_count,
            summary->fixed_tick_hz,
            summary->fixed_dt_s,
            summary->sample_stride,
            summary->sample_count,
            summary->descriptor.body_count,
            summary->solver_config.restitution,
            summary->solver_config.friction_coefficient)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        if (!ball_rigid_multi_scene_write_timeline_sample(
                summary,
                &summary->samples[i],
                i,
                buffer,
                buffer_size,
                &offset)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_timeline_contacts first_contact_frame=%d first_contact_time=%.6fs frames_with_contacts=%d max_contacts=%d final_contacts=%d final_max_overlap=%.3fm final_clear=%d total_contacts_solved=%d total_normal_impulse=%.3fkg_mps total_correction_depth=%.3fm\n"
        "multi_scene_timeline_metrics linear_momentum_initial=(%.3f,%.3f)kg_mps linear_momentum_final=(%.3f,%.3f)kg_mps linear_drift=%.6fkg_mps angular_momentum_initial=%.3fkg_m2ps angular_momentum_final=%.3fkg_m2ps angular_drift=%.6fkg_m2ps kinetic_energy_initial=%.3fJ kinetic_energy_final=%.3fJ energy_ratio=%.6f flags linear=%d angular=%d energy=%d\n"
        "multi_scene_timeline_scope artifacts=deferred worker=deferred runtime_default=unchanged runtime_behavior=timeline_summary_only",
        summary->first_contact_frame,
        summary->first_contact_time_s,
        summary->frames_with_contacts,
        summary->max_contact_count,
        summary->final_contact_count,
        summary->final_max_overlap_m,
        summary->final_clear ? 1 : 0,
        summary->total_contacts_solved,
        summary->total_normal_impulse_kg_mps,
        summary->total_correction_depth_m,
        summary->linear_momentum_initial_kg_mps.x,
        summary->linear_momentum_initial_kg_mps.y,
        summary->linear_momentum_final_kg_mps.x,
        summary->linear_momentum_final_kg_mps.y,
        summary->linear_momentum_drift_kg_mps,
        summary->angular_momentum_initial_kg_m2ps,
        summary->angular_momentum_final_kg_m2ps,
        summary->angular_momentum_drift_kg_m2ps,
        summary->kinetic_energy_initial_j,
        summary->kinetic_energy_final_j,
        summary->kinetic_energy_ratio,
        summary->linear_momentum_within_tolerance ? 1 : 0,
        summary->angular_momentum_within_tolerance ? 1 : 0,
        summary->kinetic_energy_within_tolerance ? 1 : 0);
}
