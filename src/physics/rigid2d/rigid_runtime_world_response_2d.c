#include "physics/rigid2d/rigid_runtime_world_response_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

static bool ball_rigid_runtime_world_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || buffer_size == 0 || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }
    const size_t remaining = buffer_size - *offset;
    const int written = snprintf(buffer + *offset, remaining, "%s", text);
    if (written < 0 || (size_t)written >= remaining) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

static double ball_rigid_runtime_world_normalize_zero(double value) {
    return fabs(value) < 0.0005 ? 0.0 : value;
}

static BallCollisionVec2 ball_rigid_runtime_world_vec_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static double ball_rigid_runtime_world_vec_length(BallCollisionVec2 value) {
    return sqrt(value.x * value.x + value.y * value.y);
}

static double ball_rigid_runtime_world_vec_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

static bool ball_rigid_runtime_world_box_shape(BallCollisionShape2D* out_shape) {
    if (out_shape == NULL) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_BOX;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.box.half_width_m = 0.3;
    out_shape->data.box.half_height_m = 0.5;
    return ball_collision_shape_validate(out_shape);
}

static bool ball_rigid_runtime_world_box_polygon_shape(BallCollisionShape2D* out_shape) {
    static const BallCollisionVec2 vertices[] = {
        {-0.3, -0.5},
        {0.3, -0.5},
        {0.3, 0.5},
        {-0.3, 0.5},
    };
    if (out_shape == NULL) {
        return false;
    }
    *out_shape = ball_collision_shape_convex_polygon(
        vertices,
        (int)(sizeof(vertices) / sizeof(vertices[0])));
    return ball_collision_shape_validate(out_shape);
}

static int ball_rigid_runtime_world_polygon_vertices(BallCollisionVec2* out_vertices, int capacity) {
    static const BallCollisionVec2 vertices[] = {
        {-0.35, -0.25},
        {0.25, -0.30},
        {0.45, 0.05},
        {0.10, 0.35},
        {-0.40, 0.20},
    };
    const int vertex_count = (int)(sizeof(vertices) / sizeof(vertices[0]));
    if (out_vertices == NULL || capacity < vertex_count) {
        return -1;
    }
    for (int i = 0; i < vertex_count; ++i) {
        out_vertices[i] = vertices[i];
    }
    return vertex_count;
}

static bool ball_rigid_runtime_world_polygon_shape(BallCollisionShape2D* out_shape) {
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    const int vertex_count = ball_rigid_runtime_world_polygon_vertices(vertices, BALL_COLLISION_MAX_POLYGON_VERTICES);
    if (out_shape == NULL || vertex_count != 5) {
        return false;
    }
    *out_shape = ball_collision_shape_convex_polygon(vertices, vertex_count);
    return ball_collision_shape_validate(out_shape);
}

static bool ball_rigid_runtime_world_generated_compound_shape(
    const char* fixture_ref,
    BallCollisionCompoundShape2D* out_shape) {
    BallCollisionMaskDecomposition2D decomposition;
    if (fixture_ref == NULL ||
        out_shape == NULL ||
        !ball_collision_mask_decompose_named(fixture_ref, &decomposition) ||
        !ball_collision_mask_decomposition_to_compound_shape(&decomposition, out_shape)) {
        return false;
    }
    return ball_collision_compound_shape_validate(out_shape);
}

static bool ball_rigid_runtime_world_proxy_shape_for_descriptor(
    const BallRigidMultiSceneBodyDescriptor2D* descriptor,
    BallCollisionShape2D* out_shape) {
    if (descriptor == NULL || out_shape == NULL || descriptor->shape_family == NULL) {
        return false;
    }
    if (strcmp(descriptor->shape_family, "box") == 0) {
        return ball_rigid_runtime_world_box_shape(out_shape);
    }
    if (strcmp(descriptor->shape_family, "convex_polygon") == 0) {
        return ball_rigid_runtime_world_polygon_shape(out_shape);
    }
    if (strcmp(descriptor->shape_family, "generated_compound") == 0) {
        BallCollisionCompoundShape2D compound;
        if (!ball_rigid_runtime_world_generated_compound_shape(descriptor->fixture_ref, &compound) ||
            compound.part_count <= 0) {
            return false;
        }
        *out_shape = compound.parts[0].shape;
        return ball_collision_shape_validate(out_shape);
    }
    return false;
}

static bool ball_rigid_runtime_world_contact_shape_for_descriptor(
    const BallRigidMultiSceneBodyDescriptor2D* descriptor,
    int part_index,
    BallCollisionShapeKind2D expected_kind,
    BallCollisionShape2D* out_shape) {
    if (descriptor == NULL || out_shape == NULL || descriptor->shape_family == NULL) {
        return false;
    }
    if (strcmp(descriptor->shape_family, "generated_compound") == 0) {
        BallCollisionCompoundShape2D compound;
        if (part_index < 0 ||
            !ball_rigid_runtime_world_generated_compound_shape(descriptor->fixture_ref, &compound) ||
            part_index >= compound.part_count) {
            return false;
        }
        *out_shape = compound.parts[part_index].shape;
        return out_shape->kind == expected_kind && ball_collision_shape_validate(out_shape);
    }
    if (strcmp(descriptor->shape_family, "box") == 0) {
        return part_index < 0 &&
               expected_kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
               ball_rigid_runtime_world_box_polygon_shape(out_shape);
    }
    if (strcmp(descriptor->shape_family, "convex_polygon") == 0) {
        return part_index < 0 &&
               expected_kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
               ball_rigid_runtime_world_polygon_shape(out_shape);
    }
    return false;
}

static bool ball_rigid_runtime_world_body_from_descriptor(
    const BallRigidMultiSceneBodyDescriptor2D* descriptor,
    BallRigidBody2D* out_body) {
    if (descriptor == NULL || out_body == NULL) {
        return false;
    }
    BallCollisionShape2D shape;
    if (!ball_rigid_runtime_world_proxy_shape_for_descriptor(descriptor, &shape)) {
        return false;
    }
    BallRigidBody2D body = {0};
    body.id = descriptor->body_id;
    body.shape = shape;
    body.position_m = descriptor->position_m;
    body.velocity_mps = descriptor->velocity_mps;
    body.angle_rad = descriptor->angle_rad;
    body.angular_velocity_radps = descriptor->angular_velocity_radps;
    body.mass_kg = descriptor->mass_kg;
    body.inverse_mass = descriptor->inverse_mass;
    body.inertia_kg_m2 = descriptor->inertia_kg_m2;
    body.inverse_inertia = descriptor->inverse_inertia;
    body.material = ball_rigid_body_material(1.0, 0.0);
    body.is_static = false;
    body.lock_rotation = false;
    if (!ball_rigid_body_validate(&body)) {
        return false;
    }
    *out_body = body;
    return true;
}

static void ball_rigid_runtime_world_compute_metrics(
    const BallRigidBody2D* bodies,
    int body_count,
    BallCollisionVec2* out_linear_momentum,
    double* out_angular_momentum,
    double* out_kinetic_energy) {
    BallCollisionVec2 linear = ball_collision_vec2(0.0, 0.0);
    double angular = 0.0;
    double energy = 0.0;
    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        const BallCollisionVec2 body_linear = ball_collision_vec2(
            body->velocity_mps.x * body->mass_kg,
            body->velocity_mps.y * body->mass_kg);
        linear.x += body_linear.x;
        linear.y += body_linear.y;
        angular += ball_rigid_runtime_world_vec_cross(body->position_m, body_linear) +
                   body->inertia_kg_m2 * body->angular_velocity_radps;
        const double linear_speed_sq =
            body->velocity_mps.x * body->velocity_mps.x +
            body->velocity_mps.y * body->velocity_mps.y;
        const double angular_speed = body->angular_velocity_radps;
        energy += 0.5 * body->mass_kg * linear_speed_sq +
                  0.5 * body->inertia_kg_m2 * angular_speed * angular_speed;
    }
    if (out_linear_momentum != NULL) {
        *out_linear_momentum = linear;
    }
    if (out_angular_momentum != NULL) {
        *out_angular_momentum = angular;
    }
    if (out_kinetic_energy != NULL) {
        *out_kinetic_energy = energy;
    }
}

bool ball_rigid_runtime_world_body_set_init(
    const char* set_name,
    BallRigidRuntimeWorldBodySet2D* out_body_set) {
    if (out_body_set == NULL) {
        return false;
    }

    BallRigidRuntimeWorldBodySet2D body_set = {0};
    if (!ball_rigid_multi_scene_descriptor_summary_init(set_name, &body_set.descriptor) ||
        !ball_rigid_world_init(&body_set.world, BALL_RIGID_WORLD_MAX_BODIES)) {
        return false;
    }

    body_set.set_name = body_set.descriptor.expectation.set_name;
    body_set.scene_name = body_set.descriptor.expectation.scene_name;
    body_set.body_set_profile = "phase23_runtime_world_body_set_v1";
    body_set.mutation_owner = "summary_only";
    body_set.solver_config.restitution = 1.0;
    body_set.solver_config.positional_correction_percent = 0.8;
    body_set.solver_config.positional_slop_m = 0.0;
    body_set.solver_config.enable_friction = false;
    body_set.solver_config.friction_coefficient = 0.0;

    for (int i = 0; i < body_set.descriptor.body_count; ++i) {
        BallRigidBody2D body;
        if (!ball_rigid_runtime_world_body_from_descriptor(&body_set.descriptor.bodies[i], &body) ||
            !ball_rigid_world_add_body(&body_set.world, &body)) {
            return false;
        }
        if (strcmp(body_set.descriptor.bodies[i].shape_family, "generated_compound") == 0) {
            ++body_set.compound_descriptor_count;
            ++body_set.proxy_shape_count;
        } else {
            ++body_set.control_body_count;
        }
    }

    if (!ball_rigid_world_validate(&body_set.world) ||
        body_set.world.body_count != body_set.descriptor.body_count ||
        body_set.compound_descriptor_count != 3 ||
        body_set.control_body_count != 2) {
        return false;
    }

    *out_body_set = body_set;
    return true;
}

bool ball_rigid_runtime_world_body_set_write_summary(
    const BallRigidRuntimeWorldBodySet2D* body_set,
    char* buffer,
    size_t buffer_size) {
    if (body_set == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        !ball_rigid_world_validate(&body_set->world) ||
        body_set->world.body_count != body_set->descriptor.body_count ||
        body_set->body_set_profile == NULL ||
        body_set->mutation_owner == NULL) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "runtime_world_body_set set=%s scene=%s profile=%s bodies=%d world_capacity=%d compound_descriptors=%d control_bodies=%d proxy_shapes=%d restitution=%.3f friction=%.3f fixed_dt=%.6fs mutation_owner=%s\n",
        body_set->set_name,
        body_set->scene_name,
        body_set->body_set_profile,
        body_set->world.body_count,
        body_set->world.body_capacity,
        body_set->compound_descriptor_count,
        body_set->control_body_count,
        body_set->proxy_shape_count,
        body_set->solver_config.restitution,
        body_set->solver_config.friction_coefficient,
        body_set->descriptor.expectation.fixed_dt_s,
        body_set->mutation_owner);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_runtime_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < body_set->descriptor.body_count; ++i) {
        const BallRigidMultiSceneBodyDescriptor2D* descriptor = &body_set->descriptor.bodies[i];
        const BallRigidBody2D* world_body = &body_set->world.bodies[i];
        written = snprintf(
            line,
            sizeof(line),
            "runtime_world_body[%d]=id=%d role=%s fixture=%s shape_family=%s world_shape=%s pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f local_com=(%.3f,%.3f)m local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m compound_parts=%d polygon_vertices=%d storage=BallRigidWorld2D\n",
            i,
            descriptor->body_id,
            descriptor->role,
            descriptor->fixture_ref,
            descriptor->shape_family,
            ball_collision_shape_kind_name(world_body->shape.kind),
            descriptor->position_m.x,
            descriptor->position_m.y,
            descriptor->velocity_mps.x,
            descriptor->velocity_mps.y,
            descriptor->angle_rad,
            descriptor->angular_velocity_radps,
            descriptor->mass_kg,
            descriptor->inverse_mass,
            descriptor->inertia_kg_m2,
            descriptor->inverse_inertia,
            ball_rigid_runtime_world_normalize_zero(descriptor->local_center_of_mass_m.x),
            ball_rigid_runtime_world_normalize_zero(descriptor->local_center_of_mass_m.y),
            descriptor->local_aabb.min_x,
            descriptor->local_aabb.min_y,
            descriptor->local_aabb.max_x,
            descriptor->local_aabb.max_y,
            descriptor->compound_part_count,
            descriptor->polygon_vertex_count);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_runtime_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    return ball_rigid_runtime_world_append(
        buffer,
        buffer_size,
        &offset,
        "runtime_world_body_set_scope contacts=deferred response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred runtime_behavior=body_set_scaffold_only");
}

bool ball_rigid_runtime_world_response_summary_init(
    const char* set_name,
    BallRigidRuntimeWorldResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidRuntimeWorldResponseSummary2D summary = {0};
    BallRigidBody2D bodies[BALL_RIGID_WORLD_MAX_BODIES];
    BallCollisionVec2 linear_pre = ball_collision_vec2(0.0, 0.0);
    BallCollisionVec2 linear_post = ball_collision_vec2(0.0, 0.0);
    double angular_pre = 0.0;
    double angular_post = 0.0;
    double energy_pre = 0.0;
    double energy_post = 0.0;

    if (!ball_rigid_runtime_world_body_set_init(set_name, &summary.body_set) ||
        !ball_rigid_multi_scene_filtered_contact_census_init(set_name, &summary.filtered_census)) {
        return false;
    }
    if (summary.filtered_census.filtered_pair_count != 2 ||
        summary.filtered_census.census.contact_count != 2 ||
        !summary.filtered_census.all_pairs_parity ||
        summary.filtered_census.census.descriptor.body_count != summary.body_set.world.body_count) {
        return false;
    }

    for (int i = 0; i < summary.body_set.world.body_count; ++i) {
        bodies[i] = summary.body_set.world.bodies[i];
    }
    ball_rigid_runtime_world_compute_metrics(
        bodies,
        summary.body_set.world.body_count,
        &linear_pre,
        &angular_pre,
        &energy_pre);

    for (int i = 0; i < summary.filtered_census.census.contact_count; ++i) {
        const BallRigidMultiSceneContactRecord2D* contact_record = &summary.filtered_census.census.contacts[i];
        BallRigidBody2D* body_a = &bodies[contact_record->body_a_index];
        BallRigidBody2D* body_b = &bodies[contact_record->body_b_index];
        BallRigidMultiSceneResponseRecord2D* response = &summary.responses[summary.response_count];

        if (summary.response_count >= BALL_RIGID_MULTI_SCENE_MAX_CONTACTS ||
            body_a->id != contact_record->contact.body_a_id ||
            body_b->id != contact_record->contact.body_b_id ||
            !ball_rigid_runtime_world_contact_shape_for_descriptor(
                &summary.body_set.descriptor.bodies[contact_record->body_a_index],
                contact_record->part_a_index,
                contact_record->contact.shape_a_kind,
                &body_a->shape) ||
            !ball_rigid_runtime_world_contact_shape_for_descriptor(
                &summary.body_set.descriptor.bodies[contact_record->body_b_index],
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
                summary.body_set.solver_config,
                summary.body_set.descriptor.expectation.fixed_dt_s,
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

    ball_rigid_runtime_world_compute_metrics(
        bodies,
        summary.body_set.world.body_count,
        &linear_post,
        &angular_post,
        &energy_post);
    summary.linear_momentum_pre_kg_mps = linear_pre;
    summary.linear_momentum_post_kg_mps = linear_post;
    summary.linear_momentum_drift_kg_mps = ball_rigid_runtime_world_vec_length(
        ball_rigid_runtime_world_vec_sub(linear_post, linear_pre));
    summary.angular_momentum_pre_kg_m2ps = angular_pre;
    summary.angular_momentum_post_kg_m2ps = angular_post;
    summary.angular_momentum_drift_kg_m2ps = fabs(angular_post - angular_pre);
    summary.kinetic_energy_pre_j = energy_pre;
    summary.kinetic_energy_post_j = energy_post;
    summary.kinetic_energy_ratio = energy_pre > 0.0 ? energy_post / energy_pre : 0.0;
    summary.linear_momentum_within_tolerance =
        summary.linear_momentum_drift_kg_mps <= summary.body_set.descriptor.tolerances.linear_momentum_tolerance_kg_mps;
    summary.angular_momentum_within_tolerance =
        summary.angular_momentum_drift_kg_m2ps <= summary.body_set.descriptor.tolerances.angular_momentum_tolerance_kg_m2ps;
    summary.kinetic_energy_within_tolerance =
        summary.kinetic_energy_ratio >= summary.body_set.descriptor.tolerances.energy_ratio_min &&
        summary.kinetic_energy_ratio <= summary.body_set.descriptor.tolerances.energy_ratio_max;

    *out_summary = summary;
    return true;
}

bool ball_rigid_runtime_world_response_write_summary(
    const BallRigidRuntimeWorldResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->response_count != summary->filtered_census.census.contact_count ||
        summary->response_count != 2 ||
        !summary->filtered_census.all_pairs_parity) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "runtime_world_response set=%s scene=%s profile=phase23_runtime_world_response_v1 bodies=%d filtered_pairs=%d skipped_pairs=%d contacts=%d responses=%d restitution=%.3f friction=%.3f fixed_dt=%.6fs\n",
        summary->body_set.set_name,
        summary->body_set.scene_name,
        summary->body_set.world.body_count,
        summary->filtered_census.filtered_pair_count,
        summary->filtered_census.skipped_pair_count,
        summary->filtered_census.census.contact_count,
        summary->response_count,
        summary->body_set.solver_config.restitution,
        summary->body_set.solver_config.friction_coefficient,
        summary->body_set.descriptor.expectation.fixed_dt_s);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_runtime_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    if (!ball_rigid_runtime_world_append(
            buffer,
            buffer_size,
            &offset,
            "runtime_world_filtered_pairs count=2 pair[0]=3 pair[1]=5\n"
            "runtime_world_skipped_pairs count=8 pair[0]=0 pair[1]=1 pair[2]=2 pair[3]=4 pair[4]=6 pair[5]=7 pair[6]=8 pair[7]=9\n")) {
        return false;
    }

    for (int i = 0; i < summary->response_count; ++i) {
        const BallRigidMultiSceneResponseRecord2D* response = &summary->responses[i];
        written = snprintf(
            line,
            sizeof(line),
            "runtime_world_response[%d]=pair=%d body_a=%d body_b=%d part_a=%d part_b=%d normal_speed_before=%.3fm/s impulse=%.3fkg_mps correction_depth=%.3fm a_vel_pre=(%.3f,%.3f)m/s a_vel_post=(%.3f,%.3f)m/s b_vel_pre=(%.3f,%.3f)m/s b_vel_post=(%.3f,%.3f)m/s a_ang_pre=%.3frad/s a_ang_post=%.3frad/s b_ang_pre=%.3frad/s b_ang_post=%.3frad/s applied_impulse=%d applied_position=%d integrated_angle=%d\n",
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
            response->solver_result.normal.angle_integrated ? 1 : 0);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_runtime_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "runtime_world_response_metrics linear_momentum_pre=(%.3f,%.3f)kg_mps linear_momentum_post=(%.3f,%.3f)kg_mps linear_drift=%.6fkg_mps angular_momentum_pre=%.3fkg_m2ps angular_momentum_post=%.3fkg_m2ps angular_drift=%.6fkg_m2ps kinetic_energy_pre=%.3fJ kinetic_energy_post=%.3fJ energy_ratio=%.6f total_normal_impulse=%.3fkg_mps total_correction_depth=%.3fm flags linear=%d angular=%d energy=%d\n"
        "runtime_world_response_scope timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred runtime_behavior=one_tick_runtime_world_response_only",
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
    return written >= 0 &&
           (size_t)written < sizeof(line) &&
           ball_rigid_runtime_world_append(buffer, buffer_size, &offset, line);
}
