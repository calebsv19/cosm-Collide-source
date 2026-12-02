#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

static bool ball_rigid_multi_scene_generated_body(
    BallRigidMultiSceneBodyDescriptor2D* out_body,
    int body_id,
    const char* role,
    const char* fixture_name,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    BallCollisionMaskDecomposition2D decomposition;
    BallCollisionCompoundShape2D compound_shape;
    BallCollisionCompoundMassProperties2D mass_properties;

    if (out_body == NULL ||
        !ball_collision_mask_decompose_named(fixture_name, &decomposition) ||
        !ball_collision_mask_decomposition_to_compound_shape(&decomposition, &compound_shape) ||
        !ball_collision_compound_shape_compute_mass_properties(&compound_shape, 1.0, &mass_properties)) {
        return false;
    }

    *out_body = (BallRigidMultiSceneBodyDescriptor2D){
        .body_id = body_id,
        .role = role,
        .fixture_ref = fixture_name,
        .shape_family = "generated_compound",
        .position_m = position_m,
        .velocity_mps = velocity_mps,
        .angle_rad = 0.0,
        .angular_velocity_radps = 0.0,
        .mass_kg = mass_properties.total_mass_kg,
        .inverse_mass = mass_properties.inverse_mass,
        .inertia_kg_m2 = mass_properties.inertia_kg_m2,
        .inverse_inertia = mass_properties.inverse_inertia,
        .local_center_of_mass_m = mass_properties.center_of_mass_m,
        .local_aabb = mass_properties.local_aabb,
        .compound_part_count = compound_shape.part_count,
        .polygon_vertex_count = 0,
    };
    return true;
}

static bool ball_rigid_multi_scene_box_body(
    BallRigidMultiSceneBodyDescriptor2D* out_body,
    int body_id,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    if (out_body == NULL) {
        return false;
    }
    BallCollisionShape2D shape;
    if (!ball_rigid_multi_scene_box_shape(&shape)) {
        return false;
    }
    const double half_width_m = shape.data.box.half_width_m;
    const double half_height_m = shape.data.box.half_height_m;
    const double area_m2 = (half_width_m * 2.0) * (half_height_m * 2.0);
    const double mass_kg = area_m2;
    const double inertia_kg_m2 = (mass_kg / 12.0) *
        ((half_width_m * 2.0) * (half_width_m * 2.0) + (half_height_m * 2.0) * (half_height_m * 2.0));

    *out_body = (BallRigidMultiSceneBodyDescriptor2D){
        .body_id = body_id,
        .role = "box_control",
        .fixture_ref = "box_control_v1",
        .shape_family = "box",
        .position_m = position_m,
        .velocity_mps = velocity_mps,
        .angle_rad = 0.0,
        .angular_velocity_radps = 0.0,
        .mass_kg = mass_kg,
        .inverse_mass = 1.0 / mass_kg,
        .inertia_kg_m2 = inertia_kg_m2,
        .inverse_inertia = 1.0 / inertia_kg_m2,
        .local_center_of_mass_m = ball_collision_vec2(0.0, 0.0),
        .local_aabb = {-half_width_m, -half_height_m, half_width_m, half_height_m},
        .compound_part_count = 0,
        .polygon_vertex_count = 0,
    };
    return true;
}

static bool ball_rigid_multi_scene_polygon_body(
    BallRigidMultiSceneBodyDescriptor2D* out_body,
    int body_id,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    if (out_body == NULL) {
        return false;
    }
    const int vertex_count = ball_rigid_multi_scene_polygon_vertices(
        vertices,
        BALL_COLLISION_MAX_POLYGON_VERTICES);
    if (vertex_count != 5) {
        return false;
    }

    const double mass_kg = 0.5;
    const double inertia_kg_m2 = ball_rigid_body_compute_polygon_inertia(mass_kg, vertices, vertex_count);

    *out_body = (BallRigidMultiSceneBodyDescriptor2D){
        .body_id = body_id,
        .role = "convex_polygon_control",
        .fixture_ref = "convex_polygon_control_v1",
        .shape_family = "convex_polygon",
        .position_m = position_m,
        .velocity_mps = velocity_mps,
        .angle_rad = 0.0,
        .angular_velocity_radps = 0.0,
        .mass_kg = mass_kg,
        .inverse_mass = 1.0 / mass_kg,
        .inertia_kg_m2 = inertia_kg_m2,
        .inverse_inertia = 1.0 / inertia_kg_m2,
        .local_center_of_mass_m = ball_collision_vec2(0.0, 0.0),
        .local_aabb = {-0.40, -0.30, 0.45, 0.35},
        .compound_part_count = 0,
        .polygon_vertex_count = vertex_count,
    };
    return true;
}

bool ball_rigid_multi_scene_descriptor_summary_init(
    const char* set_name,
    BallRigidMultiSceneDescriptorSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidMultiSceneDescriptorSummary2D summary = {0};
    if (!ball_rigid_agent_scene_expectation_init(set_name, &summary.expectation)) {
        return false;
    }

    summary.body_count = 5;
    summary.tolerances = ball_rigid_pair_response_tolerances_default();
    if (!ball_rigid_multi_scene_generated_body(
            &summary.bodies[0],
            1201,
            "generated_notch_compound",
            "mask_notch_v1",
            ball_collision_vec2(-1.40, 0.00),
            ball_collision_vec2(1.00, 0.00)) ||
        !ball_rigid_multi_scene_generated_body(
            &summary.bodies[1],
            1202,
            "generated_stair_compound",
            "mask_stair_v1",
            ball_collision_vec2(1.30, 0.25),
            ball_collision_vec2(-0.85, -0.10)) ||
        !ball_rigid_multi_scene_generated_body(
            &summary.bodies[2],
            1203,
            "generated_t_compound",
            "mask_t_v1",
            ball_collision_vec2(0.00, 1.05),
            ball_collision_vec2(0.00, -0.75)) ||
        !ball_rigid_multi_scene_box_body(
            &summary.bodies[3],
            1204,
            ball_collision_vec2(0.90, -0.85),
            ball_collision_vec2(-0.55, 0.65)) ||
        !ball_rigid_multi_scene_polygon_body(
            &summary.bodies[4],
            1205,
            ball_collision_vec2(-0.95, -0.80),
            ball_collision_vec2(0.65, 0.55))) {
        return false;
    }

    *out_summary = summary;
    return true;
}

static bool ball_rigid_multi_scene_write_body(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    char* buffer,
    size_t buffer_size,
    size_t* offset) {
    if (body == NULL) {
        return false;
    }
    const double com_x = ball_rigid_multi_scene_normalize_zero(body->local_center_of_mass_m.x);
    const double com_y = ball_rigid_multi_scene_normalize_zero(body->local_center_of_mass_m.y);
    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        offset,
        "multi_scene_body id=%d role=%s fixture=%s shape=%s pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f local_com=(%.3f,%.3f)m local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m compound_parts=%d polygon_vertices=%d\n",
        body->body_id,
        body->role,
        body->fixture_ref,
        body->shape_family,
        body->position_m.x,
        body->position_m.y,
        body->velocity_mps.x,
        body->velocity_mps.y,
        body->angle_rad,
        body->angular_velocity_radps,
        body->mass_kg,
        body->inverse_mass,
        body->inertia_kg_m2,
        body->inverse_inertia,
        com_x,
        com_y,
        body->local_aabb.min_x,
        body->local_aabb.min_y,
        body->local_aabb.max_x,
        body->local_aabb.max_y,
        body->compound_part_count,
        body->polygon_vertex_count);
}

bool ball_rigid_multi_scene_descriptor_write_summary(
    const BallRigidMultiSceneDescriptorSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&summary->expectation) ||
        summary->body_count != 5) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "rigid_multi_scene set=%s scenes=1 first_scene=%s profile=%s\n",
            summary->expectation.set_name,
            summary->expectation.scene_name,
            summary->expectation.expectation_profile) ||
        !ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_descriptor scene=%s class=%s dynamic_bodies=%d static_room_bounds=allowed fixed_dt=%.6fs frames=%d material_restitution=%.3f material_friction=%.3f\n",
            summary->expectation.scene_name,
            summary->expectation.scene_class,
            summary->body_count,
            summary->expectation.fixed_dt_s,
            summary->expectation.timeline_frame_count,
            summary->expectation.restitution,
            summary->expectation.friction)) {
        return false;
    }

    for (int i = 0; i < summary->body_count; ++i) {
        if (!ball_rigid_multi_scene_write_body(&summary->bodies[i], buffer, buffer_size, &offset)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_tolerances linear_momentum=%.6f angular_momentum=%.6f energy_ratio_min=%.6f energy_ratio_max=%.6f separation_slop=%.6fm\n"
        "multi_scene_scope contacts=deferred response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged runtime_behavior=descriptor_only",
        summary->tolerances.linear_momentum_tolerance_kg_mps,
        summary->tolerances.angular_momentum_tolerance_kg_m2ps,
        summary->tolerances.energy_ratio_min,
        summary->tolerances.energy_ratio_max,
        summary->tolerances.separation_slop_m);
}
