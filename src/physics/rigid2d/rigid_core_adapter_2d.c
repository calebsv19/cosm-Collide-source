#include "physics/rigid2d/rigid_core_adapter_2d.h"

#include "physics/collision2d/collision_core_adapter_2d.h"

static bool ball_rigid_core_adapter_manifold_to_core(
    const BallContactManifold2D* manifold,
    CoreCollision2DManifold* out_manifold) {
    if (manifold == NULL || out_manifold == NULL) {
        return false;
    }
    if (manifold->contact_point_count < 0 || manifold->contact_point_count > CORE_COLLISION2D_MAX_CONTACT_POINTS) {
        return false;
    }

    CoreCollision2DVec2 points[CORE_COLLISION2D_MAX_CONTACT_POINTS] = {0};
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        points[i] = ball_collision_core_adapter_to_core_vec2(manifold->contact_points_m[i]);
    }

    return core_collision2d_manifold_init(
        out_manifold,
        manifold->body_a_id,
        manifold->body_b_id,
        ball_collision_core_adapter_to_core_shape_kind(manifold->shape_a_kind),
        ball_collision_core_adapter_to_core_shape_kind(manifold->shape_b_kind),
        ball_collision_core_adapter_to_core_vec2(manifold->normal_from_a_to_b),
        manifold->penetration_depth_m,
        points,
        manifold->contact_point_count);
}

static void ball_rigid_core_adapter_result_from_core(
    const CoreRigid2DSolverResult* core_result,
    BallRigidSolverResult2D* out_result) {
    out_result->impulse_applied = core_result->impulse_applied;
    out_result->positional_correction_applied = core_result->positional_correction_applied;
    out_result->friction_applied = core_result->friction_applied;
    out_result->normal_speed_before_mps = core_result->normal_speed_before_mps;
    out_result->normal_impulse_kg_mps = core_result->normal_impulse_kg_mps;
    out_result->correction_depth_m = core_result->correction_depth_m;
    out_result->position_correction_a_m =
        ball_collision_core_adapter_from_core_vec2(core_result->position_correction_a_m);
    out_result->position_correction_b_m =
        ball_collision_core_adapter_from_core_vec2(core_result->position_correction_b_m);
}

static void ball_rigid_core_adapter_angular_result_from_core(
    const CoreRigid2DAngularSolverResult* core_result,
    BallRigidSolverAngularResult2D* out_result) {
    out_result->impulse_applied = core_result->impulse_applied;
    out_result->positional_correction_applied = core_result->positional_correction_applied;
    out_result->angle_integrated = core_result->angle_integrated;
    out_result->normal_speed_before_mps = core_result->normal_speed_before_mps;
    out_result->normal_impulse_kg_mps = core_result->normal_impulse_kg_mps;
    out_result->angular_denominator = core_result->angular_denominator;
    out_result->contact_offset_a_cross_normal = core_result->contact_offset_a_cross_normal;
    out_result->contact_offset_b_cross_normal = core_result->contact_offset_b_cross_normal;
    out_result->angular_impulse_a_radps = core_result->angular_impulse_a_radps;
    out_result->angular_impulse_b_radps = core_result->angular_impulse_b_radps;
    out_result->angle_delta_a_rad = core_result->angle_delta_a_rad;
    out_result->angle_delta_b_rad = core_result->angle_delta_b_rad;
    out_result->correction_depth_m = core_result->correction_depth_m;
    out_result->contact_point_m = ball_collision_core_adapter_from_core_vec2(core_result->contact_point_m);
    out_result->position_correction_a_m =
        ball_collision_core_adapter_from_core_vec2(core_result->position_correction_a_m);
    out_result->position_correction_b_m =
        ball_collision_core_adapter_from_core_vec2(core_result->position_correction_b_m);
}

CoreRigid2DMaterial ball_rigid_core_adapter_material_to_core(BallRigidBodyMaterial2D material) {
    return core_rigid2d_material(material.restitution, material.friction);
}

BallRigidBodyMaterial2D ball_rigid_core_adapter_material_from_core(CoreRigid2DMaterial material) {
    return ball_rigid_body_material(material.restitution, material.friction);
}

CoreRigid2DSolverConfig ball_rigid_core_adapter_solver_config_to_core(BallRigidSolverConfig2D config) {
    CoreRigid2DSolverConfig core_config = {0};
    core_config.restitution = config.restitution;
    core_config.positional_correction_percent = config.positional_correction_percent;
    core_config.positional_slop_m = config.positional_slop_m;
    core_config.enable_friction = config.enable_friction;
    core_config.friction_coefficient = config.friction_coefficient;
    return core_config;
}

BallRigidSolverConfig2D ball_rigid_core_adapter_solver_config_from_core(CoreRigid2DSolverConfig config) {
    BallRigidSolverConfig2D local_config = {0};
    local_config.restitution = config.restitution;
    local_config.positional_correction_percent = config.positional_correction_percent;
    local_config.positional_slop_m = config.positional_slop_m;
    local_config.enable_friction = config.enable_friction;
    local_config.friction_coefficient = config.friction_coefficient;
    return local_config;
}

bool ball_rigid_core_adapter_body_to_core(const BallRigidBody2D* body, CoreRigid2DBody* out_body) {
    if (body == NULL || out_body == NULL) {
        return false;
    }

    CoreCollision2DShape shape = {0};
    if (!ball_collision_core_adapter_shape_to_core(&body->shape, &shape)) {
        return false;
    }

    CoreRigid2DBody core_body = {0};
    core_body.id = body->id;
    core_body.shape = shape;
    core_body.position_m = ball_collision_core_adapter_to_core_vec2(body->position_m);
    core_body.velocity_mps = ball_collision_core_adapter_to_core_vec2(body->velocity_mps);
    core_body.angle_rad = body->angle_rad;
    core_body.angular_velocity_radps = body->angular_velocity_radps;
    core_body.mass_kg = body->mass_kg;
    core_body.inverse_mass = body->inverse_mass;
    core_body.inertia_kg_m2 = body->inertia_kg_m2;
    core_body.inverse_inertia = body->inverse_inertia;
    core_body.material = ball_rigid_core_adapter_material_to_core(body->material);
    core_body.is_static = body->is_static;
    core_body.lock_rotation = body->lock_rotation;

    *out_body = core_body;
    return true;
}

bool ball_rigid_core_adapter_body_from_core(const CoreRigid2DBody* body, BallRigidBody2D* out_body) {
    if (body == NULL || out_body == NULL) {
        return false;
    }

    BallCollisionShape2D shape = {0};
    if (!ball_collision_core_adapter_shape_from_core(&body->shape, &shape)) {
        return false;
    }

    BallRigidBody2D local_body = {0};
    local_body.id = body->id;
    local_body.shape = shape;
    local_body.position_m = ball_collision_core_adapter_from_core_vec2(body->position_m);
    local_body.velocity_mps = ball_collision_core_adapter_from_core_vec2(body->velocity_mps);
    local_body.angle_rad = body->angle_rad;
    local_body.angular_velocity_radps = body->angular_velocity_radps;
    local_body.mass_kg = body->mass_kg;
    local_body.inverse_mass = body->inverse_mass;
    local_body.inertia_kg_m2 = body->inertia_kg_m2;
    local_body.inverse_inertia = body->inverse_inertia;
    local_body.material = ball_rigid_core_adapter_material_from_core(body->material);
    local_body.is_static = body->is_static;
    local_body.lock_rotation = body->lock_rotation;

    *out_body = local_body;
    return true;
}

double ball_rigid_core_adapter_compute_circle_inertia(double mass_kg, double radius_m) {
    return core_rigid2d_body_compute_circle_inertia(mass_kg, radius_m);
}

double ball_rigid_core_adapter_compute_box_inertia(double mass_kg, double half_width_m, double half_height_m) {
    return core_rigid2d_body_compute_box_inertia(mass_kg, half_width_m, half_height_m);
}

double ball_rigid_core_adapter_compute_polygon_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count) {
    CoreCollision2DVec2 core_vertices[CORE_COLLISION2D_MAX_POLYGON_VERTICES] = {0};
    if (vertices == NULL ||
        vertex_count < 0 ||
        vertex_count > CORE_COLLISION2D_MAX_POLYGON_VERTICES) {
        return 0.0;
    }
    for (int i = 0; i < vertex_count; ++i) {
        core_vertices[i] = ball_collision_core_adapter_to_core_vec2(vertices[i]);
    }
    return core_rigid2d_body_compute_polygon_inertia(mass_kg, core_vertices, vertex_count);
}

double ball_rigid_core_adapter_compute_shape_inertia(double mass_kg, const BallCollisionShape2D* shape) {
    CoreCollision2DShape core_shape = {0};
    if (!ball_collision_core_adapter_shape_to_core(shape, &core_shape)) {
        return 0.0;
    }
    return core_rigid2d_body_compute_shape_inertia(mass_kg, &core_shape);
}

bool ball_rigid_core_adapter_body_init_dynamic(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material) {
    CoreCollision2DShape core_shape = {0};
    CoreRigid2DBody core_body = {0};
    if (!ball_collision_core_adapter_shape_to_core(&shape, &core_shape) ||
        !core_rigid2d_body_init_dynamic(
            &core_body,
            id,
            core_shape,
            ball_collision_core_adapter_to_core_vec2(position_m),
            ball_collision_core_adapter_to_core_vec2(velocity_mps),
            mass_kg,
            ball_rigid_core_adapter_material_to_core(material))) {
        return false;
    }
    return ball_rigid_core_adapter_body_from_core(&core_body, out_body);
}

bool ball_rigid_core_adapter_body_init_static(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallRigidBodyMaterial2D material) {
    CoreCollision2DShape core_shape = {0};
    CoreRigid2DBody core_body = {0};
    if (!ball_collision_core_adapter_shape_to_core(&shape, &core_shape) ||
        !core_rigid2d_body_init_static(
            &core_body,
            id,
            core_shape,
            ball_collision_core_adapter_to_core_vec2(position_m),
            angle_rad,
            ball_rigid_core_adapter_material_to_core(material))) {
        return false;
    }
    return ball_rigid_core_adapter_body_from_core(&core_body, out_body);
}

bool ball_rigid_core_adapter_body_set_mass(BallRigidBody2D* body, double mass_kg) {
    CoreRigid2DBody core_body = {0};
    if (!ball_rigid_core_adapter_body_to_core(body, &core_body) ||
        !core_rigid2d_body_set_mass(&core_body, mass_kg)) {
        return false;
    }
    return ball_rigid_core_adapter_body_from_core(&core_body, body);
}

bool ball_rigid_core_adapter_solver_apply_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    BallRigidSolverResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    CoreRigid2DBody core_a = {0};
    CoreRigid2DBody core_b = {0};
    CoreCollision2DManifold core_manifold = {0};
    CoreRigid2DSolverResult core_result = {0};
    if (!ball_rigid_core_adapter_body_to_core(body_a, &core_a) ||
        !ball_rigid_core_adapter_body_to_core(body_b, &core_b) ||
        !ball_rigid_core_adapter_manifold_to_core(manifold, &core_manifold) ||
        !core_rigid2d_solver_apply_contact(
            &core_a,
            &core_b,
            &core_manifold,
            ball_rigid_core_adapter_solver_config_to_core(config),
            &core_result)) {
        return false;
    }

    if (!ball_rigid_core_adapter_body_from_core(&core_a, body_a) ||
        !ball_rigid_core_adapter_body_from_core(&core_b, body_b)) {
        return false;
    }
    ball_rigid_core_adapter_result_from_core(&core_result, out_result);
    return true;
}

bool ball_rigid_core_adapter_solver_apply_contact_angular(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverAngularResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    CoreRigid2DBody core_a = {0};
    CoreRigid2DBody core_b = {0};
    CoreCollision2DManifold core_manifold = {0};
    CoreRigid2DAngularSolverResult core_result = {0};
    if (!ball_rigid_core_adapter_body_to_core(body_a, &core_a) ||
        !ball_rigid_core_adapter_body_to_core(body_b, &core_b) ||
        !ball_rigid_core_adapter_manifold_to_core(manifold, &core_manifold) ||
        !core_rigid2d_solver_apply_contact_angular(
            &core_a,
            &core_b,
            &core_manifold,
            ball_rigid_core_adapter_solver_config_to_core(config),
            dt_seconds,
            &core_result)) {
        return false;
    }

    if (!ball_rigid_core_adapter_body_from_core(&core_a, body_a) ||
        !ball_rigid_core_adapter_body_from_core(&core_b, body_b)) {
        return false;
    }
    ball_rigid_core_adapter_angular_result_from_core(&core_result, out_result);
    return true;
}

bool ball_rigid_core_adapter_solver_apply_contact_friction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverFrictionResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    CoreRigid2DBody core_a = {0};
    CoreRigid2DBody core_b = {0};
    CoreCollision2DManifold core_manifold = {0};
    CoreRigid2DFrictionSolverResult core_result = {0};
    if (!ball_rigid_core_adapter_body_to_core(body_a, &core_a) ||
        !ball_rigid_core_adapter_body_to_core(body_b, &core_b) ||
        !ball_rigid_core_adapter_manifold_to_core(manifold, &core_manifold) ||
        !core_rigid2d_solver_apply_contact_friction(
            &core_a,
            &core_b,
            &core_manifold,
            ball_rigid_core_adapter_solver_config_to_core(config),
            dt_seconds,
            &core_result)) {
        return false;
    }

    if (!ball_rigid_core_adapter_body_from_core(&core_a, body_a) ||
        !ball_rigid_core_adapter_body_from_core(&core_b, body_b)) {
        return false;
    }
    ball_rigid_core_adapter_angular_result_from_core(&core_result.normal, &out_result->normal);
    out_result->friction_applied = core_result.friction_applied;
    out_result->friction_clamped = core_result.friction_clamped;
    out_result->tangent_speed_before_mps = core_result.tangent_speed_before_mps;
    out_result->tangent_impulse_kg_mps = core_result.tangent_impulse_kg_mps;
    out_result->max_tangent_impulse_kg_mps = core_result.max_tangent_impulse_kg_mps;
    out_result->tangent_denominator = core_result.tangent_denominator;
    out_result->contact_offset_a_cross_tangent = core_result.contact_offset_a_cross_tangent;
    out_result->contact_offset_b_cross_tangent = core_result.contact_offset_b_cross_tangent;
    out_result->angular_friction_a_radps = core_result.angular_friction_a_radps;
    out_result->angular_friction_b_radps = core_result.angular_friction_b_radps;
    out_result->tangent = ball_collision_core_adapter_from_core_vec2(core_result.tangent);
    return true;
}
