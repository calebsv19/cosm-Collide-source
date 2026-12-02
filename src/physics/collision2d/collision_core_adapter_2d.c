#include "physics/collision2d/collision_core_adapter_2d.h"

CoreCollision2DVec2 ball_collision_core_adapter_to_core_vec2(BallCollisionVec2 value) {
    return core_collision2d_vec2(value.x, value.y);
}

BallCollisionVec2 ball_collision_core_adapter_from_core_vec2(CoreCollision2DVec2 value) {
    return ball_collision_vec2(value.x, value.y);
}

CoreCollision2DShapeKind ball_collision_core_adapter_to_core_shape_kind(BallCollisionShapeKind2D kind) {
    switch (kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return CORE_COLLISION2D_SHAPE_CIRCLE;
        case BALL_COLLISION_SHAPE_BOX:
            return CORE_COLLISION2D_SHAPE_BOX;
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            return CORE_COLLISION2D_SHAPE_CONVEX_POLYGON;
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return CORE_COLLISION2D_SHAPE_INVALID;
    }
}

BallCollisionShapeKind2D ball_collision_core_adapter_from_core_shape_kind(CoreCollision2DShapeKind kind) {
    switch (kind) {
        case CORE_COLLISION2D_SHAPE_CIRCLE:
            return BALL_COLLISION_SHAPE_CIRCLE;
        case CORE_COLLISION2D_SHAPE_BOX:
            return BALL_COLLISION_SHAPE_BOX;
        case CORE_COLLISION2D_SHAPE_CONVEX_POLYGON:
            return BALL_COLLISION_SHAPE_CONVEX_POLYGON;
        case CORE_COLLISION2D_SHAPE_INVALID:
        default:
            return BALL_COLLISION_SHAPE_INVALID;
    }
}

bool ball_collision_core_adapter_shape_to_core(
    const BallCollisionShape2D* shape,
    CoreCollision2DShape* out_shape) {
    if (shape == NULL || out_shape == NULL) {
        return false;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            *out_shape = core_collision2d_shape_circle_offset(
                shape->data.circle.radius_m,
                ball_collision_core_adapter_to_core_vec2(shape->offset_m));
            return true;

        case BALL_COLLISION_SHAPE_BOX:
            *out_shape = core_collision2d_shape_box_offset(
                shape->data.box.half_width_m,
                shape->data.box.half_height_m,
                ball_collision_core_adapter_to_core_vec2(shape->offset_m));
            return true;

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            CoreCollision2DVec2 vertices[CORE_COLLISION2D_MAX_POLYGON_VERTICES] = {0};
            if (shape->data.polygon.vertex_count < 0 ||
                shape->data.polygon.vertex_count > CORE_COLLISION2D_MAX_POLYGON_VERTICES) {
                return false;
            }
            for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
                vertices[i] = ball_collision_core_adapter_to_core_vec2(shape->data.polygon.vertices[i]);
            }
            *out_shape = core_collision2d_shape_convex_polygon_offset(
                vertices,
                shape->data.polygon.vertex_count,
                ball_collision_core_adapter_to_core_vec2(shape->offset_m));
            return true;
        }

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

bool ball_collision_core_adapter_shape_from_core(
    const CoreCollision2DShape* shape,
    BallCollisionShape2D* out_shape) {
    if (shape == NULL || out_shape == NULL) {
        return false;
    }

    switch (shape->kind) {
        case CORE_COLLISION2D_SHAPE_CIRCLE:
            *out_shape = ball_collision_shape_circle_offset(
                shape->data.circle.radius,
                ball_collision_core_adapter_from_core_vec2(shape->offset));
            return true;

        case CORE_COLLISION2D_SHAPE_BOX:
            *out_shape = ball_collision_shape_box_offset(
                shape->data.box.half_width,
                shape->data.box.half_height,
                ball_collision_core_adapter_from_core_vec2(shape->offset));
            return true;

        case CORE_COLLISION2D_SHAPE_CONVEX_POLYGON: {
            BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES] = {0};
            if (shape->data.polygon.vertex_count < 0 ||
                shape->data.polygon.vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
                return false;
            }
            for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
                vertices[i] = ball_collision_core_adapter_from_core_vec2(shape->data.polygon.vertices[i]);
            }
            *out_shape = ball_collision_shape_convex_polygon_offset(
                vertices,
                shape->data.polygon.vertex_count,
                ball_collision_core_adapter_from_core_vec2(shape->offset));
            return true;
        }

        case CORE_COLLISION2D_SHAPE_INVALID:
        default:
            return false;
    }
}

bool ball_collision_core_adapter_aabb_to_core(
    const BallCollisionAabb2D* aabb,
    CoreCollision2DAabb* out_aabb) {
    if (aabb == NULL || out_aabb == NULL) {
        return false;
    }

    out_aabb->min_x = aabb->min_x;
    out_aabb->min_y = aabb->min_y;
    out_aabb->max_x = aabb->max_x;
    out_aabb->max_y = aabb->max_y;
    return true;
}

bool ball_collision_core_adapter_aabb_from_core(
    const CoreCollision2DAabb* aabb,
    BallCollisionAabb2D* out_aabb) {
    if (aabb == NULL || out_aabb == NULL) {
        return false;
    }

    out_aabb->min_x = aabb->min_x;
    out_aabb->min_y = aabb->min_y;
    out_aabb->max_x = aabb->max_x;
    out_aabb->max_y = aabb->max_y;
    return true;
}

bool ball_collision_core_adapter_compound_shape_to_core(
    const BallCollisionCompoundShape2D* shape,
    CoreCollision2DCompoundShape* out_shape) {
    if (shape == NULL || out_shape == NULL ||
        shape->part_count <= 0 ||
        shape->part_count > CORE_COLLISION2D_MAX_COMPOUND_PARTS) {
        return false;
    }

    CoreCollision2DShape core_parts[CORE_COLLISION2D_MAX_COMPOUND_PARTS] = {0};
    for (int i = 0; i < shape->part_count; ++i) {
        if (!ball_collision_core_adapter_shape_to_core(&shape->parts[i].shape, &core_parts[i])) {
            return false;
        }
    }

    return core_collision2d_compound_shape_init(out_shape, core_parts, shape->part_count);
}

bool ball_collision_core_adapter_compound_shape_from_core(
    const CoreCollision2DCompoundShape* shape,
    BallCollisionCompoundShape2D* out_shape) {
    if (shape == NULL || out_shape == NULL ||
        shape->part_count <= 0 ||
        shape->part_count > BALL_COLLISION_COMPOUND_MAX_PARTS) {
        return false;
    }

    BallCollisionShape2D parts[BALL_COLLISION_COMPOUND_MAX_PARTS] = {0};
    for (int i = 0; i < shape->part_count; ++i) {
        if (!ball_collision_core_adapter_shape_from_core(&shape->parts[i].shape, &parts[i])) {
            return false;
        }
    }

    return ball_collision_compound_shape_init(out_shape, parts, shape->part_count);
}

bool ball_collision_core_adapter_compound_shape_aabb(
    const BallCollisionCompoundShape2D* shape,
    BallCollisionAabb2D* out_aabb) {
    if (out_aabb == NULL) {
        return false;
    }

    CoreCollision2DCompoundShape core_shape = core_collision2d_compound_shape_zero();
    CoreCollision2DAabb core_aabb = {0};
    if (!ball_collision_core_adapter_compound_shape_to_core(shape, &core_shape) ||
        !core_collision2d_compound_shape_aabb(&core_shape, &core_aabb)) {
        return false;
    }

    return ball_collision_core_adapter_aabb_from_core(&core_aabb, out_aabb);
}

bool ball_collision_core_adapter_compound_mass_properties(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    BallCollisionCompoundMassProperties2D* out_properties) {
    if (out_properties == NULL) {
        return false;
    }

    CoreCollision2DCompoundShape core_shape = core_collision2d_compound_shape_zero();
    CoreCollision2DCompoundMassProperties core_properties = {0};
    if (!ball_collision_core_adapter_compound_shape_to_core(shape, &core_shape) ||
        !core_collision2d_compound_shape_mass_properties(
            &core_shape,
            density_kg_per_m2,
            &core_properties)) {
        return false;
    }

    BallCollisionCompoundMassProperties2D properties = {0};
    properties.density_kg_per_m2 = core_properties.density;
    properties.total_area_m2 = core_properties.total_area;
    properties.total_mass_kg = core_properties.total_mass;
    properties.center_of_mass_m =
        ball_collision_core_adapter_from_core_vec2(core_properties.center_of_mass);
    properties.inertia_kg_m2 = core_properties.inertia;
    properties.inverse_mass = core_properties.inverse_mass;
    properties.inverse_inertia = core_properties.inverse_inertia;
    if (!ball_collision_core_adapter_aabb_from_core(&core_properties.local_aabb, &properties.local_aabb)) {
        return false;
    }

    *out_properties = properties;
    return true;
}

bool ball_collision_core_adapter_manifold_from_core(
    const CoreCollision2DManifold* manifold,
    BallContactManifold2D* out_manifold) {
    if (manifold == NULL || out_manifold == NULL) {
        return false;
    }

    BallCollisionVec2 contact_points[BALL_CONTACT_MAX_POINTS_2D] = {0};
    if (manifold->contact_point_count < 0 || manifold->contact_point_count > BALL_CONTACT_MAX_POINTS_2D) {
        return false;
    }
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        contact_points[i] = ball_collision_core_adapter_from_core_vec2(manifold->contact_points[i]);
    }

    return ball_contact_manifold_init(
        out_manifold,
        manifold->body_a_id,
        manifold->body_b_id,
        ball_collision_core_adapter_from_core_shape_kind(manifold->shape_a_kind),
        ball_collision_core_adapter_from_core_shape_kind(manifold->shape_b_kind),
        ball_collision_core_adapter_from_core_vec2(manifold->normal_from_a_to_b),
        manifold->penetration_depth,
        contact_points,
        manifold->contact_point_count);
}

bool ball_collision_core_adapter_shape_aabb(
    const BallCollisionShape2D* shape,
    BallCollisionAabb2D* out_aabb) {
    CoreCollision2DShape core_shape = {0};
    CoreCollision2DAabb core_aabb = {0};
    if (!ball_collision_core_adapter_shape_to_core(shape, &core_shape) ||
        !core_collision2d_shape_aabb(&core_shape, &core_aabb)) {
        return false;
    }
    return ball_collision_core_adapter_aabb_from_core(&core_aabb, out_aabb);
}

int ball_collision_core_adapter_contact_circle_circle(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double radius_a_m,
    BallCollisionVec2 center_b_m,
    double radius_b_m,
    BallContactManifold2D* out_manifold) {
    if (out_manifold == NULL) {
        return -1;
    }

    CoreCollision2DManifold core_manifold = core_collision2d_manifold_zero();
    const int count = core_collision2d_contact_circle_circle(
        body_a_id,
        body_b_id,
        ball_collision_core_adapter_to_core_vec2(center_a_m),
        radius_a_m,
        ball_collision_core_adapter_to_core_vec2(center_b_m),
        radius_b_m,
        &core_manifold);
    if (count <= 0) {
        return count;
    }
    return ball_collision_core_adapter_manifold_from_core(&core_manifold, out_manifold) ? count : -1;
}

int ball_collision_core_adapter_contact_box_box_axis_aligned(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double half_width_a_m,
    double half_height_a_m,
    BallCollisionVec2 center_b_m,
    double half_width_b_m,
    double half_height_b_m,
    BallContactManifold2D* out_manifold) {
    if (out_manifold == NULL) {
        return -1;
    }

    CoreCollision2DManifold core_manifold = core_collision2d_manifold_zero();
    const int count = core_collision2d_contact_box_box_axis_aligned(
        body_a_id,
        body_b_id,
        ball_collision_core_adapter_to_core_vec2(center_a_m),
        half_width_a_m,
        half_height_a_m,
        ball_collision_core_adapter_to_core_vec2(center_b_m),
        half_width_b_m,
        half_height_b_m,
        &core_manifold);
    if (count <= 0) {
        return count;
    }
    return ball_collision_core_adapter_manifold_from_core(&core_manifold, out_manifold) ? count : -1;
}

int ball_collision_core_adapter_contact_convex_polygon_polygon(
    int body_a_id,
    int body_b_id,
    const BallCollisionVec2* local_vertices_a,
    int vertex_count_a,
    BallCollisionVec2 position_a_m,
    double angle_a_rad,
    const BallCollisionVec2* local_vertices_b,
    int vertex_count_b,
    BallCollisionVec2 position_b_m,
    double angle_b_rad,
    BallContactManifold2D* out_manifold) {
    CoreCollision2DVec2 core_vertices_a[CORE_COLLISION2D_MAX_POLYGON_VERTICES] = {0};
    CoreCollision2DVec2 core_vertices_b[CORE_COLLISION2D_MAX_POLYGON_VERTICES] = {0};

    if (local_vertices_a == NULL ||
        local_vertices_b == NULL ||
        out_manifold == NULL ||
        vertex_count_a < 0 ||
        vertex_count_a > CORE_COLLISION2D_MAX_POLYGON_VERTICES ||
        vertex_count_b < 0 ||
        vertex_count_b > CORE_COLLISION2D_MAX_POLYGON_VERTICES) {
        return -1;
    }
    for (int i = 0; i < vertex_count_a; ++i) {
        core_vertices_a[i] = ball_collision_core_adapter_to_core_vec2(local_vertices_a[i]);
    }
    for (int i = 0; i < vertex_count_b; ++i) {
        core_vertices_b[i] = ball_collision_core_adapter_to_core_vec2(local_vertices_b[i]);
    }

    CoreCollision2DManifold core_manifold = core_collision2d_manifold_zero();
    const int count = core_collision2d_contact_convex_polygon_polygon(
        body_a_id,
        body_b_id,
        core_vertices_a,
        vertex_count_a,
        ball_collision_core_adapter_to_core_vec2(position_a_m),
        angle_a_rad,
        core_vertices_b,
        vertex_count_b,
        ball_collision_core_adapter_to_core_vec2(position_b_m),
        angle_b_rad,
        &core_manifold);
    if (count <= 0) {
        return count;
    }
    return ball_collision_core_adapter_manifold_from_core(&core_manifold, out_manifold) ? count : -1;
}
