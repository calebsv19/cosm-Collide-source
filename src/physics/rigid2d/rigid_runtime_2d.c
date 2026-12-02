#include "physics/rigid2d/rigid_runtime_2d.h"

#include <math.h>
#include <string.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_runtime_internal_2d.h"

static bool ball_rigid_runtime_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static BallCollisionShape2D ball_rigid_runtime_box_shape(double half_width_m, double half_height_m) {
    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_BOX;
    shape.offset_m = ball_collision_vec2(0.0, 0.0);
    shape.data.box.half_width_m = half_width_m;
    shape.data.box.half_height_m = half_height_m;
    return shape;
}

static BallCollisionVec2 ball_rigid_runtime_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_rigid_runtime_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_rigid_runtime_rotate_vec2(BallCollisionVec2 value, double angle_rad) {
    const double cos_angle = cos(angle_rad);
    const double sin_angle = sin(angle_rad);
    return ball_collision_vec2(
        value.x * cos_angle - value.y * sin_angle,
        value.x * sin_angle + value.y * cos_angle);
}

static BallCollisionVec2 ball_rigid_runtime_compound_center_of_mass(
    const BallRigidRuntime2D* runtime) {
    return ball_rigid_runtime_vec2_add(
        runtime->compound_position_m,
        ball_rigid_runtime_rotate_vec2(
            runtime->compound_mass_properties.center_of_mass_m,
            runtime->compound_angle_rad));
}

static bool ball_rigid_runtime_compound_proxy_shape(
    const BallCollisionCompoundShape2D* compound,
    const BallCompoundRoomContactRecord2D* contact_record,
    BallCollisionShape2D* out_shape) {
    if (!ball_collision_compound_shape_validate(compound) ||
        contact_record == NULL ||
        out_shape == NULL ||
        contact_record->part_index < 0 ||
        contact_record->part_index >= compound->part_count) {
        return false;
    }

    const BallCollisionShape2D* part = &compound->parts[contact_record->part_index].shape;
    switch (contact_record->manifold.shape_a_kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            if (part->kind != BALL_COLLISION_SHAPE_CIRCLE) {
                return false;
            }
            *out_shape = ball_collision_shape_circle(part->data.circle.radius_m);
            return ball_collision_shape_validate(out_shape);

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            if (part->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
                *out_shape = ball_collision_shape_convex_polygon(
                    part->data.polygon.vertices,
                    part->data.polygon.vertex_count);
                return ball_collision_shape_validate(out_shape);
            }
            if (part->kind == BALL_COLLISION_SHAPE_BOX) {
                const double half_width = part->data.box.half_width_m;
                const double half_height = part->data.box.half_height_m;
                const BallCollisionVec2 vertices[4] = {
                    {-half_width, -half_height},
                    {half_width, -half_height},
                    {half_width, half_height},
                    {-half_width, half_height},
                };
                *out_shape = ball_collision_shape_convex_polygon(vertices, 4);
                return ball_collision_shape_validate(out_shape);
            }
            return false;

        case BALL_COLLISION_SHAPE_BOX:
            if (part->kind != BALL_COLLISION_SHAPE_BOX) {
                return false;
            }
            *out_shape = ball_collision_shape_box(
                part->data.box.half_width_m,
                part->data.box.half_height_m);
            return ball_collision_shape_validate(out_shape);

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

static bool ball_rigid_runtime_init_compound_proxy_body(
    const BallRigidRuntime2D* runtime,
    const BallCompoundRoomContactRecord2D* contact_record,
    BallRigidBody2D* out_body) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !runtime->has_compound_body ||
        contact_record == NULL ||
        out_body == NULL) {
        return false;
    }

    BallCollisionShape2D proxy_shape;
    if (!ball_rigid_runtime_compound_proxy_shape(
            &runtime->compound_shape,
            contact_record,
            &proxy_shape)) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = BALL_RIGID_RUNTIME_BODY_COMPOUND;
    body.shape = proxy_shape;
    body.position_m = ball_rigid_runtime_compound_center_of_mass(runtime);
    body.velocity_mps = runtime->compound_velocity_mps;
    body.angle_rad = runtime->compound_angle_rad;
    body.angular_velocity_radps = runtime->compound_angular_velocity_radps;
    body.mass_kg = runtime->compound_mass_properties.total_mass_kg;
    body.inverse_mass = runtime->compound_mass_properties.inverse_mass;
    body.inertia_kg_m2 = runtime->compound_mass_properties.inertia_kg_m2;
    body.inverse_inertia = runtime->compound_mass_properties.inverse_inertia;
    body.material = runtime->compound_material;
    body.is_static = false;
    body.lock_rotation = false;

    if (!ball_rigid_body_validate(&body)) {
        return false;
    }

    *out_body = body;
    return true;
}

static bool ball_rigid_runtime_init_wall_body(
    BallRigidBody2D* out_body,
    int wall_index,
    double room_width_m,
    double room_height_m,
    BallRigidBodyMaterial2D material) {
    const double wall_half_thickness_m = 0.01;
    BallCollisionShape2D shape = {0};
    BallCollisionVec2 position = ball_collision_vec2(0.0, 0.0);

    if (out_body == NULL ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0) {
        return false;
    }

    switch (wall_index) {
        case BALL_ROOM_WALL_LEFT:
            shape = ball_rigid_runtime_box_shape(wall_half_thickness_m, room_height_m * 0.5);
            position = ball_collision_vec2(0.0, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_RIGHT:
            shape = ball_rigid_runtime_box_shape(wall_half_thickness_m, room_height_m * 0.5);
            position = ball_collision_vec2(room_width_m, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_FLOOR:
            shape = ball_rigid_runtime_box_shape(room_width_m * 0.5, wall_half_thickness_m);
            position = ball_collision_vec2(room_width_m * 0.5, 0.0);
            break;
        case BALL_ROOM_WALL_CEILING:
            shape = ball_rigid_runtime_box_shape(room_width_m * 0.5, wall_half_thickness_m);
            position = ball_collision_vec2(room_width_m * 0.5, room_height_m);
            break;
        default:
            return false;
    }

    return ball_rigid_body_init_static(
        out_body,
        BALL_RIGID_RUNTIME_BODY_WALL_BASE + wall_index,
        shape,
        position,
        0.0,
        material);
}

static bool ball_rigid_runtime_add_static_walls(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    const BallRigidBodyMaterial2D wall_material =
        ball_rigid_body_material(source->restitution, 1.0 - source->wall_tangent_damping);

    for (int wall_index = 0; wall_index < BALL_ROOM_WALL_COUNT; ++wall_index) {
        BallRigidBody2D wall_body = {0};
        if (!ball_rigid_runtime_init_wall_body(
                &wall_body,
                wall_index,
                source->room_width_m,
                source->room_height_m,
                wall_material) ||
            !ball_rigid_world_add_body(&runtime->world, &wall_body)) {
            return false;
        }
    }

    return true;
}

static bool ball_rigid_runtime_add_dynamic_box(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    const double half_width_m = BALL_RIGID_RUNTIME_BOX_HALF_WIDTH_M;
    const double half_height_m = BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M;
    const double mass_kg = 0.80;
    const BallCollisionShape2D shape = ball_rigid_runtime_box_shape(half_width_m, half_height_m);
    const double inertia = ball_rigid_body_compute_box_inertia(mass_kg, half_width_m, half_height_m);
    const BallCollisionVec2 position = ball_collision_vec2(
        source->room_width_m * 0.5,
        source->room_height_m * 0.65);
    const BallCollisionVec2 velocity = ball_collision_vec2(0.75, -0.25);
    const BallRigidBodyMaterial2D material =
        ball_rigid_body_material(source->restitution, 1.0 - source->pair_tangent_damping);
    BallRigidBody2D box_body = {0};

    if (!ball_collision_shape_validate(&shape) || inertia <= 0.0) {
        return false;
    }

    box_body.id = BALL_RIGID_RUNTIME_BODY_BOX;
    box_body.shape = shape;
    box_body.position_m = position;
    box_body.velocity_mps = velocity;
    box_body.angle_rad = 0.0;
    box_body.angular_velocity_radps = 0.0;
    box_body.mass_kg = mass_kg;
    box_body.inverse_mass = 1.0 / mass_kg;
    box_body.inertia_kg_m2 = inertia;
    box_body.inverse_inertia = 1.0 / inertia;
    box_body.material = material;
    box_body.is_static = false;
    box_body.lock_rotation = false;

    if (!ball_rigid_body_validate(&box_body)) {
        return false;
    }

    return ball_rigid_world_add_body(&runtime->world, &box_body);
}

static bool ball_rigid_runtime_add_dynamic_polygon(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    const double mass_kg = 1.10;
    int polygon_vertex_count = 0;
    const BallCollisionVec2* polygon_vertices = ball_rigid_runtime_polygon_fixture_vertices(&polygon_vertex_count);
    const BallCollisionShape2D shape = ball_collision_shape_convex_polygon(
        polygon_vertices,
        polygon_vertex_count);
    const BallCollisionVec2 position = ball_collision_vec2(
        source->room_width_m * 0.5,
        source->room_height_m * 0.58);
    const BallCollisionVec2 velocity = ball_collision_vec2(0.55, -0.20);
    const BallRigidBodyMaterial2D material =
        ball_rigid_body_material(source->restitution, 1.0 - source->pair_tangent_damping);
    BallRigidBody2D polygon_body = {0};

    if (!ball_rigid_body_init_dynamic(
            &polygon_body,
            BALL_RIGID_RUNTIME_BODY_POLYGON,
            shape,
            position,
            velocity,
            mass_kg,
            material)) {
        return false;
    }

    polygon_body.angle_rad = 0.350;
    polygon_body.angular_velocity_radps = 0.150;
    if (!ball_rigid_body_validate(&polygon_body)) {
        return false;
    }

    return ball_rigid_world_add_body(&runtime->world, &polygon_body);
}

static bool ball_rigid_runtime_add_dynamic_compound(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    if (runtime == NULL || source == NULL) {
        return false;
    }

    BallCollisionCompoundShape2D compound = ball_collision_compound_shape_zero();
    BallCollisionCompoundMassProperties2D properties = {0};
    if (!ball_collision_compound_shape_tumbler_fixture(&compound) ||
        !ball_collision_compound_shape_compute_mass_properties(&compound, 1.0, &properties)) {
        return false;
    }

    runtime->has_compound_body = true;
    runtime->compound_shape = compound;
    runtime->compound_mass_properties = properties;
    runtime->compound_position_m = ball_collision_vec2(source->room_width_m * 0.5, source->room_height_m * 0.55);
    runtime->compound_velocity_mps = ball_collision_vec2(0.45, -0.18);
    runtime->compound_angle_rad = 0.250;
    runtime->compound_angular_velocity_radps = 0.120;
    runtime->compound_material =
        ball_rigid_body_material(source->restitution, 1.0 - source->pair_tangent_damping);
    return true;
}

static const BallRigidBody2D* ball_rigid_runtime_find_body(
    const BallRigidRuntime2D* runtime,
    int body_id) {
    if (runtime == NULL) {
        return NULL;
    }

    for (int i = 0; i < runtime->world.body_count; ++i) {
        if (runtime->world.bodies[i].id == body_id) {
            return &runtime->world.bodies[i];
        }
    }
    return NULL;
}

static BallRigidBody2D* ball_rigid_runtime_find_body_mutable(
    BallRigidRuntime2D* runtime,
    int body_id) {
    if (runtime == NULL) {
        return NULL;
    }

    for (int i = 0; i < runtime->world.body_count; ++i) {
        if (runtime->world.bodies[i].id == body_id) {
            return &runtime->world.bodies[i];
        }
    }
    return NULL;
}

bool ball_rigid_runtime_init_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    if (runtime == NULL ||
        source == NULL ||
        !isfinite(source->room_width_m) ||
        source->room_width_m <= 0.0 ||
        !isfinite(source->room_height_m) ||
        source->room_height_m <= 0.0 ||
        !isfinite(source->gravity_y_mps2) ||
        !isfinite(source->linear_drag_per_second) ||
        source->linear_drag_per_second < 0.0) {
        return false;
    }

    memset(runtime, 0, sizeof(*runtime));
    runtime->gate_name = "rigid_box_v1";
    runtime->mutation_owner = "state_summary_only";
    runtime->room_width_m = source->room_width_m;
    runtime->room_height_m = source->room_height_m;
    runtime->gravity_y_mps2 = source->gravity_y_mps2;
    runtime->linear_drag_per_second = source->linear_drag_per_second;

    if (!ball_rigid_world_init(&runtime->world, BALL_RIGID_WORLD_MAX_BODIES) ||
        !ball_rigid_runtime_add_static_walls(runtime, source) ||
        !ball_rigid_runtime_add_dynamic_box(runtime, source) ||
        !ball_rigid_runtime_validate(runtime)) {
        memset(runtime, 0, sizeof(*runtime));
        return false;
    }

    return true;
}

bool ball_rigid_runtime_init_polygon_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    if (runtime == NULL ||
        source == NULL ||
        !isfinite(source->room_width_m) ||
        source->room_width_m <= 0.0 ||
        !isfinite(source->room_height_m) ||
        source->room_height_m <= 0.0 ||
        !isfinite(source->gravity_y_mps2) ||
        !isfinite(source->linear_drag_per_second) ||
        source->linear_drag_per_second < 0.0) {
        return false;
    }

    memset(runtime, 0, sizeof(*runtime));
    runtime->gate_name = "rigid_polygon_v1";
    runtime->mutation_owner = "state_render_only";
    runtime->room_width_m = source->room_width_m;
    runtime->room_height_m = source->room_height_m;
    runtime->gravity_y_mps2 = source->gravity_y_mps2;
    runtime->linear_drag_per_second = source->linear_drag_per_second;

    if (!ball_rigid_world_init(&runtime->world, BALL_RIGID_WORLD_MAX_BODIES) ||
        !ball_rigid_runtime_add_static_walls(runtime, source) ||
        !ball_rigid_runtime_add_dynamic_polygon(runtime, source) ||
        !ball_rigid_runtime_validate(runtime)) {
        memset(runtime, 0, sizeof(*runtime));
        return false;
    }

    return true;
}

bool ball_rigid_runtime_init_compound_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source) {
    if (runtime == NULL ||
        source == NULL ||
        !isfinite(source->room_width_m) ||
        source->room_width_m <= 0.0 ||
        !isfinite(source->room_height_m) ||
        source->room_height_m <= 0.0 ||
        !isfinite(source->gravity_y_mps2) ||
        !isfinite(source->linear_drag_per_second) ||
        source->linear_drag_per_second < 0.0) {
        return false;
    }

    memset(runtime, 0, sizeof(*runtime));
    runtime->gate_name = "rigid_compound_v1";
    runtime->mutation_owner = "state_render_only";
    runtime->room_width_m = source->room_width_m;
    runtime->room_height_m = source->room_height_m;
    runtime->gravity_y_mps2 = source->gravity_y_mps2;
    runtime->linear_drag_per_second = source->linear_drag_per_second;

    if (!ball_rigid_world_init(&runtime->world, BALL_RIGID_WORLD_MAX_BODIES) ||
        !ball_rigid_runtime_add_static_walls(runtime, source) ||
        !ball_rigid_runtime_add_dynamic_compound(runtime, source) ||
        !ball_rigid_runtime_validate(runtime)) {
        memset(runtime, 0, sizeof(*runtime));
        return false;
    }

    return true;
}

bool ball_rigid_runtime_validate(const BallRigidRuntime2D* runtime) {
    if (runtime == NULL ||
        runtime->gate_name == NULL ||
        runtime->mutation_owner == NULL ||
        !isfinite(runtime->room_width_m) ||
        runtime->room_width_m <= 0.0 ||
        !isfinite(runtime->room_height_m) ||
        runtime->room_height_m <= 0.0 ||
        !isfinite(runtime->gravity_y_mps2) ||
        !isfinite(runtime->linear_drag_per_second) ||
        runtime->linear_drag_per_second < 0.0 ||
        !ball_rigid_world_validate(&runtime->world)) {
        return false;
    }

    if (runtime->has_compound_body) {
        if (!ball_collision_compound_shape_validate(&runtime->compound_shape) ||
            runtime->compound_mass_properties.total_mass_kg <= 0.0 ||
            runtime->compound_mass_properties.inertia_kg_m2 <= 0.0 ||
            runtime->compound_mass_properties.inverse_mass <= 0.0 ||
            runtime->compound_mass_properties.inverse_inertia <= 0.0 ||
            !ball_collision_aabb_validate(&runtime->compound_mass_properties.local_aabb) ||
            !ball_rigid_runtime_is_finite_vec2(runtime->compound_position_m) ||
            !ball_rigid_runtime_is_finite_vec2(runtime->compound_velocity_mps) ||
            !isfinite(runtime->compound_angle_rad) ||
            !isfinite(runtime->compound_angular_velocity_radps) ||
            !isfinite(runtime->compound_material.restitution) ||
            runtime->compound_material.restitution < 0.0 ||
            !isfinite(runtime->compound_material.friction) ||
            runtime->compound_material.friction < 0.0) {
            return false;
        }
    }

    return true;
}

bool ball_rigid_runtime_set_box_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !isfinite(position_m.x) ||
        !isfinite(position_m.y) ||
        !isfinite(velocity_mps.x) ||
        !isfinite(velocity_mps.y)) {
        return false;
    }

    BallRigidBody2D* box_body = ball_rigid_runtime_find_body_mutable(runtime, BALL_RIGID_RUNTIME_BODY_BOX);
    if (box_body == NULL || box_body->is_static) {
        return false;
    }

    box_body->position_m = position_m;
    box_body->velocity_mps = velocity_mps;
    box_body->angle_rad = 0.0;
    box_body->angular_velocity_radps = 0.0;
    box_body->lock_rotation = true;
    box_body->inverse_inertia = 0.0;
    return ball_rigid_runtime_validate(runtime);
}

bool ball_rigid_runtime_set_box_angular_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !isfinite(position_m.x) ||
        !isfinite(position_m.y) ||
        !isfinite(velocity_mps.x) ||
        !isfinite(velocity_mps.y) ||
        !isfinite(angle_rad) ||
        !isfinite(angular_velocity_radps)) {
        return false;
    }

    BallRigidBody2D* box_body = ball_rigid_runtime_find_body_mutable(runtime, BALL_RIGID_RUNTIME_BODY_BOX);
    if (box_body == NULL || box_body->is_static || box_body->inertia_kg_m2 <= 0.0) {
        return false;
    }

    box_body->position_m = position_m;
    box_body->velocity_mps = velocity_mps;
    box_body->angle_rad = angle_rad;
    box_body->angular_velocity_radps = angular_velocity_radps;
    box_body->lock_rotation = false;
    box_body->inverse_inertia = 1.0 / box_body->inertia_kg_m2;
    return ball_rigid_runtime_validate(runtime);
}

bool ball_rigid_runtime_set_polygon_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !isfinite(position_m.x) ||
        !isfinite(position_m.y) ||
        !isfinite(velocity_mps.x) ||
        !isfinite(velocity_mps.y) ||
        !isfinite(angle_rad) ||
        !isfinite(angular_velocity_radps)) {
        return false;
    }

    BallRigidBody2D* polygon_body = ball_rigid_runtime_find_body_mutable(runtime, BALL_RIGID_RUNTIME_BODY_POLYGON);
    if (polygon_body == NULL || polygon_body->is_static || polygon_body->inertia_kg_m2 <= 0.0) {
        return false;
    }

    polygon_body->position_m = position_m;
    polygon_body->velocity_mps = velocity_mps;
    polygon_body->angle_rad = angle_rad;
    polygon_body->angular_velocity_radps = angular_velocity_radps;
    polygon_body->lock_rotation = false;
    polygon_body->inverse_inertia = 1.0 / polygon_body->inertia_kg_m2;
    return ball_rigid_runtime_validate(runtime);
}

bool ball_rigid_runtime_set_compound_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !runtime->has_compound_body ||
        !ball_rigid_runtime_is_finite_vec2(position_m) ||
        !ball_rigid_runtime_is_finite_vec2(velocity_mps) ||
        !isfinite(angle_rad) ||
        !isfinite(angular_velocity_radps)) {
        return false;
    }

    runtime->compound_position_m = position_m;
    runtime->compound_velocity_mps = velocity_mps;
    runtime->compound_angle_rad = angle_rad;
    runtime->compound_angular_velocity_radps = angular_velocity_radps;
    return ball_rigid_runtime_validate(runtime);
}

bool ball_rigid_runtime_generate_contacts(
    const BallRigidRuntime2D* runtime,
    BallRigidRuntimeContactSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) || out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));

    const BallRigidBody2D* box_body = ball_rigid_runtime_find_body(runtime, BALL_RIGID_RUNTIME_BODY_BOX);
    const BallRigidBody2D* polygon_body = ball_rigid_runtime_find_body(runtime, BALL_RIGID_RUNTIME_BODY_POLYGON);
    if (box_body != NULL && polygon_body != NULL) {
        return false;
    }
    if (box_body != NULL && box_body->is_static) {
        return false;
    }
    if (polygon_body != NULL && polygon_body->is_static) {
        return false;
    }
    if (box_body == NULL && polygon_body == NULL) {
        return true;
    }

    int count = 0;
    if (box_body != NULL) {
        count = ball_contact_box_room_walls(
            box_body->id,
            BALL_RIGID_RUNTIME_BODY_WALL_BASE,
            box_body->position_m,
            BALL_RIGID_RUNTIME_BOX_HALF_WIDTH_M,
            BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M,
            runtime->room_width_m,
            runtime->room_height_m,
            out_summary->contacts,
            BALL_RIGID_RUNTIME_MAX_CONTACTS);
    } else {
        count = ball_contact_polygon_room_walls(
            polygon_body->id,
            BALL_RIGID_RUNTIME_BODY_WALL_BASE,
            polygon_body->shape.data.polygon.vertices,
            polygon_body->shape.data.polygon.vertex_count,
            polygon_body->position_m,
            polygon_body->angle_rad,
            runtime->room_width_m,
            runtime->room_height_m,
            out_summary->contacts,
            BALL_RIGID_RUNTIME_MAX_CONTACTS);
    }
    if (count < 0) {
        memset(out_summary, 0, sizeof(*out_summary));
        return false;
    }

    out_summary->total_count = count;
    for (int i = 0; i < count; ++i) {
        const int wall_index = out_summary->contacts[i].body_b_id - BALL_RIGID_RUNTIME_BODY_WALL_BASE;
        if (wall_index < 0 || wall_index >= BALL_ROOM_WALL_COUNT) {
            memset(out_summary, 0, sizeof(*out_summary));
            return false;
        }
        ++out_summary->wall_counts[wall_index];
    }

    return true;
}

bool ball_rigid_runtime_generate_compound_contacts(
    const BallRigidRuntime2D* runtime,
    BallCompoundRoomContactSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !runtime->has_compound_body ||
        out_summary == NULL) {
        return false;
    }

    return ball_contact_compound_room_walls(
        BALL_RIGID_RUNTIME_BODY_COMPOUND,
        BALL_RIGID_RUNTIME_BODY_WALL_BASE,
        &runtime->compound_shape,
        runtime->compound_position_m,
        runtime->compound_angle_rad,
        runtime->room_width_m,
        runtime->room_height_m,
        out_summary) >= 0;
}

bool ball_rigid_runtime_apply_first_contact_angular_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeAngularSolveSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) || out_summary == NULL) {
        return false;
    }

    BallRigidRuntimeAngularSolveSummary2D summary = {0};
    const int dynamic_body_id = ball_rigid_runtime_dynamic_body_id(runtime);
    summary.solved_contact_index = -1;
    summary.body_label = ball_rigid_runtime_body_label(dynamic_body_id);
    summary.body_a_id = dynamic_body_id;
    summary.body_b_id = -1;

    BallRigidBody2D* dynamic_body = ball_rigid_runtime_find_body_mutable(runtime, dynamic_body_id);
    if (dynamic_body == NULL || dynamic_body->is_static || dynamic_body->lock_rotation) {
        return false;
    }

    summary.pre_position_m = dynamic_body->position_m;
    summary.pre_velocity_mps = dynamic_body->velocity_mps;
    summary.pre_angle_rad = dynamic_body->angle_rad;
    summary.pre_angular_velocity_radps = dynamic_body->angular_velocity_radps;
    summary.post_position_m = dynamic_body->position_m;
    summary.post_velocity_mps = dynamic_body->velocity_mps;
    summary.post_angle_rad = dynamic_body->angle_rad;
    summary.post_angular_velocity_radps = dynamic_body->angular_velocity_radps;

    BallRigidRuntimeContactSummary2D contacts;
    if (!ball_rigid_runtime_generate_contacts(runtime, &contacts)) {
        return false;
    }
    summary.contact_count = contacts.total_count;

    if (contacts.total_count > 0) {
        summary.solved_contact_index = 0;
        summary.contact = contacts.contacts[0];
        summary.body_b_id = summary.contact.body_b_id;

        BallRigidBody2D* wall_body = ball_rigid_runtime_find_body_mutable(runtime, summary.body_b_id);
        if (wall_body == NULL || !wall_body->is_static) {
            return false;
        }

        BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
        config.restitution = dynamic_body->material.restitution;
        config.enable_friction = false;
        config.friction_coefficient = 0.0;

        if (!ball_rigid_solver_apply_contact_angular(
                dynamic_body,
                wall_body,
                &summary.contact,
                config,
                dt_seconds,
                &summary.solver_result)) {
            return false;
        }

        summary.post_position_m = dynamic_body->position_m;
        summary.post_velocity_mps = dynamic_body->velocity_mps;
        summary.post_angle_rad = dynamic_body->angle_rad;
        summary.post_angular_velocity_radps = dynamic_body->angular_velocity_radps;
    }

    if (!ball_rigid_runtime_validate(runtime)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_runtime_apply_first_contact_friction_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeFrictionSolveSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) || out_summary == NULL) {
        return false;
    }

    BallRigidRuntimeFrictionSolveSummary2D summary = {0};
    const int dynamic_body_id = ball_rigid_runtime_dynamic_body_id(runtime);
    summary.solved_contact_index = -1;
    summary.body_label = ball_rigid_runtime_body_label(dynamic_body_id);
    summary.body_a_id = dynamic_body_id;
    summary.body_b_id = -1;

    BallRigidBody2D* dynamic_body = ball_rigid_runtime_find_body_mutable(runtime, dynamic_body_id);
    if (dynamic_body == NULL || dynamic_body->is_static || dynamic_body->lock_rotation) {
        return false;
    }

    summary.pre_position_m = dynamic_body->position_m;
    summary.pre_velocity_mps = dynamic_body->velocity_mps;
    summary.pre_angle_rad = dynamic_body->angle_rad;
    summary.pre_angular_velocity_radps = dynamic_body->angular_velocity_radps;
    summary.post_position_m = dynamic_body->position_m;
    summary.post_velocity_mps = dynamic_body->velocity_mps;
    summary.post_angle_rad = dynamic_body->angle_rad;
    summary.post_angular_velocity_radps = dynamic_body->angular_velocity_radps;

    BallRigidRuntimeContactSummary2D contacts;
    if (!ball_rigid_runtime_generate_contacts(runtime, &contacts)) {
        return false;
    }
    summary.contact_count = contacts.total_count;

    if (contacts.total_count > 0) {
        summary.solved_contact_index = 0;
        summary.contact = contacts.contacts[0];
        summary.body_b_id = summary.contact.body_b_id;

        BallRigidBody2D* wall_body = ball_rigid_runtime_find_body_mutable(runtime, summary.body_b_id);
        if (wall_body == NULL || !wall_body->is_static) {
            return false;
        }

        BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
        config.restitution = dynamic_body->material.restitution;
        config.enable_friction = true;
        config.friction_coefficient = dynamic_body->material.friction;

        if (!ball_rigid_solver_apply_contact_friction(
                dynamic_body,
                wall_body,
                &summary.contact,
                config,
                dt_seconds,
                &summary.solver_result)) {
            return false;
        }

        summary.post_position_m = dynamic_body->position_m;
        summary.post_velocity_mps = dynamic_body->velocity_mps;
        summary.post_angle_rad = dynamic_body->angle_rad;
        summary.post_angular_velocity_radps = dynamic_body->angular_velocity_radps;
    }

    if (!ball_rigid_runtime_validate(runtime)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_runtime_apply_first_compound_contact_friction_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeCompoundFrictionSolveSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) ||
        !runtime->has_compound_body ||
        out_summary == NULL ||
        !isfinite(dt_seconds) ||
        dt_seconds < 0.0) {
        return false;
    }

    BallRigidRuntimeCompoundFrictionSolveSummary2D summary = {0};
    summary.solved_contact_index = -1;
    summary.solved_part_index = -1;
    summary.body_a_id = BALL_RIGID_RUNTIME_BODY_COMPOUND;
    summary.body_b_id = -1;
    summary.pre_position_m = runtime->compound_position_m;
    summary.pre_center_of_mass_m = ball_rigid_runtime_compound_center_of_mass(runtime);
    summary.pre_velocity_mps = runtime->compound_velocity_mps;
    summary.pre_angle_rad = runtime->compound_angle_rad;
    summary.pre_angular_velocity_radps = runtime->compound_angular_velocity_radps;
    summary.post_position_m = runtime->compound_position_m;
    summary.post_center_of_mass_m = summary.pre_center_of_mass_m;
    summary.post_velocity_mps = runtime->compound_velocity_mps;
    summary.post_angle_rad = runtime->compound_angle_rad;
    summary.post_angular_velocity_radps = runtime->compound_angular_velocity_radps;

    BallCompoundRoomContactSummary2D contacts;
    if (!ball_rigid_runtime_generate_compound_contacts(runtime, &contacts)) {
        return false;
    }
    summary.contact_count = contacts.total_count;

    if (contacts.total_count > 0) {
        summary.solved_contact_index = 0;
        summary.contact_record = contacts.records[0];
        summary.solved_part_index = summary.contact_record.part_index;
        summary.solved_part_shape_kind = summary.contact_record.part_shape_kind;
        summary.body_b_id = summary.contact_record.manifold.body_b_id;

        BallRigidBody2D compound_body;
        BallRigidBody2D* wall_body = ball_rigid_runtime_find_body_mutable(runtime, summary.body_b_id);
        if (wall_body == NULL ||
            !wall_body->is_static ||
            !ball_rigid_runtime_init_compound_proxy_body(
                runtime,
                &summary.contact_record,
                &compound_body)) {
            return false;
        }

        BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
        config.restitution = runtime->compound_material.restitution;
        config.enable_friction = true;
        config.friction_coefficient = runtime->compound_material.friction;

        if (!ball_rigid_solver_apply_contact_friction(
                &compound_body,
                wall_body,
                &summary.contact_record.manifold,
                config,
                dt_seconds,
                &summary.solver_result)) {
            return false;
        }

        runtime->compound_velocity_mps = compound_body.velocity_mps;
        runtime->compound_angle_rad = compound_body.angle_rad;
        runtime->compound_angular_velocity_radps = compound_body.angular_velocity_radps;
        runtime->compound_position_m = ball_rigid_runtime_vec2_sub(
            compound_body.position_m,
            ball_rigid_runtime_rotate_vec2(
                runtime->compound_mass_properties.center_of_mass_m,
                runtime->compound_angle_rad));

        summary.post_position_m = runtime->compound_position_m;
        summary.post_center_of_mass_m = ball_rigid_runtime_compound_center_of_mass(runtime);
        summary.post_velocity_mps = runtime->compound_velocity_mps;
        summary.post_angle_rad = runtime->compound_angle_rad;
        summary.post_angular_velocity_radps = runtime->compound_angular_velocity_radps;
    }

    if (!ball_rigid_runtime_validate(runtime)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_runtime_apply_first_contact_response(
    BallRigidRuntime2D* runtime,
    BallRigidRuntimeSolveSummary2D* out_summary) {
    if (!ball_rigid_runtime_validate(runtime) || out_summary == NULL) {
        return false;
    }

    BallRigidRuntimeSolveSummary2D summary = {0};
    summary.solved_contact_index = -1;
    summary.body_a_id = BALL_RIGID_RUNTIME_BODY_BOX;
    summary.body_b_id = -1;

    BallRigidBody2D* box_body = ball_rigid_runtime_find_body_mutable(runtime, BALL_RIGID_RUNTIME_BODY_BOX);
    if (box_body == NULL || box_body->is_static) {
        return false;
    }

    summary.pre_position_m = box_body->position_m;
    summary.pre_velocity_mps = box_body->velocity_mps;
    summary.post_position_m = box_body->position_m;
    summary.post_velocity_mps = box_body->velocity_mps;

    BallRigidRuntimeContactSummary2D contacts;
    if (!ball_rigid_runtime_generate_contacts(runtime, &contacts)) {
        return false;
    }
    summary.contact_count = contacts.total_count;

    if (contacts.total_count > 0) {
        summary.solved_contact_index = 0;
        summary.contact = contacts.contacts[0];
        summary.body_b_id = summary.contact.body_b_id;

        BallRigidBody2D* wall_body = ball_rigid_runtime_find_body_mutable(runtime, summary.body_b_id);
        if (wall_body == NULL || !wall_body->is_static) {
            return false;
        }

        BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
        config.restitution = box_body->material.restitution;
        config.enable_friction = false;
        config.friction_coefficient = 0.0;

        if (!ball_rigid_solver_apply_contact(
                box_body,
                wall_body,
                &summary.contact,
                config,
                &summary.solver_result)) {
            return false;
        }

        box_body->angle_rad = 0.0;
        box_body->angular_velocity_radps = 0.0;
        box_body->lock_rotation = true;
        box_body->inverse_inertia = 0.0;
        summary.post_position_m = box_body->position_m;
        summary.post_velocity_mps = box_body->velocity_mps;
    }

    if (!ball_rigid_runtime_validate(runtime)) {
        return false;
    }

    *out_summary = summary;
    return true;
}
