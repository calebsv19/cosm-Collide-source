#include "physics/rigid2d/rigid_mask_runtime_2d.h"

#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/collision2d/collision_mask_decompose_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_rigid_mask_runtime_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static BallCollisionVec2 ball_rigid_mask_runtime_center_of_mass(const BallRigidMaskRuntime2D* runtime) {
    return ball_collision_geometry_transform_point(
        runtime->compound_mass_properties.center_of_mass_m,
        runtime->compound_position_m,
        runtime->compound_angle_rad);
}

static BallCollisionVec2 ball_rigid_mask_runtime_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static const char* ball_rigid_mask_runtime_generated_fixture_name(const char* source_fixture_name) {
    if (source_fixture_name == NULL) {
        return NULL;
    }
    if (strcmp(source_fixture_name, "mask_notch_v1") == 0) {
        return "mask_notch_compound_v1";
    }
    if (strcmp(source_fixture_name, "mask_stair_v1") == 0) {
        return "mask_stair_compound_v1";
    }
    if (strcmp(source_fixture_name, "mask_t_v1") == 0) {
        return "mask_t_compound_v1";
    }
    return NULL;
}

static const char* ball_rigid_mask_runtime_gate_name(const char* source_fixture_name) {
    if (source_fixture_name == NULL) {
        return NULL;
    }
    if (strcmp(source_fixture_name, "mask_notch_v1") == 0) {
        return "mask_notch_compound_runtime_v1";
    }
    if (strcmp(source_fixture_name, "mask_stair_v1") == 0) {
        return "mask_stair_compound_runtime_v1";
    }
    if (strcmp(source_fixture_name, "mask_t_v1") == 0) {
        return "mask_t_compound_runtime_v1";
    }
    return NULL;
}

static bool ball_rigid_mask_runtime_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* text) {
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

static void ball_rigid_mask_runtime_normalize_negative_zero(char* text) {
    if (text == NULL) {
        return;
    }

    char* write_cursor = text;
    const char* read_cursor = text;
    while (*read_cursor != '\0') {
        if (strncmp(read_cursor, "-0.000", sizeof("-0.000") - 1) == 0) {
            memcpy(write_cursor, "0.000", sizeof("0.000") - 1);
            write_cursor += sizeof("0.000") - 1;
            read_cursor += sizeof("-0.000") - 1;
        } else {
            *write_cursor = *read_cursor;
            ++write_cursor;
            ++read_cursor;
        }
    }
    *write_cursor = '\0';
}

static bool ball_rigid_mask_runtime_validate(const BallRigidMaskRuntime2D* runtime) {
    return runtime != NULL &&
        runtime->gate_name != NULL &&
        runtime->mutation_owner != NULL &&
        runtime->source_fixture_name != NULL &&
        runtime->generated_fixture_name != NULL &&
        isfinite(runtime->room_width_m) &&
        runtime->room_width_m > 0.0 &&
        isfinite(runtime->room_height_m) &&
        runtime->room_height_m > 0.0 &&
        isfinite(runtime->gravity_y_mps2) &&
        isfinite(runtime->linear_drag_per_second) &&
        runtime->linear_drag_per_second >= 0.0 &&
        ball_collision_compound_shape_validate(&runtime->compound_shape) &&
        runtime->compound_mass_properties.total_mass_kg > 0.0 &&
        runtime->compound_mass_properties.inertia_kg_m2 > 0.0 &&
        runtime->compound_mass_properties.inverse_mass > 0.0 &&
        runtime->compound_mass_properties.inverse_inertia > 0.0 &&
        ball_collision_aabb_validate(&runtime->compound_mass_properties.local_aabb) &&
        ball_rigid_mask_runtime_is_finite_vec2(runtime->compound_position_m) &&
        ball_rigid_mask_runtime_is_finite_vec2(runtime->compound_velocity_mps) &&
        isfinite(runtime->compound_angle_rad) &&
        isfinite(runtime->compound_angular_velocity_radps) &&
        isfinite(runtime->compound_material.restitution) &&
        runtime->compound_material.restitution >= 0.0 &&
        isfinite(runtime->compound_material.friction) &&
        runtime->compound_material.friction >= 0.0 &&
        isfinite(runtime->wall_material.restitution) &&
        runtime->wall_material.restitution >= 0.0 &&
        isfinite(runtime->wall_material.friction) &&
        runtime->wall_material.friction >= 0.0;
}

static bool ball_rigid_mask_runtime_init_wall_body(
    BallRigidBody2D* out_body,
    int wall_body_id,
    double room_width_m,
    double room_height_m,
    BallRigidBodyMaterial2D material) {
    const double wall_half_thickness_m = 0.01;
    BallCollisionShape2D shape = {0};
    BallCollisionVec2 position = ball_collision_vec2(0.0, 0.0);
    const int wall_index = wall_body_id - BALL_RIGID_MASK_RUNTIME_BODY_WALL_BASE;

    if (out_body == NULL ||
        wall_index < 0 ||
        wall_index >= BALL_ROOM_WALL_COUNT ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0) {
        return false;
    }

    switch (wall_index) {
        case BALL_ROOM_WALL_LEFT:
            shape.kind = BALL_COLLISION_SHAPE_BOX;
            shape.offset_m = ball_collision_vec2(0.0, 0.0);
            shape.data.box.half_width_m = wall_half_thickness_m;
            shape.data.box.half_height_m = room_height_m * 0.5;
            position = ball_collision_vec2(0.0, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_RIGHT:
            shape.kind = BALL_COLLISION_SHAPE_BOX;
            shape.offset_m = ball_collision_vec2(0.0, 0.0);
            shape.data.box.half_width_m = wall_half_thickness_m;
            shape.data.box.half_height_m = room_height_m * 0.5;
            position = ball_collision_vec2(room_width_m, room_height_m * 0.5);
            break;
        case BALL_ROOM_WALL_FLOOR:
            shape.kind = BALL_COLLISION_SHAPE_BOX;
            shape.offset_m = ball_collision_vec2(0.0, 0.0);
            shape.data.box.half_width_m = room_width_m * 0.5;
            shape.data.box.half_height_m = wall_half_thickness_m;
            position = ball_collision_vec2(room_width_m * 0.5, 0.0);
            break;
        case BALL_ROOM_WALL_CEILING:
            shape.kind = BALL_COLLISION_SHAPE_BOX;
            shape.offset_m = ball_collision_vec2(0.0, 0.0);
            shape.data.box.half_width_m = room_width_m * 0.5;
            shape.data.box.half_height_m = wall_half_thickness_m;
            position = ball_collision_vec2(room_width_m * 0.5, room_height_m);
            break;
        default:
            return false;
    }

    BallRigidBody2D body = {0};
    body.id = wall_body_id;
    body.shape = shape;
    body.position_m = position;
    body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = 0.0;
    body.inverse_mass = 0.0;
    body.inertia_kg_m2 = 0.0;
    body.inverse_inertia = 0.0;
    body.material = material;
    body.is_static = true;
    body.lock_rotation = true;

    if (!ball_rigid_body_validate(&body)) {
        return false;
    }

    *out_body = body;
    return true;
}

static bool ball_rigid_mask_runtime_init_compound_proxy_body(
    const BallRigidMaskRuntime2D* runtime,
    const BallCompoundRoomContactRecord2D* contact_record,
    BallRigidBody2D* out_body) {
    if (!ball_rigid_mask_runtime_validate(runtime) ||
        contact_record == NULL ||
        out_body == NULL ||
        contact_record->part_index < 0 ||
        contact_record->part_index >= runtime->compound_shape.part_count) {
        return false;
    }

    const BallCollisionShape2D* source_shape =
        &runtime->compound_shape.parts[contact_record->part_index].shape;
    BallCollisionShape2D proxy_shape = {0};
    switch (source_shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            proxy_shape = ball_collision_shape_circle(source_shape->data.circle.radius_m);
            break;
        case BALL_COLLISION_SHAPE_BOX:
            proxy_shape = ball_collision_shape_box(
                source_shape->data.box.half_width_m,
                source_shape->data.box.half_height_m);
            break;
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            proxy_shape = ball_collision_shape_convex_polygon(
                source_shape->data.polygon.vertices,
                source_shape->data.polygon.vertex_count);
            break;
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
    if (!ball_collision_shape_validate(&proxy_shape)) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = BALL_RIGID_MASK_RUNTIME_BODY_COMPOUND;
    body.shape = proxy_shape;
    body.position_m = ball_rigid_mask_runtime_center_of_mass(runtime);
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

bool ball_rigid_mask_runtime_init(
    BallRigidMaskRuntime2D* runtime,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping) {
    return ball_rigid_mask_runtime_init_named(
        runtime,
        "mask_notch_v1",
        room_width_m,
        room_height_m,
        gravity_y_mps2,
        linear_drag_per_second,
        restitution,
        wall_tangent_damping,
        pair_tangent_damping);
}

bool ball_rigid_mask_runtime_init_named(
    BallRigidMaskRuntime2D* runtime,
    const char* source_fixture_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping) {
    const char* generated_fixture_name = ball_rigid_mask_runtime_generated_fixture_name(source_fixture_name);
    const char* gate_name = ball_rigid_mask_runtime_gate_name(source_fixture_name);
    if (runtime == NULL ||
        source_fixture_name == NULL ||
        generated_fixture_name == NULL ||
        gate_name == NULL ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0 ||
        !isfinite(gravity_y_mps2) ||
        !isfinite(linear_drag_per_second) ||
        linear_drag_per_second < 0.0 ||
        !isfinite(restitution) ||
        restitution < 0.0 ||
        !isfinite(wall_tangent_damping) ||
        !isfinite(pair_tangent_damping)) {
        return false;
    }

    BallCollisionMaskDecomposition2D decomposition = {0};
    BallRigidMaskRuntime2D value = {0};
    value.gate_name = gate_name;
    value.mutation_owner = "summary_only";
    value.source_fixture_name = source_fixture_name;
    value.generated_fixture_name = generated_fixture_name;
    value.room_width_m = room_width_m;
    value.room_height_m = room_height_m;
    value.gravity_y_mps2 = gravity_y_mps2;
    value.linear_drag_per_second = linear_drag_per_second;
    value.compound_material = ball_rigid_body_material(restitution, 1.0 - pair_tangent_damping);
    value.wall_material = ball_rigid_body_material(restitution, 1.0 - wall_tangent_damping);

    if (!ball_collision_mask_decompose_named(value.source_fixture_name, &decomposition) ||
        !ball_collision_mask_decomposition_to_compound_shape(&decomposition, &value.compound_shape) ||
        !ball_collision_compound_shape_compute_mass_properties(
            &value.compound_shape,
            1.0,
            &value.compound_mass_properties)) {
        return false;
    }

    value.compound_position_m = ball_collision_vec2(6.0, 4.0);
    value.compound_velocity_mps = ball_collision_vec2(0.0, 0.0);
    value.compound_angle_rad = 0.0;
    value.compound_angular_velocity_radps = 0.0;

    if (!ball_rigid_mask_runtime_validate(&value)) {
        return false;
    }

    *runtime = value;
    return true;
}

bool ball_rigid_mask_runtime_set_contact_fixture(BallRigidMaskRuntime2D* runtime) {
    if (!ball_rigid_mask_runtime_validate(runtime)) {
        return false;
    }

    runtime->compound_position_m = ball_collision_vec2(0.500, 0.280);
    runtime->compound_velocity_mps = ball_collision_vec2(0.450, -0.180);
    runtime->compound_angle_rad = 0.0;
    runtime->compound_angular_velocity_radps = 0.120;
    return ball_rigid_mask_runtime_validate(runtime);
}

bool ball_rigid_mask_runtime_generate_contacts(
    const BallRigidMaskRuntime2D* runtime,
    BallCompoundRoomContactSummary2D* out_summary) {
    if (!ball_rigid_mask_runtime_validate(runtime) || out_summary == NULL) {
        return false;
    }

    return ball_contact_compound_room_walls(
        BALL_RIGID_MASK_RUNTIME_BODY_COMPOUND,
        BALL_RIGID_MASK_RUNTIME_BODY_WALL_BASE,
        &runtime->compound_shape,
        runtime->compound_position_m,
        runtime->compound_angle_rad,
        runtime->room_width_m,
        runtime->room_height_m,
        out_summary) >= 0;
}

bool ball_rigid_mask_runtime_apply_first_contact_response(
    BallRigidMaskRuntime2D* runtime,
    double dt_seconds,
    BallRigidMaskRuntimeResponseSummary2D* out_summary) {
    if (!ball_rigid_mask_runtime_validate(runtime) ||
        out_summary == NULL ||
        !isfinite(dt_seconds) ||
        dt_seconds < 0.0) {
        return false;
    }

    BallRigidMaskRuntimeResponseSummary2D summary = {0};
    summary.solved_contact_index = -1;
    summary.solved_part_index = -1;
    summary.body_a_id = BALL_RIGID_MASK_RUNTIME_BODY_COMPOUND;
    summary.body_b_id = -1;
    summary.pre_position_m = runtime->compound_position_m;
    summary.pre_center_of_mass_m = ball_rigid_mask_runtime_center_of_mass(runtime);
    summary.pre_velocity_mps = runtime->compound_velocity_mps;
    summary.pre_angle_rad = runtime->compound_angle_rad;
    summary.pre_angular_velocity_radps = runtime->compound_angular_velocity_radps;
    summary.post_position_m = runtime->compound_position_m;
    summary.post_center_of_mass_m = summary.pre_center_of_mass_m;
    summary.post_velocity_mps = runtime->compound_velocity_mps;
    summary.post_angle_rad = runtime->compound_angle_rad;
    summary.post_angular_velocity_radps = runtime->compound_angular_velocity_radps;

    BallCompoundRoomContactSummary2D contacts;
    if (!ball_rigid_mask_runtime_generate_contacts(runtime, &contacts)) {
        return false;
    }
    summary.contact_count = contacts.total_count;

    if (contacts.total_count > 0) {
        int contact_index = -1;
        for (int i = 0; i < contacts.total_count; ++i) {
            if (contacts.records[i].manifold.body_b_id ==
                BALL_RIGID_MASK_RUNTIME_BODY_WALL_BASE + BALL_ROOM_WALL_FLOOR) {
                contact_index = i;
                break;
            }
        }
        if (contact_index < 0) {
            return false;
        }

        const BallCompoundRoomContactRecord2D* candidate = &contacts.records[contact_index];
        BallRigidBody2D compound_body;
        BallRigidBody2D wall_body;
        BallRigidSolverFrictionResult2D result = {0};
        if (!ball_rigid_mask_runtime_init_compound_proxy_body(runtime, candidate, &compound_body)) {
            return false;
        }
        if (!ball_rigid_mask_runtime_init_wall_body(
                &wall_body,
                candidate->manifold.body_b_id,
                runtime->room_width_m,
                runtime->room_height_m,
                runtime->wall_material)) {
            return false;
        }

        BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
        config.restitution = runtime->compound_material.restitution;
        config.enable_friction = true;
        config.friction_coefficient = runtime->compound_material.friction;

        if (!ball_rigid_solver_apply_contact_friction(
                &compound_body,
                &wall_body,
                &candidate->manifold,
                config,
                dt_seconds,
                &result)) {
            return false;
        }

        if (!result.normal.impulse_applied) {
            return false;
        }

        summary.solved_contact_index = contact_index;
        summary.contact_record = *candidate;
        summary.solved_part_index = candidate->part_index;
        summary.solved_part_shape_kind = candidate->part_shape_kind;
        summary.body_b_id = candidate->manifold.body_b_id;
        summary.solver_result = result;

        runtime->compound_velocity_mps = compound_body.velocity_mps;
        runtime->compound_angle_rad = compound_body.angle_rad;
        runtime->compound_angular_velocity_radps = compound_body.angular_velocity_radps;
        runtime->compound_position_m = ball_rigid_mask_runtime_vec2_sub(
            compound_body.position_m,
            ball_collision_geometry_rotate(
                runtime->compound_mass_properties.center_of_mass_m,
                runtime->compound_angle_rad));

        summary.post_position_m = runtime->compound_position_m;
        summary.post_center_of_mass_m = ball_rigid_mask_runtime_center_of_mass(runtime);
        summary.post_velocity_mps = runtime->compound_velocity_mps;
        summary.post_angle_rad = runtime->compound_angle_rad;
        summary.post_angular_velocity_radps = runtime->compound_angular_velocity_radps;
    }

    if (!ball_rigid_mask_runtime_validate(runtime)) {
        return false;
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_mask_runtime_write_summary(
    const BallRigidMaskRuntime2D* runtime,
    const BallCompoundRoomContactSummary2D* contacts,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid_mask_runtime_validate(runtime) ||
        !ball_compound_room_contact_summary_validate(contacts, runtime->compound_shape.part_count) ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    const BallCollisionVec2 center_of_mass_world_m = ball_collision_geometry_transform_point(
        runtime->compound_mass_properties.center_of_mass_m,
        runtime->compound_position_m,
        runtime->compound_angle_rad);

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_runtime gate=%s mutation_owner=%s room=(%.3f,%.3f)m gravity_y=%.3fm/s2 drag=%.3f/s\n"
        "generated_fixture=%s source_fixture=%s body=%d parts=%d mass=%.3fkg center_of_mass_local=(%.3f,%.3f)m inertia=%.3fkg_m2 inv_mass=%.3f inv_inertia=%.3f\n"
        "compound_pose origin=(%.3f,%.3f)m center=(%.3f,%.3f)m velocity=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "runtime_contacts=%d",
        runtime->gate_name,
        runtime->mutation_owner,
        runtime->room_width_m,
        runtime->room_height_m,
        runtime->gravity_y_mps2,
        runtime->linear_drag_per_second,
        runtime->generated_fixture_name,
        runtime->source_fixture_name,
        BALL_RIGID_MASK_RUNTIME_BODY_COMPOUND,
        runtime->compound_shape.part_count,
        runtime->compound_mass_properties.total_mass_kg,
        runtime->compound_mass_properties.center_of_mass_m.x,
        runtime->compound_mass_properties.center_of_mass_m.y,
        runtime->compound_mass_properties.inertia_kg_m2,
        runtime->compound_mass_properties.inverse_mass,
        runtime->compound_mass_properties.inverse_inertia,
        runtime->compound_position_m.x,
        runtime->compound_position_m.y,
        center_of_mass_world_m.x,
        center_of_mass_world_m.y,
        runtime->compound_velocity_mps.x,
        runtime->compound_velocity_mps.y,
        runtime->compound_angle_rad,
        runtime->compound_angular_velocity_radps,
        contacts->total_count);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    char contact_summary[8192];
    if (!ball_compound_room_contact_summary_write(
            contacts,
            runtime->compound_shape.part_count,
            contact_summary,
            sizeof(contact_summary)) ||
        !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "\n") ||
        !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, contact_summary)) {
        return false;
    }

    return true;
}

bool ball_rigid_mask_runtime_write_response_summary(
    const BallRigidMaskRuntimeResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->contact_count < 0 ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->pre_position_m) ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->pre_center_of_mass_m) ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->pre_velocity_mps) ||
        !isfinite(summary->pre_angle_rad) ||
        !isfinite(summary->pre_angular_velocity_radps) ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->post_position_m) ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->post_center_of_mass_m) ||
        !ball_rigid_mask_runtime_is_finite_vec2(summary->post_velocity_mps) ||
        !isfinite(summary->post_angle_rad) ||
        !isfinite(summary->post_angular_velocity_radps)) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "generated_compound_pre origin=(%.3f,%.3f)m center=(%.3f,%.3f)m velocity=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "generated_compound_contacts=%d\n"
        "solved_contact_index=%d\n"
        "solved_part_index=%d\n"
        "solved_part_shape=%s\n",
        summary->pre_position_m.x,
        summary->pre_position_m.y,
        summary->pre_center_of_mass_m.x,
        summary->pre_center_of_mass_m.y,
        summary->pre_velocity_mps.x,
        summary->pre_velocity_mps.y,
        summary->pre_angle_rad,
        summary->pre_angular_velocity_radps,
        summary->contact_count,
        summary->solved_contact_index,
        summary->solved_part_index,
        ball_collision_shape_kind_name(summary->solved_part_shape_kind));
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    if (summary->contact_count > 0) {
        char contact_summary[512];
        char angular_summary[1024];
        char friction_summary[1024];
        if (!ball_contact_manifold_write_summary(
                &summary->contact_record.manifold,
                contact_summary,
                sizeof(contact_summary)) ||
            !ball_rigid_solver_angular_result_write_summary(
                &summary->solver_result.normal,
                summary->body_a_id,
                summary->body_b_id,
                angular_summary,
                sizeof(angular_summary)) ||
            !ball_rigid_solver_friction_result_write_summary(
                &summary->solver_result,
                summary->body_a_id,
                summary->body_b_id,
                friction_summary,
                sizeof(friction_summary)) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "generated_compound_contact[0]=part=")) {
            return false;
        }

        char part_prefix[64];
        written = snprintf(
            part_prefix,
            sizeof(part_prefix),
            "%d part_shape=%s ",
            summary->contact_record.part_index,
            ball_collision_shape_kind_name(summary->contact_record.part_shape_kind));
        if (written < 0 || (size_t)written >= sizeof(part_prefix) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, part_prefix) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, contact_summary) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "generated_compound_angular_solve[0]=") ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, angular_summary) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "generated_compound_friction_solve[0]=") ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, friction_summary) ||
            !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    char post_summary[512];
    written = snprintf(
        post_summary,
        sizeof(post_summary),
        "generated_compound_post origin=(%.3f,%.3f)m center=(%.3f,%.3f)m velocity=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "generated_compound_friction_applied=%d",
        summary->post_position_m.x,
        summary->post_position_m.y,
        summary->post_center_of_mass_m.x,
        summary->post_center_of_mass_m.y,
        summary->post_velocity_mps.x,
        summary->post_velocity_mps.y,
        summary->post_angle_rad,
        summary->post_angular_velocity_radps,
        summary->solver_result.friction_applied ? 1 : 0);
    if (written < 0 || (size_t)written >= sizeof(post_summary) ||
        !ball_rigid_mask_runtime_append(buffer, buffer_size, &offset, post_summary)) {
        return false;
    }

    return true;
}

bool ball_rigid_mask_runtime_write_curated_contact_summary(
    const char* set_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        set_name == NULL ||
        strcmp(set_name, "phase9_curated_v1") != 0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_curated_runtime_contact set=%s fixtures=%d",
        set_name,
        ball_collision_mask_fixture_curated_count());
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int fixture_index = 0; fixture_index < ball_collision_mask_fixture_curated_count(); ++fixture_index) {
        const char* fixture_name = ball_collision_mask_fixture_curated_name(fixture_index);
        BallRigidMaskRuntime2D runtime = {0};
        BallCompoundRoomContactSummary2D contacts = {0};
        char summary[12288];
        if (fixture_name == NULL ||
            !ball_rigid_mask_runtime_init_named(
                &runtime,
                fixture_name,
                room_width_m,
                room_height_m,
                gravity_y_mps2,
                linear_drag_per_second,
                restitution,
                wall_tangent_damping,
                pair_tangent_damping) ||
            !ball_rigid_mask_runtime_set_contact_fixture(&runtime) ||
            !ball_rigid_mask_runtime_generate_contacts(&runtime, &contacts) ||
            !ball_rigid_mask_runtime_write_summary(&runtime, &contacts, summary, sizeof(summary))) {
            return false;
        }
        ball_rigid_mask_runtime_normalize_negative_zero(summary);

        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ncurated_runtime_contact[%d]=%s generated_fixture=%s\n%s",
            fixture_index,
            runtime.source_fixture_name,
            runtime.generated_fixture_name,
            summary);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }

    ball_rigid_mask_runtime_normalize_negative_zero(buffer);
    return true;
}

bool ball_rigid_mask_runtime_write_curated_response_summary(
    const char* set_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping,
    double dt_seconds,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        set_name == NULL ||
        strcmp(set_name, "phase9_curated_v1") != 0 ||
        !isfinite(dt_seconds) ||
        dt_seconds < 0.0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_curated_response set=%s fixtures=%d",
        set_name,
        ball_collision_mask_fixture_curated_count());
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int fixture_index = 0; fixture_index < ball_collision_mask_fixture_curated_count(); ++fixture_index) {
        const char* fixture_name = ball_collision_mask_fixture_curated_name(fixture_index);
        BallRigidMaskRuntime2D runtime = {0};
        BallRigidMaskRuntimeResponseSummary2D response = {0};
        char summary[8192];
        if (fixture_name == NULL ||
            !ball_rigid_mask_runtime_init_named(
                &runtime,
                fixture_name,
                room_width_m,
                room_height_m,
                gravity_y_mps2,
                linear_drag_per_second,
                restitution,
                wall_tangent_damping,
                pair_tangent_damping) ||
            !ball_rigid_mask_runtime_set_contact_fixture(&runtime) ||
            !ball_rigid_mask_runtime_apply_first_contact_response(&runtime, dt_seconds, &response) ||
            !ball_rigid_mask_runtime_write_response_summary(&response, summary, sizeof(summary))) {
            return false;
        }
        ball_rigid_mask_runtime_normalize_negative_zero(summary);

        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ncurated_response[%d]=%s generated_fixture=%s runtime_gate=%s\n%s",
            fixture_index,
            runtime.source_fixture_name,
            runtime.generated_fixture_name,
            runtime.gate_name,
            summary);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }

    ball_rigid_mask_runtime_normalize_negative_zero(buffer);
    return true;
}
