#include "physics/rigid2d/rigid_random_scene_exact_wall_resting_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <string.h>

typedef struct BallRigidRandomSceneExactWallSource2D {
    int body_index;
    int body_id;
    BallCollisionShape2D shape;
} BallRigidRandomSceneExactWallSource2D;

static BallCollisionVec2 ball_exact_wall_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_exact_wall_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_exact_wall_cross_scalar_vec2(double scalar, BallCollisionVec2 value) {
    return ball_collision_vec2(-scalar * value.y, scalar * value.x);
}

static double ball_exact_wall_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static bool ball_exact_wall_shape_vertices(
    const BallCollisionShape2D* shape,
    BallCollisionVec2* out_vertices,
    int* out_vertex_count) {
    if (shape == NULL || out_vertices == NULL || out_vertex_count == NULL) {
        return false;
    }

    if (shape->kind == BALL_COLLISION_SHAPE_BOX) {
        const double half_width = shape->data.box.half_width_m;
        const double half_height = shape->data.box.half_height_m;
        out_vertices[0] = ball_exact_wall_vec2_add(shape->offset_m, ball_collision_vec2(-half_width, -half_height));
        out_vertices[1] = ball_exact_wall_vec2_add(shape->offset_m, ball_collision_vec2(half_width, -half_height));
        out_vertices[2] = ball_exact_wall_vec2_add(shape->offset_m, ball_collision_vec2(half_width, half_height));
        out_vertices[3] = ball_exact_wall_vec2_add(shape->offset_m, ball_collision_vec2(-half_width, half_height));
        *out_vertex_count = 4;
        return true;
    }

    if (shape->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
        shape->data.polygon.vertex_count > 0 &&
        shape->data.polygon.vertex_count <= BALL_COLLISION_MAX_POLYGON_VERTICES) {
        for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
            out_vertices[i] = ball_exact_wall_vec2_add(shape->data.polygon.vertices[i], shape->offset_m);
        }
        *out_vertex_count = shape->data.polygon.vertex_count;
        return true;
    }

    return false;
}

static int ball_exact_wall_collect_sources(
    const BallRigidRandomScene2D* scene,
    BallRigidRandomSceneExactWallSource2D* out_sources,
    int source_capacity) {
    if (scene == NULL || out_sources == NULL || source_capacity <= 0) {
        return -1;
    }

    int count = 0;
    for (int i = 0; i < scene->body_count; ++i) {
        const BallRigidRandomSceneBodyDescriptor2D* body = &scene->bodies[i];
        if (body->exact_convex_available &&
            ball_collision_shape_validate(&body->exact_convex_shape)) {
            if (count >= source_capacity) {
                return -1;
            }
            out_sources[count].body_index = i;
            out_sources[count].body_id = body->body_id;
            out_sources[count].shape = body->exact_convex_shape;
            ++count;
        } else if (body->exact_compound_index >= 0 &&
                   body->exact_compound_index < scene->compound_body_count &&
                   ball_collision_compound_shape_validate(&scene->compounds[body->exact_compound_index])) {
            const BallCollisionCompoundShape2D* compound = &scene->compounds[body->exact_compound_index];
            for (int part = 0; part < compound->part_count; ++part) {
                if (count >= source_capacity) {
                    return -1;
                }
                out_sources[count].body_index = i;
                out_sources[count].body_id = body->body_id;
                out_sources[count].shape = compound->parts[part].shape;
                ++count;
            }
        }
    }
    return count;
}

static double ball_exact_wall_contact_normal_speed(
    const BallRigidBody2D* body,
    const BallContactManifold2D* manifold,
    BallCollisionVec2 point) {
    const BallCollisionVec2 offset = ball_exact_wall_vec2_sub(point, body->position_m);
    const BallCollisionVec2 velocity = ball_exact_wall_vec2_add(
        body->velocity_mps,
        ball_exact_wall_cross_scalar_vec2(body->angular_velocity_radps, offset));
    return -ball_exact_wall_dot(velocity, manifold->normal_from_a_to_b);
}

static bool ball_exact_wall_point_manifold(
    const BallContactManifold2D* source,
    int point_index,
    double penetration_depth_m,
    BallContactManifold2D* out_manifold) {
    if (source == NULL ||
        out_manifold == NULL ||
        point_index < 0 ||
        point_index >= source->contact_point_count) {
        return false;
    }

    *out_manifold = *source;
    out_manifold->contact_points_m[0] = source->contact_points_m[point_index];
    out_manifold->contact_point_count = 1;
    out_manifold->penetration_depth_m = penetration_depth_m;
    return true;
}

static bool ball_exact_wall_apply_support_contact(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidBody2D* body,
    const BallContactManifold2D* contact,
    int* in_out_frame_contact_count) {
    if (runtime == NULL ||
        body == NULL ||
        contact == NULL ||
        in_out_frame_contact_count == NULL ||
        body->is_static) {
        return false;
    }
    if (contact->contact_point_count <= 0) {
        return true;
    }

    double min_normal_speed = 0.0;
    for (int point = 0; point < contact->contact_point_count; ++point) {
        const double speed = ball_exact_wall_contact_normal_speed(body, contact, contact->contact_points_m[point]);
        if (point == 0 || speed < min_normal_speed) {
            min_normal_speed = speed;
        }
    }
    if (contact->penetration_depth_m > 0.250 || min_normal_speed <= -3.000) {
        return true;
    }

    BallRigidBody2D wall_body;
    memset(&wall_body, 0, sizeof(wall_body));
    wall_body.id = contact->body_b_id;
    wall_body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    wall_body.shape.data.box.half_width_m = 0.5;
    wall_body.shape.data.box.half_height_m = 0.5;
    wall_body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    wall_body.angle_rad = 0.0;
    wall_body.angular_velocity_radps = 0.0;
    wall_body.material = ball_rigid_body_material(0.0, runtime->scene.config.friction);
    wall_body.mass_kg = 0.0;
    wall_body.inverse_mass = 0.0;
    wall_body.inertia_kg_m2 = 0.0;
    wall_body.inverse_inertia = 0.0;
    wall_body.is_static = true;
    wall_body.lock_rotation = true;

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.0;
    solver.positional_correction_percent =
        contact->contact_point_count > 1 ? 1.0 / (double)contact->contact_point_count : 0.8;
    solver.positional_slop_m = 0.001;
    solver.enable_friction = runtime->scene.config.friction > 0.0;
    solver.friction_coefficient = fmax(runtime->scene.config.friction, 0.35);

    const double angular_before = fabs(body->angular_velocity_radps);
    double total_normal_impulse = 0.0;
    double total_correction = 0.0;
    int applied_points = 0;
    int friction_applied = 0;
    for (int point = 0; point < contact->contact_point_count; ++point) {
        BallContactManifold2D point_contact;
        if (!ball_exact_wall_point_manifold(
                contact,
                point,
                contact->penetration_depth_m / (double)contact->contact_point_count,
                &point_contact)) {
            continue;
        }
        wall_body.position_m = point_contact.contact_points_m[0];
        point_contact.shape_a_kind = body->shape.kind;
        point_contact.shape_b_kind = wall_body.shape.kind;

        BallRigidSolverFrictionResult2D result;
        if (!ball_rigid_solver_apply_contact_friction(body, &wall_body, &point_contact, solver, 0.0, &result)) {
            continue;
        }
        ++applied_points;
        total_normal_impulse += result.normal.normal_impulse_kg_mps;
        total_correction += result.normal.correction_depth_m;
        if (result.friction_applied) {
            friction_applied = 1;
        }
    }
    if (applied_points <= 0) {
        return true;
    }

    if (applied_points >= 2 && angular_before > 0.0) {
        body->angular_velocity_radps *= 0.35;
    }

    const double angular_after = fabs(body->angular_velocity_radps);
    ++runtime->exact_ccd_wall_resting_solver_frame_count;
    runtime->exact_ccd_wall_resting_solver_contact_count += applied_points;
    if (applied_points >= 2) {
        ++runtime->exact_ccd_wall_resting_solver_multi_point_count;
    }
    if (friction_applied) {
        ++runtime->exact_ccd_wall_resting_solver_static_hold_count;
    }
    if (angular_after < angular_before) {
        ++runtime->exact_ccd_wall_resting_solver_angular_reduced_count;
    }
    if (contact->penetration_depth_m <= 0.005 && angular_after <= 0.025) {
        ++runtime->exact_ccd_wall_resting_solver_sleep_eligible_count;
    }
    if (angular_before > runtime->exact_ccd_wall_resting_solver_max_abs_angular_before_radps) {
        runtime->exact_ccd_wall_resting_solver_max_abs_angular_before_radps = angular_before;
    }
    if (angular_after > runtime->exact_ccd_wall_resting_solver_max_abs_angular_after_radps) {
        runtime->exact_ccd_wall_resting_solver_max_abs_angular_after_radps = angular_after;
    }

    runtime->total_contacts_solved += applied_points;
    runtime->total_normal_impulse_kg_mps += total_normal_impulse;
    runtime->total_correction_depth_m += total_correction;
    if (contact->penetration_depth_m > runtime->max_overlap_m) {
        runtime->max_overlap_m = contact->penetration_depth_m;
    }
    *in_out_frame_contact_count += applied_points;
    return true;
}

bool ball_rigid_random_scene_exact_apply_visual_wall_resting_support(
    BallRigidRandomSceneRuntime2D* runtime,
    int* in_out_frame_contact_count) {
    if (runtime == NULL || in_out_frame_contact_count == NULL || !runtime->exact_ccd_visual_policy_enabled) {
        return true;
    }

    BallRigidRandomSceneExactWallSource2D sources[BALL_RIGID_RANDOM_SCENE_MAX_BODIES * 3];
    memset(sources, 0, sizeof(sources));
    const int source_count = ball_exact_wall_collect_sources(
        &runtime->scene,
        sources,
        (int)(sizeof(sources) / sizeof(sources[0])));
    if (source_count <= 0) {
        return true;
    }

    for (int source_index = 0; source_index < source_count; ++source_index) {
        BallRigidBody2D* body = &runtime->bodies[sources[source_index].body_index];
        if (body->is_static) {
            continue;
        }

        BallCollisionVec2 local_vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
        int vertex_count = 0;
        BallContactManifold2D wall_contacts[BALL_ROOM_WALL_COUNT];
        if (!ball_exact_wall_shape_vertices(&sources[source_index].shape, local_vertices, &vertex_count)) {
            continue;
        }
        const int contact_count = ball_contact_polygon_room_walls(
            sources[source_index].body_id,
            2901,
            local_vertices,
            vertex_count,
            body->position_m,
            body->angle_rad,
            runtime->scene.config.room_width_m,
            runtime->scene.config.room_height_m,
            wall_contacts,
            BALL_ROOM_WALL_COUNT);
        if (contact_count < 0) {
            continue;
        }
        for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
            if (!ball_exact_wall_apply_support_contact(
                    runtime,
                    body,
                    &wall_contacts[contact_index],
                    in_out_frame_contact_count)) {
                return false;
            }
        }
    }
    return true;
}
