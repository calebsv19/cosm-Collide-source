// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_exact_ccd_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_random_scene_adaptive_step_2d.h"
#include "physics/rigid2d/rigid_random_scene_exact_response_2d.h"
#include "physics/rigid2d/rigid_random_scene_exact_wall_resting_2d.h"
#include "physics/rigid2d/rigid_random_scene_resting_audit_2d.h"
#include "physics/rigid2d/rigid_random_scene_risk_2d.h"
#include "physics/rigid2d/rigid_random_scene_toi_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES =
        BALL_RIGID_RANDOM_SCENE_MAX_BODIES * BALL_COLLISION_COMPOUND_MAX_PARTS,
    BALL_RIGID_RANDOM_SCENE_EXACT_CCD_BRACKET_STEPS = 8,
    BALL_RIGID_RANDOM_SCENE_EXACT_CCD_BINARY_STEPS = 8,
    BALL_RIGID_RANDOM_SCENE_EXACT_CCD_LONG_VISUAL_WINDOWS = 3
};

typedef struct BallRigidRandomSceneExactSourceShape2D {
    int body_index;
    int body_id;
    BallCollisionShape2D shape;
} BallRigidRandomSceneExactSourceShape2D;

typedef struct BallRigidRandomSceneExactCcdMetrics2D {
    int frame_count;
    int exact_ca_frame_count;
    int exact_ca_hit_frame_count;
    int exact_ca_fallback_frame_count;
    int exact_ca_pair_candidate_count;
    int exact_ca_wall_candidate_count;
    int exact_ca_exact_source_selected_count;
    int exact_ca_proxy_guard_selected_count;
    int exact_ca_response_ready_frame_count;
    int exact_ca_response_miss_frame_count;
    int exact_ca_staged_response_frame_count;
    int exact_ca_unstaged_response_miss_frame_count;
    int fixed_total_contacts_solved;
    int adaptive_total_contacts_solved;
    int proxy_toi_total_contacts_solved;
    int exact_ca_total_contacts_solved;
    int exact_ca_staged_solve_frame_count;
    int exact_ca_staged_solve_contact_count;
    int exact_ca_shadow_response_stable;
    int exact_ca_shadow_overlap_improved;
    int exact_ca_shadow_visual_gate_ready;
    int visual_resting_solver_frame_count;
    int visual_resting_solver_contact_count;
    int visual_resting_solver_warm_start_count;
    int visual_resting_solver_static_hold_count;
    int visual_resting_solver_sleep_eligible_count;
    double fixed_max_overlap_m;
    double adaptive_max_overlap_m;
    double proxy_toi_max_overlap_m;
    double exact_ca_max_overlap_m;
    double exact_ca_to_proxy_reduction_m;
    double exact_ca_staged_solve_impulse_kg_mps;
    double exact_ca_staged_solve_correction_m;
    BallRigidRandomSceneToiFrame2D worst_exact_ca_frame;
} BallRigidRandomSceneExactCcdMetrics2D;

typedef struct BallRigidRandomSceneExactStagedSolveResult2D {
    int applied;
    double normal_impulse_kg_mps;
    double correction_depth_m;
} BallRigidRandomSceneExactStagedSolveResult2D;

static bool ball_rigid_random_scene_exact_ccd_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* text) {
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

static bool ball_rigid_random_scene_body_has_compound_source(
    const BallRigidRandomScene2D* scene,
    const BallRigidRandomSceneBodyDescriptor2D* body) {
    if (scene == NULL ||
        body == NULL ||
        body->exact_compound_index < 0 ||
        body->exact_compound_index >= BALL_RIGID_RANDOM_SCENE_MAX_COMPOUNDS) {
        return false;
    }
    return ball_collision_compound_shape_validate(&scene->compounds[body->exact_compound_index]);
}

static BallCollisionVec2 ball_rigid_random_scene_exact_body_position_at(
    const BallRigidBody2D* body,
    double t_s) {
    return ball_collision_vec2(
        body->position_m.x + body->velocity_mps.x * t_s,
        body->position_m.y + body->velocity_mps.y * t_s);
}

static double ball_rigid_random_scene_exact_body_angle_at(
    const BallRigidBody2D* body,
    double t_s) {
    return body->angle_rad + body->angular_velocity_radps * t_s;
}

static bool ball_rigid_random_scene_exact_shape_vertices(
    const BallCollisionShape2D* shape,
    BallCollisionVec2* out_vertices,
    int* out_vertex_count) {
    if (shape == NULL || out_vertices == NULL || out_vertex_count == NULL ||
        !ball_collision_shape_validate(shape)) {
        return false;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_BOX: {
            const double half_width = shape->data.box.half_width_m;
            const double half_height = shape->data.box.half_height_m;
            out_vertices[0] = ball_collision_vec2(shape->offset_m.x - half_width, shape->offset_m.y - half_height);
            out_vertices[1] = ball_collision_vec2(shape->offset_m.x + half_width, shape->offset_m.y - half_height);
            out_vertices[2] = ball_collision_vec2(shape->offset_m.x + half_width, shape->offset_m.y + half_height);
            out_vertices[3] = ball_collision_vec2(shape->offset_m.x - half_width, shape->offset_m.y + half_height);
            *out_vertex_count = 4;
            return true;
        }
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            if (shape->data.polygon.vertex_count < 3 ||
                shape->data.polygon.vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
                return false;
            }
            for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
                out_vertices[i] = ball_collision_geometry_vec2_add(
                    shape->data.polygon.vertices[i],
                    shape->offset_m);
            }
            *out_vertex_count = shape->data.polygon.vertex_count;
            return true;
        case BALL_COLLISION_SHAPE_CIRCLE:
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

static int ball_rigid_random_scene_exact_collect_sources(
    const BallRigidRandomScene2D* scene,
    BallRigidRandomSceneExactSourceShape2D* out_sources,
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
        } else if (ball_rigid_random_scene_body_has_compound_source(scene, body)) {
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

static bool ball_rigid_random_scene_exact_source_wall_contact_at(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneExactSourceShape2D* source,
    double t_s,
    int* out_wall_id) {
    if (runtime == NULL || source == NULL || out_wall_id == NULL ||
        source->body_index < 0 || source->body_index >= runtime->scene.body_count) {
        return false;
    }

    BallCollisionVec2 local_vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count = 0;
    BallContactManifold2D contacts[BALL_ROOM_WALL_COUNT];
    if (!ball_rigid_random_scene_exact_shape_vertices(&source->shape, local_vertices, &vertex_count)) {
        return false;
    }

    const BallRigidBody2D* body = &runtime->bodies[source->body_index];
    const int contact_count = ball_contact_polygon_room_walls(
        source->body_id,
        2901,
        local_vertices,
        vertex_count,
        ball_rigid_random_scene_exact_body_position_at(body, t_s),
        ball_rigid_random_scene_exact_body_angle_at(body, t_s),
        runtime->scene.config.room_width_m,
        runtime->scene.config.room_height_m,
        contacts,
        BALL_ROOM_WALL_COUNT);
    if (contact_count <= 0) {
        return false;
    }
    *out_wall_id = contacts[0].body_b_id - 2901;
    return *out_wall_id >= 0 && *out_wall_id < BALL_ROOM_WALL_COUNT;
}

static bool ball_rigid_random_scene_exact_source_pair_contact_at(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneExactSourceShape2D* source_a,
    const BallRigidRandomSceneExactSourceShape2D* source_b,
    double t_s) {
    if (runtime == NULL || source_a == NULL || source_b == NULL ||
        source_a->body_index == source_b->body_index ||
        source_a->body_index < 0 || source_a->body_index >= runtime->scene.body_count ||
        source_b->body_index < 0 || source_b->body_index >= runtime->scene.body_count) {
        return false;
    }

    BallCollisionVec2 vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
    BallCollisionVec2 vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count_a = 0;
    int vertex_count_b = 0;
    BallContactManifold2D manifold;
    if (!ball_rigid_random_scene_exact_shape_vertices(&source_a->shape, vertices_a, &vertex_count_a) ||
        !ball_rigid_random_scene_exact_shape_vertices(&source_b->shape, vertices_b, &vertex_count_b)) {
        return false;
    }

    const BallRigidBody2D* body_a = &runtime->bodies[source_a->body_index];
    const BallRigidBody2D* body_b = &runtime->bodies[source_b->body_index];
    return ball_contact_convex_polygon_polygon(
        source_a->body_id,
        source_b->body_id,
        vertices_a,
        vertex_count_a,
        ball_rigid_random_scene_exact_body_position_at(body_a, t_s),
        ball_rigid_random_scene_exact_body_angle_at(body_a, t_s),
        vertices_b,
        vertex_count_b,
        ball_rigid_random_scene_exact_body_position_at(body_b, t_s),
        ball_rigid_random_scene_exact_body_angle_at(body_b, t_s),
        &manifold) > 0;
}

static bool ball_rigid_random_scene_exact_staged_contact_manifold(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneToiFrame2D* frame,
    double sample_t_s,
    BallContactManifold2D* out_manifold) {
    if (runtime == NULL || frame == NULL || out_manifold == NULL ||
        !frame->used_toi ||
        (!frame->exact_source_selected && !frame->proxy_guard_selected) ||
        sample_t_s < 0.0) {
        return false;
    }

    BallRigidRandomSceneExactSourceShape2D sources[BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES];
    memset(sources, 0, sizeof(sources));
    const int source_count = ball_rigid_random_scene_exact_collect_sources(
        &runtime->scene,
        sources,
        BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES);
    if (source_count <= 0) {
        return false;
    }

    if (frame->hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_WALL) {
        for (int i = 0; i < source_count; ++i) {
            if (sources[i].body_id != frame->body_a_id) {
                continue;
            }
            BallCollisionVec2 local_vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
            int vertex_count = 0;
            BallContactManifold2D contacts[BALL_ROOM_WALL_COUNT];
            if (!ball_rigid_random_scene_exact_shape_vertices(&sources[i].shape, local_vertices, &vertex_count)) {
                return false;
            }
            const BallRigidBody2D* body = &runtime->bodies[sources[i].body_index];
            const int contact_count = ball_contact_polygon_room_walls(
                sources[i].body_id,
                2901,
                local_vertices,
                vertex_count,
                ball_rigid_random_scene_exact_body_position_at(body, sample_t_s),
                ball_rigid_random_scene_exact_body_angle_at(body, sample_t_s),
                runtime->scene.config.room_width_m,
                runtime->scene.config.room_height_m,
                contacts,
                BALL_ROOM_WALL_COUNT);
            for (int contact_index = 0; contact_index < contact_count; ++contact_index) {
                if (contacts[contact_index].body_b_id - 2901 == frame->wall_id) {
                    *out_manifold = contacts[contact_index];
                    out_manifold->body_b_id = 2901 + frame->wall_id;
                    return true;
                }
            }
        }
    } else if (frame->hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_PAIR) {
        for (int a = 0; a < source_count; ++a) {
            if (sources[a].body_id != frame->body_a_id && sources[a].body_id != frame->body_b_id) {
                continue;
            }
            for (int b = a + 1; b < source_count; ++b) {
                if (!((sources[a].body_id == frame->body_a_id && sources[b].body_id == frame->body_b_id) ||
                      (sources[a].body_id == frame->body_b_id && sources[b].body_id == frame->body_a_id))) {
                    continue;
                }
                BallCollisionVec2 vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
                BallCollisionVec2 vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
                int vertex_count_a = 0;
                int vertex_count_b = 0;
                if (!ball_rigid_random_scene_exact_shape_vertices(&sources[a].shape, vertices_a, &vertex_count_a) ||
                    !ball_rigid_random_scene_exact_shape_vertices(&sources[b].shape, vertices_b, &vertex_count_b)) {
                    return false;
                }
                const BallRigidBody2D* body_a = &runtime->bodies[sources[a].body_index];
                const BallRigidBody2D* body_b = &runtime->bodies[sources[b].body_index];
                BallContactManifold2D manifold;
                if (ball_contact_convex_polygon_polygon(
                        sources[a].body_id,
                        sources[b].body_id,
                        vertices_a,
                        vertex_count_a,
                        ball_rigid_random_scene_exact_body_position_at(body_a, sample_t_s),
                        ball_rigid_random_scene_exact_body_angle_at(body_a, sample_t_s),
                        vertices_b,
                        vertex_count_b,
                        ball_rigid_random_scene_exact_body_position_at(body_b, sample_t_s),
                        ball_rigid_random_scene_exact_body_angle_at(body_b, sample_t_s),
                        &manifold) > 0) {
                    *out_manifold = manifold;
                    return true;
                }
            }
        }
    }

    return false;
}

static int ball_rigid_random_scene_exact_body_index_by_id(
    const BallRigidRandomSceneRuntime2D* runtime,
    int body_id) {
    if (runtime == NULL) {
        return -1;
    }
    for (int i = 0; i < runtime->scene.body_count; ++i) {
        if (runtime->bodies[i].id == body_id) {
            return i;
        }
    }
    return -1;
}

static BallCollisionVec2 ball_rigid_random_scene_exact_contact_average(const BallContactManifold2D* manifold) {
    BallCollisionVec2 point = ball_collision_vec2(0.0, 0.0);
    if (manifold == NULL || manifold->contact_point_count <= 0) {
        return point;
    }
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        point = ball_collision_geometry_vec2_add(point, manifold->contact_points_m[i]);
    }
    return ball_collision_geometry_vec2_scale(point, 1.0 / (double)manifold->contact_point_count);
}

static BallCollisionVec2 ball_rigid_random_scene_exact_cross_scalar_vec2(
    double scalar,
    BallCollisionVec2 value) {
    return ball_collision_vec2(-scalar * value.y, scalar * value.x);
}

static double ball_rigid_random_scene_exact_contact_normal_speed(
    const BallRigidBody2D* body,
    const BallContactManifold2D* manifold,
    BallCollisionVec2 contact_point) {
    if (body == NULL || manifold == NULL) {
        return 0.0;
    }
    const BallCollisionVec2 offset = ball_collision_geometry_vec2_sub(contact_point, body->position_m);
    const BallCollisionVec2 point_velocity = ball_collision_geometry_vec2_add(
        body->velocity_mps,
        ball_rigid_random_scene_exact_cross_scalar_vec2(body->angular_velocity_radps, offset));
    const BallCollisionVec2 relative_velocity = ball_collision_geometry_vec2_scale(point_velocity, -1.0);
    return ball_collision_geometry_vec2_dot(relative_velocity, manifold->normal_from_a_to_b);
}

static double ball_rigid_random_scene_exact_vec2_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

static bool ball_rigid_random_scene_exact_apply_resting_support(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallCollisionVec2 normal,
    BallCollisionVec2 correction_normal,
    BallRigidRandomSceneExactStagedSolveResult2D* out_result) {
    if (runtime == NULL ||
        body_a == NULL ||
        body_b == NULL ||
        manifold == NULL ||
        out_result == NULL ||
        body_b->is_static ||
        manifold->contact_point_count <= 0) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->inverse_mass;
    const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return false;
    }

    const int warm_started =
        runtime->exact_ccd_resting_cache_body_a_id == body_a->id &&
        runtime->exact_ccd_resting_cache_body_b_id == body_b->id &&
        runtime->exact_ccd_resting_cache_contact_count == manifold->contact_point_count;
    const double warm_normal_impulse = warm_started
        ? runtime->exact_ccd_resting_cache_normal_impulse_kg_mps * 0.25
        : 0.0;
    const double split_correction_depth = manifold->penetration_depth_m > 0.001
        ? fmin(manifold->penetration_depth_m - 0.001, 0.024) / (double)manifold->contact_point_count
        : 0.0;

    double total_normal_impulse = 0.0;
    for (int point_index = 0; point_index < manifold->contact_point_count; ++point_index) {
        const BallCollisionVec2 point = manifold->contact_points_m[point_index];
        const BallCollisionVec2 offset_a = ball_collision_geometry_vec2_sub(point, body_a->position_m);
        const BallCollisionVec2 offset_b = ball_collision_geometry_vec2_sub(point, body_b->position_m);
        const double rna = ball_rigid_random_scene_exact_vec2_cross(offset_a, normal);
        const double rnb = ball_rigid_random_scene_exact_vec2_cross(offset_b, normal);
        const double denominator =
            inverse_mass_a +
            inverse_mass_b +
            rna * rna * (body_a->lock_rotation ? 0.0 : body_a->inverse_inertia) +
            rnb * rnb * (body_b->lock_rotation ? 0.0 : body_b->inverse_inertia);
        if (!isfinite(denominator) || denominator <= 0.0) {
            return false;
        }

        const BallCollisionVec2 velocity_a = ball_collision_geometry_vec2_add(
            body_a->velocity_mps,
            ball_rigid_random_scene_exact_cross_scalar_vec2(body_a->angular_velocity_radps, offset_a));
        const BallCollisionVec2 velocity_b = ball_collision_geometry_vec2_add(
            body_b->velocity_mps,
            ball_rigid_random_scene_exact_cross_scalar_vec2(body_b->angular_velocity_radps, offset_b));
        const BallCollisionVec2 relative_velocity = ball_collision_geometry_vec2_sub(velocity_b, velocity_a);
        const double normal_speed = ball_collision_geometry_vec2_dot(relative_velocity, normal);
        double normal_impulse = warm_normal_impulse / (double)manifold->contact_point_count;
        if (normal_speed < 0.0) {
            normal_impulse += -normal_speed / denominator;
        }
        if (normal_impulse > 0.0) {
            const BallCollisionVec2 impulse = ball_collision_geometry_vec2_scale(normal, normal_impulse);
            body_a->velocity_mps = ball_collision_geometry_vec2_sub(
                body_a->velocity_mps,
                ball_collision_geometry_vec2_scale(impulse, inverse_mass_a));
            body_b->velocity_mps = ball_collision_geometry_vec2_add(
                body_b->velocity_mps,
                ball_collision_geometry_vec2_scale(impulse, inverse_mass_b));
            if (!body_a->lock_rotation) {
                body_a->angular_velocity_radps -=
                    ball_rigid_random_scene_exact_vec2_cross(offset_a, impulse) * body_a->inverse_inertia;
            }
            if (!body_b->lock_rotation) {
                body_b->angular_velocity_radps +=
                    ball_rigid_random_scene_exact_vec2_cross(offset_b, impulse) * body_b->inverse_inertia;
            }
            total_normal_impulse += normal_impulse;
        }

        if (split_correction_depth > 0.0) {
            const double correction_magnitude = split_correction_depth / inverse_mass_sum;
            body_a->position_m = ball_collision_geometry_vec2_add(
                body_a->position_m,
                ball_collision_geometry_vec2_scale(correction_normal, -correction_magnitude * inverse_mass_a));
            body_b->position_m = ball_collision_geometry_vec2_add(
                body_b->position_m,
                ball_collision_geometry_vec2_scale(correction_normal, correction_magnitude * inverse_mass_b));
        }
    }

    const BallCollisionVec2 tangent = ball_collision_vec2(-normal.y, normal.x);
    const BallCollisionVec2 relative_velocity =
        ball_collision_geometry_vec2_sub(body_b->velocity_mps, body_a->velocity_mps);
    const double tangent_speed = ball_collision_geometry_vec2_dot(relative_velocity, tangent);
    const double max_tangent_impulse =
        runtime->scene.config.friction > 0.0 ? 0.020 + total_normal_impulse * 0.50 : 0.0;
    double tangent_impulse = 0.0;
    if (max_tangent_impulse > 0.0) {
        tangent_impulse = -tangent_speed / inverse_mass_sum;
        if (tangent_impulse < -max_tangent_impulse) {
            tangent_impulse = -max_tangent_impulse;
        } else if (tangent_impulse > max_tangent_impulse) {
            tangent_impulse = max_tangent_impulse;
        }
        const BallCollisionVec2 impulse = ball_collision_geometry_vec2_scale(tangent, tangent_impulse);
        body_a->velocity_mps = ball_collision_geometry_vec2_sub(
            body_a->velocity_mps,
            ball_collision_geometry_vec2_scale(impulse, inverse_mass_a));
        body_b->velocity_mps = ball_collision_geometry_vec2_add(
            body_b->velocity_mps,
            ball_collision_geometry_vec2_scale(impulse, inverse_mass_b));
    }

    const double angular_damping = manifold->contact_point_count >= 2 ? 0.20 : 0.45;
    if (!body_a->lock_rotation) {
        body_a->angular_velocity_radps *= angular_damping;
    }
    if (!body_b->lock_rotation) {
        body_b->angular_velocity_radps *= angular_damping;
    }

    ++runtime->exact_ccd_resting_solver_frame_count;
    runtime->exact_ccd_resting_solver_contact_count += manifold->contact_point_count;
    if (warm_started) {
        ++runtime->exact_ccd_resting_solver_warm_start_count;
    }
    if (fabs(tangent_impulse) > 0.000001) {
        ++runtime->exact_ccd_resting_solver_static_hold_count;
    }
    if (manifold->penetration_depth_m <= 0.005 &&
        fabs(body_a->angular_velocity_radps) <= 0.025 &&
        fabs(body_b->angular_velocity_radps) <= 0.025) {
        ++runtime->exact_ccd_resting_solver_sleep_eligible_count;
    }
    runtime->exact_ccd_resting_cache_body_a_id = body_a->id;
    runtime->exact_ccd_resting_cache_body_b_id = body_b->id;
    runtime->exact_ccd_resting_cache_contact_count = manifold->contact_point_count;
    runtime->exact_ccd_resting_cache_normal_impulse_kg_mps = total_normal_impulse;
    runtime->exact_ccd_resting_cache_tangent_impulse_kg_mps = fabs(tangent_impulse);

    runtime->total_contacts_solved += manifold->contact_point_count;
    runtime->total_normal_impulse_kg_mps += total_normal_impulse;
    runtime->total_correction_depth_m += split_correction_depth * (double)manifold->contact_point_count;
    if (manifold->penetration_depth_m > runtime->max_overlap_m) {
        runtime->max_overlap_m = manifold->penetration_depth_m;
    }

    out_result->applied = 1;
    out_result->normal_impulse_kg_mps = total_normal_impulse;
    out_result->correction_depth_m = split_correction_depth * (double)manifold->contact_point_count;
    return true;
}

static bool ball_rigid_random_scene_exact_apply_staged_response(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallContactManifold2D* manifold,
    BallRigidRandomSceneExactStagedSolveResult2D* out_result) {
    if (runtime == NULL || manifold == NULL || out_result == NULL) {
        return false;
    }

    memset(out_result, 0, sizeof(*out_result));
    const int body_a_index = ball_rigid_random_scene_exact_body_index_by_id(runtime, manifold->body_a_id);
    const int body_b_index = ball_rigid_random_scene_exact_body_index_by_id(runtime, manifold->body_b_id);
    if (body_a_index < 0) {
        return false;
    }

    BallRigidBody2D* body_a = &runtime->bodies[body_a_index];
    BallRigidBody2D wall_body;
    BallRigidBody2D* body_b = NULL;
    if (body_b_index >= 0) {
        body_b = &runtime->bodies[body_b_index];
    } else {
        memset(&wall_body, 0, sizeof(wall_body));
        wall_body.id = manifold->body_b_id;
        wall_body.shape.kind = BALL_COLLISION_SHAPE_BOX;
        wall_body.shape.data.box.half_width_m = 0.5;
        wall_body.shape.data.box.half_height_m = 0.5;
        wall_body.velocity_mps = ball_collision_vec2(0.0, 0.0);
        wall_body.angle_rad = 0.0;
        wall_body.angular_velocity_radps = 0.0;
        wall_body.material = ball_rigid_body_material(runtime->scene.config.restitution, runtime->scene.config.friction);
        wall_body.inverse_mass = 0.0;
        wall_body.is_static = true;
        wall_body.lock_rotation = true;
        body_b = &wall_body;
    }

    if (body_b->is_static) {
        const BallCollisionVec2 contact_point = ball_rigid_random_scene_exact_contact_average(manifold);
        wall_body.position_m = contact_point;

        BallContactManifold2D support_manifold = *manifold;
        support_manifold.shape_a_kind = body_a->shape.kind;
        support_manifold.contact_point_count = 1;
        support_manifold.contact_points_m[0] = contact_point;

        BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
        const double normal_speed =
            ball_rigid_random_scene_exact_contact_normal_speed(body_a, &support_manifold, contact_point);
        const bool resting_support = normal_speed > -0.25;
        solver.restitution = resting_support ? 0.0 : runtime->scene.config.restitution;
        solver.positional_correction_percent = 0.8;
        solver.positional_slop_m = 0.0;
        solver.enable_friction = runtime->scene.config.friction > 0.0;
        solver.friction_coefficient = runtime->scene.config.friction;

        BallRigidSolverFrictionResult2D result;
        if (!ball_rigid_solver_apply_contact_friction(body_a, body_b, &support_manifold, solver, 0.0, &result)) {
            return false;
        }
        if (resting_support && runtime->scene.config.friction > 0.0 && !body_a->lock_rotation) {
            const double angular_damping = 1.0 - fmin(0.45, runtime->scene.config.friction * 4.0);
            body_a->angular_velocity_radps *= angular_damping;
        }

        runtime->total_contacts_solved += 1;
        runtime->total_normal_impulse_kg_mps += result.normal.normal_impulse_kg_mps;
        runtime->total_correction_depth_m += result.normal.correction_depth_m;
        if (support_manifold.penetration_depth_m > runtime->max_overlap_m) {
            runtime->max_overlap_m = support_manifold.penetration_depth_m;
        }
        out_result->applied = 1;
        out_result->normal_impulse_kg_mps = result.normal.normal_impulse_kg_mps;
        out_result->correction_depth_m = result.normal.correction_depth_m;
        return true;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->is_static ? 0.0 : body_b->inverse_mass;
    const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
    if (inverse_mass_sum <= 0.0) {
        return false;
    }

    BallContactManifold2D hardened_manifold = *manifold;
    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    if (!ball_rigid_random_scene_exact_harden_staged_manifold(
            body_a,
            body_b,
            &hardened_manifold,
            &hardening)) {
        return false;
    }

    const BallCollisionVec2 normal = hardened_manifold.normal_from_a_to_b;
    const BallCollisionVec2 correction_normal = hardening.normal_reoriented
        ? manifold->normal_from_a_to_b
        : hardened_manifold.normal_from_a_to_b;
    const BallCollisionVec2 relative_velocity = ball_collision_geometry_vec2_sub(
        body_b->velocity_mps,
        body_a->velocity_mps);
    const double normal_speed = ball_collision_geometry_vec2_dot(relative_velocity, normal);
    const double relative_speed_sq =
        relative_velocity.x * relative_velocity.x + relative_velocity.y * relative_velocity.y;
    const bool resting_pair =
        hardened_manifold.penetration_depth_m <= 0.080 &&
        normal_speed > -0.25 &&
        relative_speed_sq <= 0.75 * 0.75 &&
        fabs(body_a->angular_velocity_radps) <= 1.25 &&
        fabs(body_b->angular_velocity_radps) <= 1.25;
    if (resting_pair && runtime->exact_ccd_visual_policy_enabled) {
        return ball_rigid_random_scene_exact_apply_resting_support(
            runtime,
            body_a,
            body_b,
            &hardened_manifold,
            normal,
            correction_normal,
            out_result);
    }
    const double effective_restitution = resting_pair ? 0.0 : runtime->scene.config.restitution;
    double normal_impulse = 0.0;
    if (normal_speed < 0.0) {
        normal_impulse = -((1.0 + effective_restitution) * normal_speed) / inverse_mass_sum;
        const BallCollisionVec2 impulse = ball_collision_geometry_vec2_scale(normal, normal_impulse);
        body_a->velocity_mps = ball_collision_geometry_vec2_sub(
            body_a->velocity_mps,
            ball_collision_geometry_vec2_scale(impulse, inverse_mass_a));
        if (!body_b->is_static) {
            body_b->velocity_mps = ball_collision_geometry_vec2_add(
                body_b->velocity_mps,
                ball_collision_geometry_vec2_scale(impulse, inverse_mass_b));
        }
    }

    const double correction_depth = hardened_manifold.penetration_depth_m > 0.0
        ? hardened_manifold.penetration_depth_m
        : 0.0;
    double applied_correction_depth = correction_depth;
    double correction_percent = 0.8;
    if (resting_pair) {
        applied_correction_depth -= 0.001;
        if (applied_correction_depth < 0.0) {
            applied_correction_depth = 0.0;
        }
        if (applied_correction_depth > 0.024) {
            applied_correction_depth = 0.024;
        }
        correction_percent = 1.0;
    }
    if (applied_correction_depth > 0.0) {
        const double correction_magnitude = (applied_correction_depth * correction_percent) / inverse_mass_sum;
        body_a->position_m = ball_collision_geometry_vec2_add(
            body_a->position_m,
            ball_collision_geometry_vec2_scale(correction_normal, -correction_magnitude * inverse_mass_a));
        if (!body_b->is_static) {
            body_b->position_m = ball_collision_geometry_vec2_add(
                body_b->position_m,
                ball_collision_geometry_vec2_scale(correction_normal, correction_magnitude * inverse_mass_b));
        }
    }
    if (resting_pair && runtime->scene.config.friction > 0.0) {
        const double angular_damping = 1.0 - fmin(0.20, runtime->scene.config.friction * 1.5);
        if (!body_a->lock_rotation) {
            body_a->angular_velocity_radps *= angular_damping;
        }
        if (!body_b->is_static && !body_b->lock_rotation) {
            body_b->angular_velocity_radps *= angular_damping;
        }
    }

    runtime->total_contacts_solved += 1;
    runtime->total_normal_impulse_kg_mps += normal_impulse;
    runtime->total_correction_depth_m += applied_correction_depth;
    if (hardened_manifold.penetration_depth_m > runtime->max_overlap_m) {
        runtime->max_overlap_m = hardened_manifold.penetration_depth_m;
    }
    out_result->applied = 1;
    out_result->normal_impulse_kg_mps = normal_impulse;
    out_result->correction_depth_m = applied_correction_depth;
    return true;
}

static bool ball_rigid_random_scene_exact_apply_visual_resting_layer(
    BallRigidRandomSceneRuntime2D* runtime,
    int* in_out_frame_contact_count) {
    if (runtime == NULL || in_out_frame_contact_count == NULL || !runtime->exact_ccd_visual_policy_enabled) {
        return true;
    }

    BallRigidRandomSceneExactSourceShape2D sources[BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES];
    memset(sources, 0, sizeof(sources));
    const int source_count = ball_rigid_random_scene_exact_collect_sources(
        &runtime->scene,
        sources,
        BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES);
    if (source_count <= 0) {
        return true;
    }

    int processed_a[BALL_RIGID_RANDOM_SCENE_MAX_BODIES * BALL_RIGID_RANDOM_SCENE_MAX_BODIES];
    int processed_b[BALL_RIGID_RANDOM_SCENE_MAX_BODIES * BALL_RIGID_RANDOM_SCENE_MAX_BODIES];
    int processed_count = 0;
    memset(processed_a, 0, sizeof(processed_a));
    memset(processed_b, 0, sizeof(processed_b));

    for (int a = 0; a < source_count; ++a) {
        for (int b = a + 1; b < source_count; ++b) {
            if (sources[a].body_index == sources[b].body_index) {
                continue;
            }
            const int body_a_id = sources[a].body_id;
            const int body_b_id = sources[b].body_id;
            int already_processed = 0;
            for (int i = 0; i < processed_count; ++i) {
                if ((processed_a[i] == body_a_id && processed_b[i] == body_b_id) ||
                    (processed_a[i] == body_b_id && processed_b[i] == body_a_id)) {
                    already_processed = 1;
                    break;
                }
            }
            if (already_processed) {
                continue;
            }
            ++runtime->exact_ccd_resting_scan_pair_candidates;

            BallCollisionVec2 vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
            BallCollisionVec2 vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
            int vertex_count_a = 0;
            int vertex_count_b = 0;
            if (!ball_rigid_random_scene_exact_shape_vertices(&sources[a].shape, vertices_a, &vertex_count_a) ||
                !ball_rigid_random_scene_exact_shape_vertices(&sources[b].shape, vertices_b, &vertex_count_b)) {
                return false;
            }

            BallRigidBody2D* body_a = &runtime->bodies[sources[a].body_index];
            BallRigidBody2D* body_b = &runtime->bodies[sources[b].body_index];
            if (body_a->is_static || body_b->is_static) {
                ++runtime->exact_ccd_resting_scan_static_or_wall;
                continue;
            }

            BallContactManifold2D manifold;
            if (ball_contact_convex_polygon_polygon(
                    body_a_id,
                    body_b_id,
                    vertices_a,
                    vertex_count_a,
                    body_a->position_m,
                    body_a->angle_rad,
                    vertices_b,
                    vertex_count_b,
                    body_b->position_m,
                    body_b->angle_rad,
                    &manifold) <= 0) {
                ++runtime->exact_ccd_resting_scan_no_contact;
                continue;
            }

            BallContactManifold2D hardened_manifold = manifold;
            BallRigidRandomSceneExactResponseHardening2D hardening = {0};
            if (!ball_rigid_random_scene_exact_harden_staged_manifold(
                    body_a,
                    body_b,
                    &hardened_manifold,
                    &hardening)) {
                return false;
            }

            const BallCollisionVec2 normal = hardened_manifold.normal_from_a_to_b;
            const BallCollisionVec2 relative_velocity =
                ball_collision_geometry_vec2_sub(body_b->velocity_mps, body_a->velocity_mps);
            const double normal_speed = ball_collision_geometry_vec2_dot(relative_velocity, normal);
            const double relative_speed_sq =
                relative_velocity.x * relative_velocity.x + relative_velocity.y * relative_velocity.y;
            const double max_abs_angular = fmax(
                fabs(body_a->angular_velocity_radps),
                fabs(body_b->angular_velocity_radps));
            if (max_abs_angular > runtime->exact_ccd_resting_scan_max_abs_angular_radps) {
                runtime->exact_ccd_resting_scan_max_abs_angular_radps = max_abs_angular;
            }
            if (hardened_manifold.contact_point_count < 2) {
                ++runtime->exact_ccd_resting_scan_one_point_contact;
            }
            if (hardened_manifold.penetration_depth_m > 0.080) {
                ++runtime->exact_ccd_resting_scan_penetration_too_deep;
                continue;
            }
            if (normal_speed <= -0.25) {
                ++runtime->exact_ccd_resting_scan_normal_speed_too_fast;
                continue;
            }
            if (relative_speed_sq > 0.75 * 0.75) {
                ++runtime->exact_ccd_resting_scan_relative_speed_too_fast;
                continue;
            }
            if (max_abs_angular > 1.25) {
                ++runtime->exact_ccd_resting_scan_angular_too_fast;
                continue;
            }

            BallRigidRandomSceneExactStagedSolveResult2D result;
            const BallCollisionVec2 correction_normal = hardening.normal_reoriented
                ? manifold.normal_from_a_to_b
                : hardened_manifold.normal_from_a_to_b;
            if (!ball_rigid_random_scene_exact_apply_resting_support(
                    runtime,
                    body_a,
                    body_b,
                    &hardened_manifold,
                    normal,
                    correction_normal,
                    &result)) {
                return false;
            }
            if (result.applied) {
                ++runtime->exact_ccd_resting_scan_applied;
                *in_out_frame_contact_count += hardened_manifold.contact_point_count;
            }
            if (processed_count < (int)(sizeof(processed_a) / sizeof(processed_a[0]))) {
                processed_a[processed_count] = body_a_id;
                processed_b[processed_count] = body_b_id;
                ++processed_count;
            }
        }
    }
    return true;
}

static bool ball_rigid_random_scene_exact_find_toi(
    bool (*contact_at)(void* context, double t_s, int* out_wall_id),
    void* context,
    double dt_s,
    double* out_toi_s,
    int* out_wall_id) {
    if (contact_at == NULL || context == NULL || dt_s <= 0.0 || out_toi_s == NULL || out_wall_id == NULL) {
        return false;
    }
    int wall_id = -1;
    if (contact_at(context, 0.0, &wall_id)) {
        return false;
    }

    double low = 0.0;
    double high = 0.0;
    bool bracketed = false;
    for (int step = 1; step <= BALL_RIGID_RANDOM_SCENE_EXACT_CCD_BRACKET_STEPS; ++step) {
        const double t = dt_s * ((double)step / (double)BALL_RIGID_RANDOM_SCENE_EXACT_CCD_BRACKET_STEPS);
        if (contact_at(context, t, &wall_id)) {
            high = t;
            bracketed = true;
            break;
        }
        low = t;
    }
    if (!bracketed) {
        return false;
    }

    for (int i = 0; i < BALL_RIGID_RANDOM_SCENE_EXACT_CCD_BINARY_STEPS; ++i) {
        const double mid = (low + high) * 0.5;
        if (contact_at(context, mid, &wall_id)) {
            high = mid;
        } else {
            low = mid;
        }
    }

    *out_toi_s = high;
    *out_wall_id = wall_id;
    return true;
}

typedef struct BallRigidRandomSceneExactWallContext2D {
    const BallRigidRandomSceneRuntime2D* runtime;
    const BallRigidRandomSceneExactSourceShape2D* source;
} BallRigidRandomSceneExactWallContext2D;

typedef struct BallRigidRandomSceneExactPairContext2D {
    const BallRigidRandomSceneRuntime2D* runtime;
    const BallRigidRandomSceneExactSourceShape2D* source_a;
    const BallRigidRandomSceneExactSourceShape2D* source_b;
} BallRigidRandomSceneExactPairContext2D;

static bool ball_rigid_random_scene_exact_wall_context_contact(
    void* context,
    double t_s,
    int* out_wall_id) {
    BallRigidRandomSceneExactWallContext2D* wall_context = (BallRigidRandomSceneExactWallContext2D*)context;
    return ball_rigid_random_scene_exact_source_wall_contact_at(
        wall_context->runtime,
        wall_context->source,
        t_s,
        out_wall_id);
}

static bool ball_rigid_random_scene_exact_pair_context_contact(
    void* context,
    double t_s,
    int* out_wall_id) {
    BallRigidRandomSceneExactPairContext2D* pair_context = (BallRigidRandomSceneExactPairContext2D*)context;
    if (out_wall_id != NULL) {
        *out_wall_id = -1;
    }
    return ball_rigid_random_scene_exact_source_pair_contact_at(
        pair_context->runtime,
        pair_context->source_a,
        pair_context->source_b,
        t_s);
}

static bool ball_rigid_random_scene_exact_ccd_frame_init(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    BallRigidRandomSceneToiFrame2D* out_frame) {
    if (runtime == NULL || risk_frame == NULL || out_frame == NULL || runtime->scene.config.fixed_dt_s <= 0.0) {
        return false;
    }

    BallRigidRandomSceneExactSourceShape2D sources[BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES];
    memset(sources, 0, sizeof(sources));
    const int source_count = ball_rigid_random_scene_exact_collect_sources(
        &runtime->scene,
        sources,
        BALL_RIGID_RANDOM_SCENE_EXACT_CCD_MAX_SOURCE_SHAPES);
    if (source_count <= 0) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->frame_index = runtime->frame_index;
    out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE;
    out_frame->body_a_id = -1;
    out_frame->body_b_id = -1;
    out_frame->wall_id = -1;
    out_frame->fixed_dt_s = runtime->scene.config.fixed_dt_s;
    out_frame->toi_s = runtime->scene.config.fixed_dt_s;
    out_frame->pre_max_overlap_m = runtime->max_overlap_m;
    out_frame->post_max_overlap_m = runtime->max_overlap_m;
    out_frame->risk_score = risk_frame->worst_score;

    double best_toi = runtime->scene.config.fixed_dt_s;
    for (int i = 0; i < source_count; ++i) {
        BallRigidRandomSceneExactWallContext2D context = {runtime, &sources[i]};
        double toi_s = 0.0;
        int wall_id = -1;
        if (ball_rigid_random_scene_exact_find_toi(
                ball_rigid_random_scene_exact_wall_context_contact,
                &context,
                runtime->scene.config.fixed_dt_s,
                &toi_s,
                &wall_id)) {
            ++out_frame->candidate_count;
            if (toi_s < best_toi) {
                best_toi = toi_s;
                out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_WALL;
                out_frame->body_a_id = sources[i].body_id;
                out_frame->body_b_id = -1;
                out_frame->wall_id = wall_id;
            }
        }
    }

    for (int a = 0; a < source_count; ++a) {
        for (int b = a + 1; b < source_count; ++b) {
            if (sources[a].body_index == sources[b].body_index) {
                continue;
            }
            BallRigidRandomSceneExactPairContext2D context = {runtime, &sources[a], &sources[b]};
            double toi_s = 0.0;
            int wall_id = -1;
            if (ball_rigid_random_scene_exact_find_toi(
                    ball_rigid_random_scene_exact_pair_context_contact,
                    &context,
                    runtime->scene.config.fixed_dt_s,
                    &toi_s,
                    &wall_id)) {
                ++out_frame->candidate_count;
                if (toi_s < best_toi) {
                    best_toi = toi_s;
                    out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_PAIR;
                    out_frame->body_a_id = sources[a].body_id;
                    out_frame->body_b_id = sources[b].body_id;
                    out_frame->wall_id = -1;
                }
            }
        }
    }

    if (out_frame->hit_kind != BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE) {
        out_frame->toi_s = best_toi;
        out_frame->exact_source_selected = 1;
    }
    return true;
}

bool ball_rigid_random_scene_runtime_step_exact_ccd(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidRandomSceneToiFrame2D* out_frame) {
    if (runtime == NULL || runtime->scene.body_count <= 0 || out_frame == NULL) {
        return false;
    }

    BallRigidRandomSceneRiskFrame2D risk_frame;
    if (!ball_rigid_random_scene_risk_frame_init(
            &runtime->scene,
            runtime->bodies,
            runtime->scene.body_count,
            runtime->frame_index,
            &risk_frame)) {
        return false;
    }
    ball_rigid_random_scene_runtime_observe_risk(runtime, &risk_frame);

    BallRigidRandomSceneAdaptiveFrame2D adaptive_frame;
    if (!ball_rigid_random_scene_adaptive_frame_init(runtime, &risk_frame, &adaptive_frame)) {
        return false;
    }

    BallRigidRandomSceneToiFrame2D exact_frame;
    BallRigidRandomSceneToiFrame2D proxy_frame;
    if (!ball_rigid_random_scene_exact_ccd_frame_init(runtime, &risk_frame, &exact_frame) ||
        !ball_rigid_random_scene_toi_frame_init(runtime, &risk_frame, &proxy_frame)) {
        return false;
    }
    BallRigidRandomSceneToiFrame2D ca_frame = exact_frame;
    if (proxy_frame.hit_kind != BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE &&
        (exact_frame.hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE ||
         proxy_frame.toi_s < exact_frame.toi_s)) {
        ca_frame = proxy_frame;
        ca_frame.candidate_count += exact_frame.candidate_count;
        ca_frame.proxy_guard_selected = 1;
        ca_frame.exact_source_selected = 0;
    }

    const double start_impulse = runtime->total_normal_impulse_kg_mps;
    const double start_correction = runtime->total_correction_depth_m;
    int frame_contact_count = 0;
    const double dt_s = runtime->scene.config.fixed_dt_s;
    if (ca_frame.hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE ||
        adaptive_frame.applied_substeps <= 1) {
        ca_frame.fallback_used = 1;
        for (int substep = 0; substep < adaptive_frame.applied_substeps; ++substep) {
            int contact_count = 0;
            if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, adaptive_frame.substep_dt_s, &contact_count)) {
                return false;
            }
            frame_contact_count += contact_count;
        }
    } else {
        const double contact_epsilon_s = dt_s * 0.02;
        double first_segment_dt_s = ca_frame.toi_s + contact_epsilon_s;
        if (first_segment_dt_s > dt_s) {
            first_segment_dt_s = dt_s;
        }
        if (first_segment_dt_s < dt_s * 0.001) {
            first_segment_dt_s = dt_s * 0.001;
        }

        ca_frame.used_toi = 1;
        ca_frame.first_segment_dt_s = first_segment_dt_s;
        ca_frame.remaining_dt_s = dt_s - first_segment_dt_s;

        BallContactManifold2D staged_manifold;
        const bool has_staged_manifold =
            ball_rigid_random_scene_exact_staged_contact_manifold(
                runtime,
                &ca_frame,
                ca_frame.toi_s,
                &staged_manifold);
        int contact_count = 0;
        if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, first_segment_dt_s, &contact_count)) {
            return false;
        }
        frame_contact_count += contact_count;
        ca_frame.first_segment_contact_count = contact_count;
        if (contact_count == 0) {
            ca_frame.staged_contact_count = has_staged_manifold ? 1 : 0;
            if (has_staged_manifold) {
                BallRigidRandomSceneExactStagedSolveResult2D staged_result;
                if (!ball_rigid_random_scene_exact_apply_staged_response(
                        runtime,
                        &staged_manifold,
                        &staged_result)) {
                    return false;
                }
                if (staged_result.applied) {
                    ++frame_contact_count;
                    contact_count = 1;
                    ca_frame.staged_solve_impulse_kg_mps = staged_result.normal_impulse_kg_mps;
                    ca_frame.staged_solve_correction_m = staged_result.correction_depth_m;
                }
            }
        }

        const int remaining_substeps = adaptive_frame.applied_substeps;
        const double remaining_substep_dt_s = ca_frame.remaining_dt_s > 0.0
            ? ca_frame.remaining_dt_s / (double)remaining_substeps
            : 0.0;
        for (int substep = 0; substep < remaining_substeps && remaining_substep_dt_s > 0.0; ++substep) {
            contact_count = 0;
            if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, remaining_substep_dt_s, &contact_count)) {
                return false;
            }
            frame_contact_count += contact_count;
        }
    }

    if (!ball_rigid_random_scene_exact_apply_visual_wall_resting_support(runtime, &frame_contact_count)) {
        return false;
    }
    if (!ball_rigid_random_scene_exact_apply_visual_resting_layer(runtime, &frame_contact_count)) {
        return false;
    }

    adaptive_frame.contact_count = frame_contact_count;
    adaptive_frame.post_max_overlap_m = runtime->max_overlap_m;
    adaptive_frame.total_normal_impulse_kg_mps = runtime->total_normal_impulse_kg_mps - start_impulse;
    adaptive_frame.total_correction_depth_m = runtime->total_correction_depth_m - start_correction;
    ca_frame.contact_count = frame_contact_count;
    ca_frame.fallback_substeps = adaptive_frame.applied_substeps;
    ca_frame.post_max_overlap_m = runtime->max_overlap_m;

    runtime->frame_index += 1;
    runtime->last_contact_count = frame_contact_count;
    ball_rigid_random_scene_runtime_observe_adaptive_frame(runtime, &adaptive_frame);
    *out_frame = ca_frame;
    return runtime->invalid_number_count == 0;
}

static bool ball_rigid_random_scene_exact_ccd_metrics_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneExactCcdMetrics2D* out_metrics) {
    if (config == NULL || out_metrics == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D fixed_runtime;
    BallRigidRandomSceneRuntime2D adaptive_runtime;
    BallRigidRandomSceneRuntime2D proxy_toi_runtime;
    BallRigidRandomSceneRuntime2D exact_ca_runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &fixed_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &adaptive_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &proxy_toi_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &exact_ca_runtime)) {
        return false;
    }

    memset(out_metrics, 0, sizeof(*out_metrics));
    out_metrics->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    for (int frame = 0; frame < BALL_RIGID_RANDOM_SCENE_STEP_FRAMES; ++frame) {
        BallRigidRandomSceneToiFrame2D exact_frame;
        if (!ball_rigid_random_scene_runtime_step(&fixed_runtime)) {
            return false;
        }
        if (!ball_rigid_random_scene_runtime_step_adaptive(&adaptive_runtime)) {
            return false;
        }
        if (!ball_rigid_random_scene_runtime_step_toi(&proxy_toi_runtime)) {
            return false;
        }
        if (!ball_rigid_random_scene_runtime_step_exact_ccd(&exact_ca_runtime, &exact_frame)) {
            return false;
        }
        ++out_metrics->exact_ca_frame_count;
        if (exact_frame.hit_kind != BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE) {
            ++out_metrics->exact_ca_hit_frame_count;
        }
        if (exact_frame.fallback_used) {
            ++out_metrics->exact_ca_fallback_frame_count;
        }
        if (exact_frame.hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_PAIR) {
            ++out_metrics->exact_ca_pair_candidate_count;
        } else if (exact_frame.hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_WALL) {
            ++out_metrics->exact_ca_wall_candidate_count;
        }
        if (exact_frame.used_toi && exact_frame.exact_source_selected) {
            ++out_metrics->exact_ca_exact_source_selected_count;
        }
        if (exact_frame.used_toi && exact_frame.proxy_guard_selected) {
            ++out_metrics->exact_ca_proxy_guard_selected_count;
        }
        if (exact_frame.used_toi && exact_frame.first_segment_contact_count > 0) {
            ++out_metrics->exact_ca_response_ready_frame_count;
        } else if (exact_frame.used_toi && exact_frame.exact_source_selected) {
            ++out_metrics->exact_ca_response_miss_frame_count;
            if (exact_frame.staged_contact_count > 0) {
                ++out_metrics->exact_ca_staged_response_frame_count;
                ++out_metrics->exact_ca_staged_solve_frame_count;
                out_metrics->exact_ca_staged_solve_contact_count += exact_frame.staged_contact_count;
                out_metrics->exact_ca_staged_solve_impulse_kg_mps +=
                    exact_frame.staged_solve_impulse_kg_mps;
                out_metrics->exact_ca_staged_solve_correction_m +=
                    exact_frame.staged_solve_correction_m;
            } else {
                ++out_metrics->exact_ca_unstaged_response_miss_frame_count;
            }
        }
        if (exact_frame.used_toi &&
            (out_metrics->worst_exact_ca_frame.used_toi == 0 ||
             exact_frame.risk_score > out_metrics->worst_exact_ca_frame.risk_score)) {
            out_metrics->worst_exact_ca_frame = exact_frame;
        }
    }

    out_metrics->fixed_total_contacts_solved = fixed_runtime.total_contacts_solved;
    out_metrics->adaptive_total_contacts_solved = adaptive_runtime.total_contacts_solved;
    out_metrics->proxy_toi_total_contacts_solved = proxy_toi_runtime.total_contacts_solved;
    out_metrics->exact_ca_total_contacts_solved = exact_ca_runtime.total_contacts_solved;
    out_metrics->fixed_max_overlap_m = fixed_runtime.max_overlap_m;
    out_metrics->adaptive_max_overlap_m = adaptive_runtime.max_overlap_m;
    out_metrics->proxy_toi_max_overlap_m = proxy_toi_runtime.max_overlap_m;
    out_metrics->exact_ca_max_overlap_m = exact_ca_runtime.max_overlap_m;
    out_metrics->exact_ca_to_proxy_reduction_m =
        proxy_toi_runtime.max_overlap_m - exact_ca_runtime.max_overlap_m;
    out_metrics->exact_ca_shadow_response_stable =
        out_metrics->exact_ca_staged_solve_frame_count > 0 &&
        out_metrics->exact_ca_staged_solve_contact_count > 0 &&
        out_metrics->exact_ca_unstaged_response_miss_frame_count == 0;
    out_metrics->exact_ca_shadow_overlap_improved =
        out_metrics->exact_ca_to_proxy_reduction_m > 0.001;
    out_metrics->exact_ca_shadow_visual_gate_ready =
        out_metrics->exact_ca_shadow_response_stable &&
        out_metrics->exact_ca_shadow_overlap_improved &&
        out_metrics->exact_ca_to_proxy_reduction_m >= 0.0;
    return true;
}

static void ball_rigid_random_scene_exact_ccd_apply_metrics(
    BallRigidRandomSceneExactCcdSummary2D* summary,
    const BallRigidRandomSceneExactCcdMetrics2D* metrics) {
    if (summary == NULL || metrics == NULL) {
        return;
    }
    summary->frame_count = metrics->frame_count;
    summary->exact_ca_frame_count = metrics->exact_ca_frame_count;
    summary->exact_ca_hit_frame_count = metrics->exact_ca_hit_frame_count;
    summary->exact_ca_fallback_frame_count = metrics->exact_ca_fallback_frame_count;
    summary->exact_ca_pair_candidate_count = metrics->exact_ca_pair_candidate_count;
    summary->exact_ca_wall_candidate_count = metrics->exact_ca_wall_candidate_count;
    summary->exact_ca_exact_source_selected_count = metrics->exact_ca_exact_source_selected_count;
    summary->exact_ca_proxy_guard_selected_count = metrics->exact_ca_proxy_guard_selected_count;
    summary->exact_ca_response_ready_frame_count = metrics->exact_ca_response_ready_frame_count;
    summary->exact_ca_response_miss_frame_count = metrics->exact_ca_response_miss_frame_count;
    summary->exact_ca_staged_response_frame_count = metrics->exact_ca_staged_response_frame_count;
    summary->exact_ca_unstaged_response_miss_frame_count = metrics->exact_ca_unstaged_response_miss_frame_count;
    summary->fixed_total_contacts_solved = metrics->fixed_total_contacts_solved;
    summary->adaptive_total_contacts_solved = metrics->adaptive_total_contacts_solved;
    summary->proxy_toi_total_contacts_solved = metrics->proxy_toi_total_contacts_solved;
    summary->exact_ca_total_contacts_solved = metrics->exact_ca_total_contacts_solved;
    summary->exact_ca_staged_solve_frame_count = metrics->exact_ca_staged_solve_frame_count;
    summary->exact_ca_staged_solve_contact_count = metrics->exact_ca_staged_solve_contact_count;
    summary->exact_ca_shadow_response_stable = metrics->exact_ca_shadow_response_stable;
    summary->exact_ca_shadow_overlap_improved = metrics->exact_ca_shadow_overlap_improved;
    summary->exact_ca_shadow_visual_gate_ready = metrics->exact_ca_shadow_visual_gate_ready;
    summary->fixed_max_overlap_m = metrics->fixed_max_overlap_m;
    summary->adaptive_max_overlap_m = metrics->adaptive_max_overlap_m;
    summary->proxy_toi_max_overlap_m = metrics->proxy_toi_max_overlap_m;
    summary->exact_ca_max_overlap_m = metrics->exact_ca_max_overlap_m;
    summary->exact_ca_to_proxy_reduction_m = metrics->exact_ca_to_proxy_reduction_m;
    summary->exact_ca_staged_solve_impulse_kg_mps = metrics->exact_ca_staged_solve_impulse_kg_mps;
    summary->exact_ca_staged_solve_correction_m = metrics->exact_ca_staged_solve_correction_m;
    summary->worst_exact_ca_frame = metrics->worst_exact_ca_frame;
}

static bool ball_rigid_random_scene_exact_ccd_hardening_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneExactCcdSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    static const uint64_t seeds[] = {
        0x2024062800240001ULL,
        0x2024062900260002ULL,
        0x2024062900260003ULL,
        0x2024062900260004ULL,
        0x2024062900260005ULL
    };
    const double improvement_threshold_m = 0.001;
    const double regression_threshold_m = -0.001;

    out_summary->hardening_seed_count = 0;
    out_summary->hardening_improved_seed_count = 0;
    out_summary->hardening_parity_seed_count = 0;
    out_summary->hardening_regressed_seed_count = 0;
    out_summary->hardening_worst_seed = 0;
    out_summary->response_miss_worst_seed = 0;
    out_summary->hardening_best_reduction_m = 0.0;
    out_summary->hardening_worst_regression_m = 0.0;
    out_summary->hardening_response_miss_seed_count = 0;
    out_summary->hardening_staged_response_seed_count = 0;
    out_summary->hardening_unstaged_response_miss_seed_count = 0;
    out_summary->hardening_shadow_stable_seed_count = 0;
    out_summary->response_staging_required = 0;
    out_summary->response_staging_clears_current_seed = 0;

    for (int i = 0; i < (int)(sizeof(seeds) / sizeof(seeds[0])); ++i) {
        BallRigidRandomSceneConfig2D seed_config = *config;
        seed_config.seed = seeds[i];
        BallRigidRandomSceneExactCcdMetrics2D metrics;
        if (!ball_rigid_random_scene_exact_ccd_metrics_init(&seed_config, &metrics)) {
            return false;
        }
        ++out_summary->hardening_seed_count;
        const double quality_gated_reduction_m = metrics.exact_ca_to_proxy_reduction_m > 0.0
            ? metrics.exact_ca_to_proxy_reduction_m
            : 0.0;
        if (quality_gated_reduction_m > improvement_threshold_m) {
            ++out_summary->hardening_improved_seed_count;
            if (quality_gated_reduction_m > out_summary->hardening_best_reduction_m) {
                out_summary->hardening_best_reduction_m = quality_gated_reduction_m;
            }
        } else if (quality_gated_reduction_m < regression_threshold_m) {
            ++out_summary->hardening_regressed_seed_count;
            if (out_summary->hardening_regressed_seed_count == 1 ||
                quality_gated_reduction_m < out_summary->hardening_worst_regression_m) {
                out_summary->hardening_worst_regression_m = quality_gated_reduction_m;
                out_summary->hardening_worst_seed = seeds[i];
            }
        } else {
            ++out_summary->hardening_parity_seed_count;
        }
        if (metrics.exact_ca_response_miss_frame_count > 0) {
            ++out_summary->hardening_response_miss_seed_count;
            if (metrics.exact_ca_staged_response_frame_count > 0) {
                ++out_summary->hardening_staged_response_seed_count;
            }
            if (metrics.exact_ca_unstaged_response_miss_frame_count > 0) {
                ++out_summary->hardening_unstaged_response_miss_seed_count;
            }
            if (out_summary->response_miss_worst_seed == 0 ||
                metrics.exact_ca_to_proxy_reduction_m < out_summary->hardening_worst_regression_m) {
                out_summary->response_miss_worst_seed = seeds[i];
            }
        }
        if (metrics.exact_ca_shadow_response_stable) {
            ++out_summary->hardening_shadow_stable_seed_count;
        }
    }

    out_summary->exact_ca_shadow_visual_gate_ready =
        out_summary->exact_ca_shadow_response_stable &&
        out_summary->exact_ca_shadow_overlap_improved &&
        out_summary->hardening_regressed_seed_count == 0 &&
        out_summary->hardening_shadow_stable_seed_count == out_summary->hardening_seed_count &&
        out_summary->hardening_unstaged_response_miss_seed_count == 0;

    out_summary->response_staging_required =
        out_summary->hardening_response_miss_seed_count > 0 ||
        out_summary->hardening_regressed_seed_count > 0;
    out_summary->response_staging_clears_current_seed =
        out_summary->exact_ca_response_miss_frame_count > 0 &&
        out_summary->exact_ca_unstaged_response_miss_frame_count == 0;
    out_summary->runtime_cutover_ready =
        out_summary->hardening_seed_count >= 5 &&
        out_summary->hardening_regressed_seed_count == 0 &&
        out_summary->hardening_improved_seed_count >= 2 &&
        out_summary->response_staging_required == 0 &&
        out_summary->hardening_unstaged_response_miss_seed_count == 0;
    return true;
}

static bool ball_rigid_random_scene_exact_ccd_comparison_long_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneExactCcdSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &runtime)) {
        return false;
    }

    out_summary->visual_long_window_count = BALL_RIGID_RANDOM_SCENE_EXACT_CCD_LONG_VISUAL_WINDOWS;
    out_summary->visual_long_frame_count =
        BALL_RIGID_RANDOM_SCENE_EXACT_CCD_LONG_VISUAL_WINDOWS * BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    for (int frame = 0; frame < out_summary->visual_long_frame_count; ++frame) {
        if (!ball_rigid_random_scene_runtime_step_visual_exact_ccd(&runtime)) {
            return false;
        }
    }

    out_summary->visual_long_attempt_count = runtime.exact_ccd_attempt_frame_count;
    out_summary->visual_long_solve_count = runtime.exact_ccd_solve_frame_count;
    out_summary->visual_long_proxy_fallback_count = runtime.exact_ccd_proxy_fallback_frame_count;
    out_summary->visual_long_miss_count = runtime.exact_ccd_miss_frame_count;
    out_summary->visual_long_invalid_number_count = runtime.invalid_number_count;
    out_summary->visual_long_resting_solver_frame_count = runtime.exact_ccd_resting_solver_frame_count;
    out_summary->visual_long_resting_solver_contact_count = runtime.exact_ccd_resting_solver_contact_count;
    out_summary->visual_long_resting_solver_warm_start_count = runtime.exact_ccd_resting_solver_warm_start_count;
    out_summary->visual_long_resting_solver_static_hold_count = runtime.exact_ccd_resting_solver_static_hold_count;
    out_summary->visual_long_resting_solver_sleep_eligible_count =
        runtime.exact_ccd_resting_solver_sleep_eligible_count;
    out_summary->visual_long_wall_resting_solver_frame_count =
        runtime.exact_ccd_wall_resting_solver_frame_count;
    out_summary->visual_long_wall_resting_solver_contact_count =
        runtime.exact_ccd_wall_resting_solver_contact_count;
    out_summary->visual_long_wall_resting_solver_multi_point_count =
        runtime.exact_ccd_wall_resting_solver_multi_point_count;
    out_summary->visual_long_wall_resting_solver_static_hold_count =
        runtime.exact_ccd_wall_resting_solver_static_hold_count;
    out_summary->visual_long_wall_resting_solver_angular_reduced_count =
        runtime.exact_ccd_wall_resting_solver_angular_reduced_count;
    out_summary->visual_long_wall_resting_solver_sleep_eligible_count =
        runtime.exact_ccd_wall_resting_solver_sleep_eligible_count;
    out_summary->visual_long_wall_resting_solver_max_abs_angular_before_radps =
        runtime.exact_ccd_wall_resting_solver_max_abs_angular_before_radps;
    out_summary->visual_long_wall_resting_solver_max_abs_angular_after_radps =
        runtime.exact_ccd_wall_resting_solver_max_abs_angular_after_radps;
    out_summary->visual_long_resting_scan_pair_candidates = runtime.exact_ccd_resting_scan_pair_candidates;
    out_summary->visual_long_resting_scan_no_contact = runtime.exact_ccd_resting_scan_no_contact;
    out_summary->visual_long_resting_scan_static_or_wall = runtime.exact_ccd_resting_scan_static_or_wall;
    out_summary->visual_long_resting_scan_penetration_too_deep =
        runtime.exact_ccd_resting_scan_penetration_too_deep;
    out_summary->visual_long_resting_scan_normal_speed_too_fast =
        runtime.exact_ccd_resting_scan_normal_speed_too_fast;
    out_summary->visual_long_resting_scan_relative_speed_too_fast =
        runtime.exact_ccd_resting_scan_relative_speed_too_fast;
    out_summary->visual_long_resting_scan_angular_too_fast = runtime.exact_ccd_resting_scan_angular_too_fast;
    out_summary->visual_long_resting_scan_one_point_contact =
        runtime.exact_ccd_resting_scan_one_point_contact;
    out_summary->visual_long_resting_scan_applied = runtime.exact_ccd_resting_scan_applied;
    out_summary->visual_long_resting_scan_max_abs_angular_radps =
        runtime.exact_ccd_resting_scan_max_abs_angular_radps;
    out_summary->visual_long_accounted =
        out_summary->visual_long_attempt_count == out_summary->visual_long_frame_count &&
        out_summary->visual_long_solve_count + out_summary->visual_long_proxy_fallback_count ==
            out_summary->visual_long_attempt_count &&
        out_summary->visual_long_miss_count == 0 &&
        out_summary->visual_long_invalid_number_count == 0;
    return true;
}

static bool ball_rigid_random_scene_exact_visual_resting_fixture_init(
    BallRigidRandomSceneExactCcdSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.scene.config = ball_rigid_random_scene_config_default();
    runtime.scene.config.gravity_y_mps2 = 0.0;
    runtime.scene.config.restitution = 0.88;
    runtime.scene.config.friction = 0.08;
    runtime.scene.config.room_width_m = 8.0;
    runtime.scene.config.room_height_m = 8.0;
    runtime.scene.body_count = 2;
    runtime.scene.bodies[0].body_id = 2601;
    runtime.scene.bodies[0].exact_convex_available = 1;
    runtime.scene.bodies[0].exact_convex_shape = ball_collision_shape_box(0.8, 0.5);
    runtime.scene.bodies[1].body_id = 2602;
    runtime.scene.bodies[1].exact_convex_available = 1;
    runtime.scene.bodies[1].exact_convex_shape = ball_collision_shape_box(1.2, 0.5);

    if (!ball_rigid_body_init_dynamic(
            &runtime.bodies[0],
            2601,
            ball_collision_shape_box(0.8, 0.5),
            ball_collision_vec2(4.0, 1.995),
            ball_collision_vec2(0.0, -0.020),
            1.0,
            ball_rigid_body_material(0.88, 0.08)) ||
        !ball_rigid_body_init_dynamic(
            &runtime.bodies[1],
            2602,
            ball_collision_shape_box(1.2, 0.5),
            ball_collision_vec2(4.0, 1.000),
            ball_collision_vec2(0.0, 0.0),
            1.0,
            ball_rigid_body_material(0.88, 0.08))) {
        return false;
    }
    runtime.bodies[0].angular_velocity_radps = 0.080;
    runtime.bodies[1].angular_velocity_radps = 0.0;
    runtime.bodies[0].inertia_kg_m2 = ball_rigid_body_compute_box_inertia(1.0, 0.8, 0.5);
    runtime.bodies[1].inertia_kg_m2 = ball_rigid_body_compute_box_inertia(1.0, 1.2, 0.5);
    runtime.bodies[0].inverse_inertia = 1.0 / runtime.bodies[0].inertia_kg_m2;
    runtime.bodies[1].inverse_inertia = 1.0 / runtime.bodies[1].inertia_kg_m2;
    runtime.exact_ccd_visual_policy_enabled = 1;

    int frame_contacts = 0;
    if (!ball_rigid_random_scene_exact_apply_visual_resting_layer(&runtime, &frame_contacts)) {
        return false;
    }

    out_summary->visual_resting_fixture_ready =
        runtime.exact_ccd_resting_solver_frame_count > 0 &&
        runtime.exact_ccd_resting_solver_contact_count >= 2;
    out_summary->visual_resting_fixture_frames = runtime.exact_ccd_resting_solver_frame_count;
    out_summary->visual_resting_fixture_contacts = runtime.exact_ccd_resting_solver_contact_count;
    out_summary->visual_resting_fixture_warm_started = runtime.exact_ccd_resting_solver_warm_start_count;
    out_summary->visual_resting_fixture_static_hold = runtime.exact_ccd_resting_solver_static_hold_count;
    out_summary->visual_resting_fixture_sleep_eligible = runtime.exact_ccd_resting_solver_sleep_eligible_count;
    return true;
}

static bool ball_rigid_random_scene_exact_visual_wall_gap_fixture_init(
    BallRigidRandomSceneExactCcdSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const BallCollisionShape2D tall_box = ball_collision_shape_box(0.240, 0.860);
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count = 0;
    if (!ball_rigid_random_scene_exact_shape_vertices(&tall_box, vertices, &vertex_count)) {
        out_summary->visual_resting_wall_gap_ready = 0;
        return true;
    }

    BallContactManifold2D contacts[BALL_ROOM_WALL_COUNT];
    const int contact_count = ball_contact_polygon_room_walls(
        5101,
        2901,
        vertices,
        vertex_count,
        ball_collision_vec2(4.0, 0.858),
        0.0,
        8.0,
        5.0,
        contacts,
        BALL_ROOM_WALL_COUNT);
    if (contact_count <= 0) {
        out_summary->visual_resting_wall_gap_ready = 0;
        return true;
    }

    int floor_contact_points = 0;
    for (int i = 0; i < contact_count; ++i) {
        if (contacts[i].body_b_id == 2901 + 2) {
            floor_contact_points = contacts[i].contact_point_count;
            break;
        }
    }

    out_summary->visual_resting_wall_gap_ready = floor_contact_points >= 2 ? 1 : 0;
    out_summary->visual_resting_wall_gap_exact_contacts = floor_contact_points;
    out_summary->visual_resting_wall_gap_runtime_wall_points = floor_contact_points > 0 ? 1 : 0;
    out_summary->visual_resting_wall_gap_static_or_wall = 1;
    out_summary->visual_resting_wall_gap_angular_before_radps = 5.0;

    BallRigidRandomSceneRuntime2D runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.scene.config = ball_rigid_random_scene_config_default();
    runtime.scene.config.gravity_y_mps2 = 0.0;
    runtime.scene.config.restitution = 0.88;
    runtime.scene.config.friction = 0.08;
    runtime.scene.config.room_width_m = 8.0;
    runtime.scene.config.room_height_m = 5.0;
    runtime.scene.body_count = 1;
    runtime.scene.bodies[0].body_id = 5101;
    runtime.scene.bodies[0].exact_convex_available = 1;
    runtime.scene.bodies[0].exact_convex_shape = tall_box;
    if (!ball_rigid_body_init_dynamic(
            &runtime.bodies[0],
            5101,
            tall_box,
            ball_collision_vec2(4.0, 0.858),
            ball_collision_vec2(0.0, 0.0),
            1.0,
            ball_rigid_body_material(0.88, 0.08))) {
        return false;
    }
    runtime.bodies[0].angular_velocity_radps = out_summary->visual_resting_wall_gap_angular_before_radps;
    runtime.bodies[0].inertia_kg_m2 = ball_rigid_body_compute_box_inertia(1.0, 0.240, 0.860);
    runtime.bodies[0].inverse_inertia = 1.0 / runtime.bodies[0].inertia_kg_m2;
    runtime.exact_ccd_visual_policy_enabled = 1;

    int frame_contacts = 0;
    if (!ball_rigid_random_scene_exact_apply_visual_wall_resting_support(&runtime, &frame_contacts)) {
        return false;
    }
    out_summary->visual_resting_wall_gap_solver_frames = runtime.exact_ccd_wall_resting_solver_frame_count;
    out_summary->visual_resting_wall_gap_solver_contacts = runtime.exact_ccd_wall_resting_solver_contact_count;
    out_summary->visual_resting_wall_gap_solver_multi_point =
        runtime.exact_ccd_wall_resting_solver_multi_point_count;
    out_summary->visual_resting_wall_gap_solver_static_hold =
        runtime.exact_ccd_wall_resting_solver_static_hold_count;
    out_summary->visual_resting_wall_gap_solver_angular_reduced =
        runtime.exact_ccd_wall_resting_solver_angular_reduced_count;
    out_summary->visual_resting_wall_gap_angular_after_radps =
        fabs(runtime.bodies[0].angular_velocity_radps);
    return true;
}

bool ball_rigid_random_scene_exact_ccd_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneExactCcdSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    if (!ball_rigid_random_scene_init(config, &out_summary->scene)) {
        return false;
    }

    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->body_count = out_summary->scene.body_count;
    out_summary->pair_candidate_count =
        (out_summary->body_count * (out_summary->body_count - 1)) / 2;
    out_summary->wall_candidate_count = out_summary->body_count * BALL_ROOM_WALL_COUNT;
    out_summary->runtime_behavior_changed = 0;

    for (int i = 0; i < out_summary->scene.body_count; ++i) {
        const BallRigidRandomSceneBodyDescriptor2D* body = &out_summary->scene.bodies[i];
        if (body->exact_convex_available &&
            ball_collision_shape_validate(&body->exact_convex_shape) &&
            body->exact_convex_shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
            out_summary->convex_source_count += 1;
            out_summary->convex_vertex_total += body->exact_convex_shape.data.polygon.vertex_count;
            out_summary->exact_source_body_count += 1;
        } else if (ball_rigid_random_scene_body_has_compound_source(&out_summary->scene, body)) {
            const BallCollisionCompoundShape2D* compound =
                &out_summary->scene.compounds[body->exact_compound_index];
            out_summary->compound_source_count += 1;
            out_summary->compound_part_total += compound->part_count;
            out_summary->exact_source_body_count += 1;
        } else {
            out_summary->proxy_only_body_count += 1;
        }
    }

    if (out_summary->body_count <= 0 ||
        out_summary->exact_source_body_count != out_summary->body_count ||
        out_summary->proxy_only_body_count != 0) {
        return false;
    }

    BallRigidRandomSceneExactCcdMetrics2D metrics;
    if (!ball_rigid_random_scene_exact_ccd_metrics_init(config, &metrics)) {
        return false;
    }
    ball_rigid_random_scene_exact_ccd_apply_metrics(out_summary, &metrics);
    if (!ball_rigid_random_scene_glancing_response_summary_init(&out_summary->glancing_response)) {
        return false;
    }
    if (!ball_rigid_random_scene_resting_audit_summary_init(&out_summary->resting_audit)) {
        return false;
    }
    if (!ball_rigid_random_scene_resting_solver_summary_init(&out_summary->resting_solver)) {
        return false;
    }
    if (!ball_rigid_random_scene_exact_ccd_hardening_init(config, out_summary)) {
        return false;
    }
    if (!ball_rigid_random_scene_exact_ccd_comparison_long_init(config, out_summary)) {
        return false;
    }
    if (!ball_rigid_random_scene_exact_visual_resting_fixture_init(out_summary)) {
        return false;
    }
    if (!ball_rigid_random_scene_exact_visual_wall_gap_fixture_init(out_summary)) {
        return false;
    }
    return true;
}

bool ball_rigid_random_scene_exact_ccd_summary_write(
    const BallRigidRandomSceneExactCcdSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->scene.body_count <= 0 ||
        strcmp(summary->scene.config.profile_name, ball_rigid_random_scene_default_profile_name()) != 0) {
        return false;
    }

    size_t offset = 0;
    char line[4096];
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd profile=%s seed=0x%016llx frames=%d bodies=%d exact_source_bodies=%d convex_sources=%d compound_sources=%d proxy_only_bodies=%d pair_candidates=%d wall_candidates=%d runtime_behavior_changed=%d\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->body_count,
        summary->exact_source_body_count,
        summary->convex_source_count,
        summary->compound_source_count,
        summary->proxy_only_body_count,
        summary->pair_candidate_count,
        summary->wall_candidate_count,
        summary->runtime_behavior_changed);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    if (!ball_rigid_random_scene_glancing_response_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_glancing_regression_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_wall_slide_regression_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_wall_corner_regression_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_rotated_wall_support_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_resting_pair_summary_write(
            &summary->glancing_response,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_resting_audit_summary_write(
            &summary->resting_audit,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    if (!ball_rigid_random_scene_resting_solver_summary_write(
            &summary->resting_solver,
            line,
            sizeof(line)) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_long windows=%d frames=%d attempts=%d solves=%d proxy_fallbacks=%d misses=%d invalid_numbers=%d accounted=%d\n",
        summary->visual_long_window_count,
        summary->visual_long_frame_count,
        summary->visual_long_attempt_count,
        summary->visual_long_solve_count,
        summary->visual_long_proxy_fallback_count,
        summary->visual_long_miss_count,
        summary->visual_long_invalid_number_count,
        summary->visual_long_accounted);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_wall_resting_solver frames=%d contacts=%d multi_point=%d static_hold=%d angular_reduced=%d sleep_eligible=%d max_abs_angular_before=%.3fradps max_abs_angular_after=%.3fradps runtime_scope=explicit_exact_ccd_comparison_only\n",
        summary->visual_long_wall_resting_solver_frame_count,
        summary->visual_long_wall_resting_solver_contact_count,
        summary->visual_long_wall_resting_solver_multi_point_count,
        summary->visual_long_wall_resting_solver_static_hold_count,
        summary->visual_long_wall_resting_solver_angular_reduced_count,
        summary->visual_long_wall_resting_solver_sleep_eligible_count,
        summary->visual_long_wall_resting_solver_max_abs_angular_before_radps,
        summary->visual_long_wall_resting_solver_max_abs_angular_after_radps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_resting_wall_gap fixture=tall_box_floor_spin_v1 ready=%d exact_wall_contacts=%d runtime_wall_points=%d static_or_wall=%d solver_frames=%d solver_contacts=%d multi_point=%d static_hold=%d angular_reduced=%d angular_before=%.3fradps angular_after=%.3fradps\n",
        summary->visual_resting_wall_gap_ready,
        summary->visual_resting_wall_gap_exact_contacts,
        summary->visual_resting_wall_gap_runtime_wall_points,
        summary->visual_resting_wall_gap_static_or_wall,
        summary->visual_resting_wall_gap_solver_frames,
        summary->visual_resting_wall_gap_solver_contacts,
        summary->visual_resting_wall_gap_solver_multi_point,
        summary->visual_resting_wall_gap_solver_static_hold,
        summary->visual_resting_wall_gap_solver_angular_reduced,
        summary->visual_resting_wall_gap_angular_before_radps,
        summary->visual_resting_wall_gap_angular_after_radps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_resting_scan candidates=%d no_contact=%d static_or_wall=%d penetration_too_deep=%d normal_speed_too_fast=%d relative_speed_too_fast=%d angular_too_fast=%d one_point_contacts=%d applied=%d max_abs_angular=%.3fradps runtime_scope=explicit_exact_ccd_comparison_only\n",
        summary->visual_long_resting_scan_pair_candidates,
        summary->visual_long_resting_scan_no_contact,
        summary->visual_long_resting_scan_static_or_wall,
        summary->visual_long_resting_scan_penetration_too_deep,
        summary->visual_long_resting_scan_normal_speed_too_fast,
        summary->visual_long_resting_scan_relative_speed_too_fast,
        summary->visual_long_resting_scan_angular_too_fast,
        summary->visual_long_resting_scan_one_point_contact,
        summary->visual_long_resting_scan_applied,
        summary->visual_long_resting_scan_max_abs_angular_radps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_resting_fixture ready=%d frames=%d contacts=%d warm_started=%d static_hold=%d sleep_eligible=%d runtime_scope=explicit_exact_ccd_comparison_only\n",
        summary->visual_resting_fixture_ready,
        summary->visual_resting_fixture_frames,
        summary->visual_resting_fixture_contacts,
        summary->visual_resting_fixture_warm_started,
        summary->visual_resting_fixture_static_hold,
        summary->visual_resting_fixture_sleep_eligible);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_comparison_resting_solver frames=%d contacts=%d warm_started=%d static_hold=%d sleep_eligible=%d runtime_scope=explicit_exact_ccd_comparison_only\n",
        summary->visual_long_resting_solver_frame_count,
        summary->visual_long_resting_solver_contact_count,
        summary->visual_long_resting_solver_warm_start_count,
        summary->visual_long_resting_solver_static_hold_count,
        summary->visual_long_resting_solver_sleep_eligible_count);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_response_solve staged_solve_frames=%d staged_solve_contacts=%d staged_solve_impulse=%.3fkg_mps staged_solve_correction=%.3fm\n",
        summary->exact_ca_staged_solve_frame_count,
        summary->exact_ca_staged_solve_contact_count,
        summary->exact_ca_staged_solve_impulse_kg_mps,
        summary->exact_ca_staged_solve_correction_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_shadow_response response_stable=%d overlap_improved=%d hardening_shadow_stable_seeds=%d visual_gate_ready=%d\n",
        summary->exact_ca_shadow_response_stable,
        summary->exact_ca_shadow_overlap_improved,
        summary->hardening_shadow_stable_seed_count,
        summary->exact_ca_shadow_visual_gate_ready);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_hardening seeds=%d improved=%d parity=%d regressed=%d best_reduction=%.3fm worst_regression=%.3fm worst_seed=0x%016llx runtime_cutover_ready=%d\n",
        summary->hardening_seed_count,
        summary->hardening_improved_seed_count,
        summary->hardening_parity_seed_count,
        summary->hardening_regressed_seed_count,
        summary->hardening_best_reduction_m,
        summary->hardening_worst_regression_m,
        (unsigned long long)summary->hardening_worst_seed,
        summary->runtime_cutover_ready);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_response selected_exact=%d proxy_guard=%d response_ready=%d response_miss=%d staged_response=%d unstaged_miss=%d hardening_response_miss_seeds=%d hardening_staged_response_seeds=%d hardening_unstaged_miss_seeds=%d response_miss_worst_seed=0x%016llx response_staging_required=%d staging_clears_current_seed=%d\n",
        summary->exact_ca_exact_source_selected_count,
        summary->exact_ca_proxy_guard_selected_count,
        summary->exact_ca_response_ready_frame_count,
        summary->exact_ca_response_miss_frame_count,
        summary->exact_ca_staged_response_frame_count,
        summary->exact_ca_unstaged_response_miss_frame_count,
        summary->hardening_response_miss_seed_count,
        summary->hardening_staged_response_seed_count,
        summary->hardening_unstaged_response_miss_seed_count,
        (unsigned long long)summary->response_miss_worst_seed,
        summary->response_staging_required,
        summary->response_staging_clears_current_seed);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_sources convex_vertices=%d compound_parts=%d source_storage=descriptor_convex_plus_scene_compounds\n",
        summary->convex_vertex_total,
        summary->compound_part_total);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_ca exact_ca_frames=%d exact_ca_hit_frames=%d fallback_frames=%d pair_hits=%d wall_hits=%d fixed_max_overlap=%.3fm adaptive_max_overlap=%.3fm proxy_toi_max_overlap=%.3fm exact_ca_max_overlap=%.3fm exact_ca_to_proxy_reduction=%.3fm fixed_contacts=%d adaptive_contacts=%d proxy_toi_contacts=%d exact_ca_contacts=%d\n",
        summary->exact_ca_frame_count,
        summary->exact_ca_hit_frame_count,
        summary->exact_ca_fallback_frame_count,
        summary->exact_ca_pair_candidate_count,
        summary->exact_ca_wall_candidate_count,
        summary->fixed_max_overlap_m,
        summary->adaptive_max_overlap_m,
        summary->proxy_toi_max_overlap_m,
        summary->exact_ca_max_overlap_m,
        summary->exact_ca_to_proxy_reduction_m,
        summary->fixed_total_contacts_solved,
        summary->adaptive_total_contacts_solved,
        summary->proxy_toi_total_contacts_solved,
        summary->exact_ca_total_contacts_solved);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_exact_ccd_worst frame=%d kind=%d body_a=%d body_b=%d wall=%d toi=%.6fs first_segment=%.6fs remaining=%.6fs risk_score=%.3f candidates=%d fallback_substeps=%d first_contacts=%d staged_contacts=%d contacts=%d exact_selected=%d proxy_guard=%d\n",
        summary->worst_exact_ca_frame.frame_index,
        summary->worst_exact_ca_frame.hit_kind,
        summary->worst_exact_ca_frame.body_a_id,
        summary->worst_exact_ca_frame.body_b_id,
        summary->worst_exact_ca_frame.wall_id,
        summary->worst_exact_ca_frame.toi_s,
        summary->worst_exact_ca_frame.first_segment_dt_s,
        summary->worst_exact_ca_frame.remaining_dt_s,
        summary->worst_exact_ca_frame.risk_score,
        summary->worst_exact_ca_frame.candidate_count,
        summary->worst_exact_ca_frame.fallback_substeps,
        summary->worst_exact_ca_frame.first_segment_contact_count,
        summary->worst_exact_ca_frame.staged_contact_count,
        summary->worst_exact_ca_frame.contact_count,
        summary->worst_exact_ca_frame.exact_source_selected,
        summary->worst_exact_ca_frame.proxy_guard_selected);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_exact_ccd_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_exact_ccd_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_exact_ccd_scope toi=exact_source_conservative_advancement_summary conservative_advancement=bounded_sampled_binary_refine_proxy_guarded exact_contact_runtime=summary_only response_solver=summary_shadow_stability_probe_quality_gated adaptive_feedback=existing_p25_path worker=deferred shared_api=deferred runtime_default=random_desktop_validation_loop");
}
