#include "physics/rigid2d/rigid_random_scene_2d.h"

#include <math.h>
#include <string.h>

#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_contact_world_2d.h"
#include "physics/rigid2d/rigid_random_scene_internal_2d.h"
#include "physics/rigid2d/rigid_random_scene_risk_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

#define BALL_RIGID_RANDOM_SCENE_TWO_PI 6.28318530717958647692
#define BALL_RIGID_RANDOM_SCENE_WALL_BODY_ID_BASE 2901

static uint32_t ball_rigid_random_scene_seed_state(uint64_t seed) {
    uint32_t state = ((uint32_t)seed) ^ UINT32_C(0x9e3779b9);
    if (state == 0) {
        state = UINT32_C(0x6d2b79f5);
    }
    return state;
}

static uint32_t ball_rigid_random_scene_next_u32(uint32_t* state) {
    uint32_t value = *state;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    *state = value;
    return value;
}

static double ball_rigid_random_scene_unit(uint32_t* state) {
    const uint32_t value = ball_rigid_random_scene_next_u32(state);
    return (double)value * (1.0 / 4294967296.0);
}

static double ball_rigid_random_scene_range(uint32_t* state, double min_value, double max_value) {
    return min_value + (max_value - min_value) * ball_rigid_random_scene_unit(state);
}

static int ball_rigid_random_scene_int_range(uint32_t* state, int min_value, int max_value) {
    const int span = max_value - min_value + 1;
    if (span <= 1) {
        return min_value;
    }
    return min_value + (int)(ball_rigid_random_scene_next_u32(state) % (uint32_t)span);
}

static bool ball_rigid_random_scene_profile_valid(const char* profile_name) {
    return profile_name != NULL && strcmp(profile_name, BALL_RIGID_RANDOM_SCENE_DEFAULT_PROFILE) == 0;
}

static bool ball_rigid_random_scene_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static BallCollisionVec2 ball_rigid_random_scene_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_rigid_random_scene_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_rigid_random_scene_vec2_scale(BallCollisionVec2 value, double scale) {
    return ball_collision_vec2(value.x * scale, value.y * scale);
}

static double ball_rigid_random_scene_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static BallCollisionVec2 ball_rigid_random_scene_cross_scalar_vec2(double scalar, BallCollisionVec2 value) {
    return ball_collision_vec2(-scalar * value.y, scalar * value.x);
}

static BallCollisionShape2D ball_rigid_random_scene_proxy_box_from_aabb(const BallCollisionAabb2D* aabb) {
    const double half_width = (aabb->max_x - aabb->min_x) * 0.5;
    const double half_height = (aabb->max_y - aabb->min_y) * 0.5;
    BallCollisionShape2D shape;
    memset(&shape, 0, sizeof(shape));
    shape.kind = BALL_COLLISION_SHAPE_BOX;
    shape.data.box.half_width_m = half_width;
    shape.data.box.half_height_m = half_height;
    return shape;
}

static bool ball_rigid_random_scene_polygon_shape(
    uint32_t* rng_state,
    int vertex_count,
    BallCollisionShape2D* out_shape) {
    if (rng_state == NULL ||
        out_shape == NULL ||
        vertex_count < 3 ||
        vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return false;
    }

    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    const double radius_x = ball_rigid_random_scene_range(rng_state, 0.22, 0.48);
    const double radius_y = ball_rigid_random_scene_range(rng_state, 0.20, 0.44);
    const double phase = ball_rigid_random_scene_range(rng_state, 0.0, 0.65);
    for (int i = 0; i < vertex_count; ++i) {
        const double angle = phase + ((BALL_RIGID_RANDOM_SCENE_TWO_PI * (double)i) / (double)vertex_count);
        const double wobble = ball_rigid_random_scene_range(rng_state, 0.88, 1.12);
        vertices[i] = ball_collision_vec2(cos(angle) * radius_x * wobble, sin(angle) * radius_y * wobble);
    }

    *out_shape = ball_collision_shape_convex_polygon(vertices, vertex_count);
    return ball_collision_shape_validate(out_shape);
}

static bool ball_rigid_random_scene_compound_proxy_shape(
    uint32_t* rng_state,
    int part_count,
    double density_kg_per_m2,
    BallCollisionCompoundShape2D* out_compound_shape,
    BallCollisionShape2D* out_world_shape,
    BallCollisionAabb2D* out_aabb,
    BallCollisionVec2* out_center_of_mass,
    double* out_mass,
    double* out_inertia) {
    if (rng_state == NULL ||
        out_world_shape == NULL ||
        out_compound_shape == NULL ||
        out_aabb == NULL ||
        out_center_of_mass == NULL ||
        out_mass == NULL ||
        out_inertia == NULL ||
        part_count < 2 ||
        part_count > BALL_COLLISION_COMPOUND_MAX_PARTS ||
        density_kg_per_m2 <= 0.0) {
        return false;
    }

    BallCollisionAabb2D aabb = {0};
    BallCollisionShape2D parts[BALL_COLLISION_COMPOUND_MAX_PARTS];
    memset(parts, 0, sizeof(parts));
    double total_mass = 0.0;
    BallCollisionVec2 weighted_center = ball_collision_vec2(0.0, 0.0);
    double part_center_x[BALL_COLLISION_COMPOUND_MAX_PARTS];
    double part_center_y[BALL_COLLISION_COMPOUND_MAX_PARTS];
    double part_mass[BALL_COLLISION_COMPOUND_MAX_PARTS];
    double part_inertia[BALL_COLLISION_COMPOUND_MAX_PARTS];
    for (int i = 0; i < part_count; ++i) {
        const double half_width = ball_rigid_random_scene_range(rng_state, 0.12, 0.30);
        const double half_height = ball_rigid_random_scene_range(rng_state, 0.10, 0.28);
        const double offset_x = ((double)i - ((double)part_count - 1.0) * 0.5) *
                                ball_rigid_random_scene_range(rng_state, 0.22, 0.36);
        const double offset_y = ball_rigid_random_scene_range(rng_state, -0.16, 0.16);
        const double min_x = offset_x - half_width;
        const double max_x = offset_x + half_width;
        const double min_y = offset_y - half_height;
        const double max_y = offset_y + half_height;
        parts[i] = ball_collision_shape_box_offset(
            half_width,
            half_height,
            ball_collision_vec2(offset_x, offset_y));
        if (!ball_collision_shape_validate(&parts[i])) {
            return false;
        }
        if (i == 0) {
            aabb.min_x = min_x;
            aabb.min_y = min_y;
            aabb.max_x = max_x;
            aabb.max_y = max_y;
        } else {
            if (min_x < aabb.min_x) {
                aabb.min_x = min_x;
            }
            if (min_y < aabb.min_y) {
                aabb.min_y = min_y;
            }
            if (max_x > aabb.max_x) {
                aabb.max_x = max_x;
            }
            if (max_y > aabb.max_y) {
                aabb.max_y = max_y;
            }
        }

        part_center_x[i] = offset_x;
        part_center_y[i] = offset_y;
        part_mass[i] = 4.0 * half_width * half_height * density_kg_per_m2;
        part_inertia[i] = part_mass[i] * (half_width * half_width + half_height * half_height) / 3.0;
        total_mass += part_mass[i];
        weighted_center.x += offset_x * part_mass[i];
        weighted_center.y += offset_y * part_mass[i];
    }

    if (!ball_collision_aabb_validate(&aabb) || total_mass <= 0.0) {
        return false;
    }
    if (!ball_collision_compound_shape_init(out_compound_shape, parts, part_count)) {
        return false;
    }

    const BallCollisionVec2 center_of_mass =
        ball_collision_vec2(weighted_center.x / total_mass, weighted_center.y / total_mass);
    double total_inertia = 0.0;
    for (int i = 0; i < part_count; ++i) {
        const double dx = part_center_x[i] - center_of_mass.x;
        const double dy = part_center_y[i] - center_of_mass.y;
        total_inertia += part_inertia[i] + part_mass[i] * ((dx * dx) + (dy * dy));
    }
    if (total_inertia <= 0.0) {
        return false;
    }

    *out_world_shape = ball_rigid_random_scene_proxy_box_from_aabb(&aabb);
    if (!ball_collision_shape_validate(out_world_shape)) {
        return false;
    }
    *out_aabb = aabb;
    *out_center_of_mass = center_of_mass;
    *out_mass = total_mass;
    *out_inertia = total_inertia;
    return true;
}

static bool ball_rigid_random_scene_body_validate_descriptor(
    const BallRigidRandomSceneBodyDescriptor2D* descriptor) {
    return descriptor != NULL &&
           descriptor->body_id >= BALL_RIGID_RANDOM_SCENE_BODY_ID_BASE &&
           descriptor->role != NULL &&
           descriptor->fixture_label != NULL &&
           descriptor->shape_family != NULL &&
           ball_collision_aabb_validate(&descriptor->local_aabb) &&
           descriptor->mass_kg > 0.0 &&
           descriptor->inverse_mass > 0.0 &&
           descriptor->inertia_kg_m2 > 0.0 &&
           descriptor->inverse_inertia > 0.0;
}

static bool ball_rigid_random_scene_store_body(
    BallRigidRandomScene2D* scene,
    int index,
    const BallRigidRandomSceneBodyDescriptor2D* descriptor,
    const BallCollisionShape2D* world_shape) {
    if (scene == NULL ||
        descriptor == NULL ||
        world_shape == NULL ||
        index < 0 ||
        index >= BALL_RIGID_RANDOM_SCENE_MAX_BODIES ||
        !ball_rigid_random_scene_body_validate_descriptor(descriptor) ||
        !ball_collision_shape_validate(world_shape)) {
        return false;
    }

    scene->bodies[index] = *descriptor;
    if (strcmp(descriptor->shape_family, "convex_polygon") == 0) {
        scene->bodies[index].exact_convex_shape = *world_shape;
        scene->bodies[index].exact_convex_available = 1;
        scene->bodies[index].exact_compound_index = -1;
    } else if (strcmp(descriptor->shape_family, "generated_compound") == 0) {
        scene->bodies[index].exact_convex_available = 0;
    }
    scene->body_count++;
    scene->world.body_count = scene->body_count;
    if (strcmp(descriptor->shape_family, "generated_compound") == 0) {
        scene->compound_body_count++;
        scene->proxy_shape_count++;
    } else if (strcmp(descriptor->shape_family, "convex_polygon") == 0) {
        scene->polygon_body_count++;
    }
    return true;
}

static bool ball_rigid_random_scene_proxy_body_from_descriptor(
    const BallRigidRandomSceneConfig2D* config,
    const BallRigidRandomSceneBodyDescriptor2D* descriptor,
    BallRigidBody2D* out_body) {
    if (config == NULL || descriptor == NULL || out_body == NULL ||
        !ball_rigid_random_scene_body_validate_descriptor(descriptor)) {
        return false;
    }

    const double half_width = (descriptor->local_aabb.max_x - descriptor->local_aabb.min_x) * 0.5;
    const double half_height = (descriptor->local_aabb.max_y - descriptor->local_aabb.min_y) * 0.5;
    if (half_width <= 0.0 || half_height <= 0.0) {
        return false;
    }
    const double proxy_inertia =
        (descriptor->mass_kg * (half_width * half_width + half_height * half_height)) / 3.0;
    if (!isfinite(proxy_inertia) || proxy_inertia <= 0.0) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = descriptor->body_id;
    body.shape = ball_collision_shape_box(half_width, half_height);
    body.position_m = descriptor->position_m;
    body.velocity_mps = descriptor->velocity_mps;
    body.angle_rad = descriptor->angle_rad;
    body.angular_velocity_radps = descriptor->angular_velocity_radps;
    body.mass_kg = descriptor->mass_kg;
    body.inverse_mass = descriptor->inverse_mass;
    body.inertia_kg_m2 = proxy_inertia;
    body.inverse_inertia = 1.0 / proxy_inertia;
    body.material = ball_rigid_body_material(config->restitution, config->friction);
    body.is_static = false;
    body.lock_rotation = false;
    if (!ball_rigid_body_validate(&body)) {
        return false;
    }
    *out_body = body;
    return true;
}

static void ball_rigid_random_scene_compute_energy(
    const BallRigidBody2D* bodies,
    int body_count,
    double* out_energy) {
    double energy = 0.0;
    if (bodies == NULL || body_count < 0 || out_energy == NULL) {
        return;
    }

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        const double speed_sq =
            body->velocity_mps.x * body->velocity_mps.x +
            body->velocity_mps.y * body->velocity_mps.y;
        energy += 0.5 * body->mass_kg * speed_sq;
        energy += 0.5 * body->inertia_kg_m2 * body->angular_velocity_radps * body->angular_velocity_radps;
    }
    *out_energy = energy;
}

static int ball_rigid_random_scene_count_invalid_bodies(const BallRigidBody2D* bodies, int body_count) {
    int invalid_count = 0;
    if (bodies == NULL || body_count < 0) {
        return 1;
    }

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        if (!ball_rigid_body_validate(body) ||
            !ball_rigid_random_scene_is_finite_vec2(body->position_m) ||
            !ball_rigid_random_scene_is_finite_vec2(body->velocity_mps) ||
            !isfinite(body->angle_rad) ||
            !isfinite(body->angular_velocity_radps)) {
            ++invalid_count;
        }
    }
    return invalid_count;
}

static int ball_rigid_random_scene_count_escaped_bodies(
    const BallRigidBody2D* bodies,
    int body_count,
    double room_width_m,
    double room_height_m) {
    int escaped_count = 0;
    if (bodies == NULL || body_count < 0) {
        return 1;
    }

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        const double half_width = body->shape.data.box.half_width_m;
        const double half_height = body->shape.data.box.half_height_m;
        if (body->position_m.x + half_width < -0.01 ||
            body->position_m.x - half_width > room_width_m + 0.01 ||
            body->position_m.y + half_height < -0.01 ||
            body->position_m.y - half_height > room_height_m + 0.01) {
            ++escaped_count;
        }
    }
    return escaped_count;
}

static void ball_rigid_random_scene_capture_sample(
    BallRigidRandomSceneStepSummary2D* summary,
    const BallRigidBody2D* bodies,
    int frame_index,
    int contact_count) {
    if (summary == NULL ||
        bodies == NULL ||
        summary->sample_count >= BALL_RIGID_RANDOM_SCENE_STEP_MAX_SAMPLES ||
        summary->scene.body_count <= 0) {
        return;
    }

    BallRigidRandomSceneStepSample2D* sample = &summary->samples[summary->sample_count++];
    const BallRigidBody2D* first = &bodies[0];
    const BallRigidBody2D* last = &bodies[summary->scene.body_count - 1];
    sample->frame_index = frame_index;
    sample->time_s = (double)frame_index * summary->scene.config.fixed_dt_s;
    sample->contact_count = contact_count;
    sample->first_body_position_m = first->position_m;
    sample->first_body_velocity_mps = first->velocity_mps;
    sample->first_body_angle_rad = first->angle_rad;
    sample->first_body_angular_velocity_radps = first->angular_velocity_radps;
    sample->last_body_position_m = last->position_m;
    sample->last_body_velocity_mps = last->velocity_mps;
    sample->last_body_angle_rad = last->angle_rad;
    sample->last_body_angular_velocity_radps = last->angular_velocity_radps;
}

static void ball_rigid_random_scene_capture_trace_frame(
    BallRigidRandomSceneStepSummary2D* summary,
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    int frame_index,
    int contact_count) {
    if (summary == NULL ||
        runtime == NULL ||
        risk_frame == NULL ||
        runtime->scene.body_count <= 0 ||
        summary->trace_frame_count >= BALL_RIGID_RANDOM_SCENE_STEP_TRACE_MAX_FRAMES) {
        return;
    }

    const BallRigidBody2D* first = &runtime->bodies[0];
    const BallRigidBody2D* last = &runtime->bodies[runtime->scene.body_count - 1];
    BallRigidRandomSceneStepTraceFrame2D* trace = &summary->trace_frames[summary->trace_frame_count++];
    trace->frame_index = frame_index;
    trace->time_s = (double)frame_index * runtime->scene.config.fixed_dt_s;
    trace->contact_count = contact_count;
    trace->risk_kind = risk_frame->worst_kind;
    trace->risk_body_a_id = risk_frame->worst_body_a_id;
    trace->risk_body_b_id = risk_frame->worst_body_b_id;
    trace->risk_wall_id = risk_frame->worst_wall_id;
    trace->recommended_substeps = risk_frame->recommended_substeps;
    trace->risk_score = risk_frame->worst_score;
    trace->projected_overlap_m = risk_frame->worst_projected_overlap_m;
    trace->current_overlap_m = risk_frame->worst_current_overlap_m;
    trace->first_body_x_m = first->position_m.x;
    trace->first_body_y_m = first->position_m.y;
    trace->first_body_vx_mps = first->velocity_mps.x;
    trace->first_body_vy_mps = first->velocity_mps.y;
    trace->first_body_angle_rad = first->angle_rad;
    trace->first_body_angular_velocity_radps = first->angular_velocity_radps;
    trace->last_body_x_m = last->position_m.x;
    trace->last_body_y_m = last->position_m.y;
    trace->last_body_vx_mps = last->velocity_mps.x;
    trace->last_body_vy_mps = last->velocity_mps.y;
    trace->last_body_angle_rad = last->angle_rad;
    trace->last_body_angular_velocity_radps = last->angular_velocity_radps;
}

static bool ball_rigid_random_scene_solve_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    double restitution,
    double friction,
    BallRigidRandomSceneStepSummary2D* summary) {
    if (summary == NULL ||
        !ball_rigid_body_validate(body_a) ||
        body_b == NULL ||
        !ball_contact_manifold_validate(manifold) ||
        body_a->id != manifold->body_a_id ||
        body_b->id != manifold->body_b_id ||
        body_a->shape.kind != manifold->shape_a_kind ||
        body_b->shape.kind != manifold->shape_b_kind ||
        !isfinite(restitution) ||
        restitution < 0.0 ||
        !isfinite(friction) ||
        friction < 0.0) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->is_static ? 0.0 : body_b->inverse_mass;
    const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return false;
    }

    const BallCollisionVec2 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec2 relative_velocity = ball_rigid_random_scene_vec2_sub(
        body_b->velocity_mps,
        body_a->velocity_mps);
    const double normal_speed = ball_rigid_random_scene_vec2_dot(relative_velocity, normal);
    const double relative_speed_sq =
        relative_velocity.x * relative_velocity.x + relative_velocity.y * relative_velocity.y;
    const bool resting_pair =
        manifold->penetration_depth_m <= 0.080 &&
        normal_speed > -0.25 &&
        relative_speed_sq <= 0.75 * 0.75 &&
        fabs(body_a->angular_velocity_radps) <= 1.25 &&
        fabs(body_b->angular_velocity_radps) <= 1.25;
    const double effective_restitution = resting_pair ? 0.0 : restitution;
    double normal_impulse = 0.0;
    if (normal_speed < 0.0) {
        normal_impulse = -((1.0 + effective_restitution) * normal_speed) / inverse_mass_sum;
        const BallCollisionVec2 impulse = ball_rigid_random_scene_vec2_scale(normal, normal_impulse);
        body_a->velocity_mps = ball_rigid_random_scene_vec2_sub(
            body_a->velocity_mps,
            ball_rigid_random_scene_vec2_scale(impulse, inverse_mass_a));
        if (!body_b->is_static) {
            body_b->velocity_mps = ball_rigid_random_scene_vec2_add(
                body_b->velocity_mps,
                ball_rigid_random_scene_vec2_scale(impulse, inverse_mass_b));
        }
    }

    double correction_depth = manifold->penetration_depth_m;
    double correction_percent = 0.8;
    if (resting_pair) {
        correction_depth -= 0.001;
        if (correction_depth < 0.0) {
            correction_depth = 0.0;
        }
        if (correction_depth > 0.024) {
            correction_depth = 0.024;
        }
        correction_percent = 1.0;
    }
    if (correction_depth > 0.0) {
        const double correction_magnitude = (correction_depth * correction_percent) / inverse_mass_sum;
        body_a->position_m = ball_rigid_random_scene_vec2_add(
            body_a->position_m,
            ball_rigid_random_scene_vec2_scale(normal, -correction_magnitude * inverse_mass_a));
        if (!body_b->is_static) {
            body_b->position_m = ball_rigid_random_scene_vec2_add(
                body_b->position_m,
                ball_rigid_random_scene_vec2_scale(normal, correction_magnitude * inverse_mass_b));
        }
    }
    if (resting_pair && friction > 0.0) {
        const double angular_damping = 1.0 - fmin(0.20, friction * 1.5);
        if (!body_a->lock_rotation) {
            body_a->angular_velocity_radps *= angular_damping;
        }
        if (!body_b->is_static && !body_b->lock_rotation) {
            body_b->angular_velocity_radps *= angular_damping;
        }
    }

    ++summary->total_contacts_solved;
    if (manifold->penetration_depth_m > summary->max_overlap_m) {
        summary->max_overlap_m = manifold->penetration_depth_m;
    }
    summary->total_normal_impulse_kg_mps += normal_impulse;
    summary->total_correction_depth_m += correction_depth;
    return true;
}

static BallCollisionVec2 ball_rigid_random_scene_contact_point_average(const BallContactManifold2D* manifold) {
    BallCollisionVec2 point = ball_collision_vec2(0.0, 0.0);
    if (manifold == NULL || manifold->contact_point_count <= 0) {
        return point;
    }
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        point = ball_rigid_random_scene_vec2_add(point, manifold->contact_points_m[i]);
    }
    return ball_rigid_random_scene_vec2_scale(point, 1.0 / (double)manifold->contact_point_count);
}

static double ball_rigid_random_scene_body_contact_normal_speed(
    const BallRigidBody2D* body,
    const BallContactManifold2D* manifold,
    BallCollisionVec2 contact_point) {
    if (!ball_rigid_body_validate(body) || manifold == NULL) {
        return 0.0;
    }
    const BallCollisionVec2 offset = ball_rigid_random_scene_vec2_sub(contact_point, body->position_m);
    const BallCollisionVec2 point_velocity = ball_rigid_random_scene_vec2_add(
        body->velocity_mps,
        ball_rigid_random_scene_cross_scalar_vec2(body->angular_velocity_radps, offset));
    const BallCollisionVec2 relative_velocity = ball_rigid_random_scene_vec2_scale(point_velocity, -1.0);
    return ball_rigid_random_scene_vec2_dot(relative_velocity, manifold->normal_from_a_to_b);
}

static bool ball_rigid_random_scene_solve_wall_contact(
    BallRigidBody2D* body,
    const BallContactManifold2D* source_manifold,
    double restitution,
    double friction,
    BallRigidRandomSceneStepSummary2D* summary) {
    if (!ball_rigid_body_validate(body) ||
        source_manifold == NULL ||
        summary == NULL ||
        !isfinite(restitution) ||
        restitution < 0.0 ||
        !isfinite(friction) ||
        friction < 0.0) {
        return false;
    }

    const BallCollisionVec2 contact_point = ball_rigid_random_scene_contact_point_average(source_manifold);
    BallContactManifold2D manifold = *source_manifold;
    manifold.shape_a_kind = body->shape.kind;
    manifold.contact_point_count = 1;
    manifold.contact_points_m[0] = contact_point;

    BallRigidBody2D wall_body = {0};
    wall_body.id = manifold.body_b_id;
    wall_body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    wall_body.shape.data.box.half_width_m = 0.5;
    wall_body.shape.data.box.half_height_m = 0.5;
    wall_body.position_m = contact_point;
    wall_body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    wall_body.angle_rad = 0.0;
    wall_body.angular_velocity_radps = 0.0;
    wall_body.material = ball_rigid_body_material(restitution, friction);
    wall_body.is_static = true;
    wall_body.lock_rotation = true;

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    const double normal_speed =
        ball_rigid_random_scene_body_contact_normal_speed(body, &manifold, contact_point);
    const bool resting_support = normal_speed > -0.25;
    solver.restitution = resting_support ? 0.0 : restitution;
    solver.positional_correction_percent = 0.8;
    solver.positional_slop_m = 0.0;
    solver.enable_friction = friction > 0.0;
    solver.friction_coefficient = friction;

    BallRigidSolverFrictionResult2D result;
    if (!ball_rigid_solver_apply_contact_friction(body, &wall_body, &manifold, solver, 0.0, &result)) {
        return false;
    }
    if (resting_support && friction > 0.0 && !body->lock_rotation) {
        const double angular_damping = 1.0 - fmin(0.45, friction * 4.0);
        body->angular_velocity_radps *= angular_damping;
    }

    ++summary->total_contacts_solved;
    if (manifold.penetration_depth_m > summary->max_overlap_m) {
        summary->max_overlap_m = manifold.penetration_depth_m;
    }
    summary->total_normal_impulse_kg_mps += result.normal.normal_impulse_kg_mps;
    summary->total_correction_depth_m += result.normal.correction_depth_m;
    return true;
}

static bool ball_rigid_random_scene_box_vertices(
    const BallRigidBody2D* body,
    BallCollisionVec2* out_vertices,
    int* out_vertex_count) {
    if (body == NULL ||
        out_vertices == NULL ||
        out_vertex_count == NULL ||
        body->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return false;
    }
    const double half_width = body->shape.data.box.half_width_m;
    const double half_height = body->shape.data.box.half_height_m;
    if (!isfinite(half_width) ||
        half_width <= 0.0 ||
        !isfinite(half_height) ||
        half_height <= 0.0) {
        return false;
    }
    out_vertices[0] = ball_collision_vec2(-half_width, -half_height);
    out_vertices[1] = ball_collision_vec2(half_width, -half_height);
    out_vertices[2] = ball_collision_vec2(half_width, half_height);
    out_vertices[3] = ball_collision_vec2(-half_width, half_height);
    *out_vertex_count = 4;
    return true;
}

static int ball_rigid_random_scene_body_room_contacts(
    const BallRigidBody2D* body,
    int wall_body_id_base,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    if (body == NULL ||
        wall_body_id_base < 0 ||
        body->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        !ball_rigid_random_scene_is_finite_vec2(body->position_m) ||
        !isfinite(body->angle_rad) ||
        room_width_m <= 0.0 ||
        room_height_m <= 0.0 ||
        out_manifolds == NULL ||
        manifold_capacity < BALL_ROOM_WALL_COUNT) {
        return -1;
    }

    BallCollisionVec2 local_vertices[4];
    int vertex_count = 0;
    if (!ball_rigid_random_scene_box_vertices(body, local_vertices, &vertex_count)) {
        return -1;
    }
    const int contact_count = ball_contact_polygon_room_walls(
        body->id,
        wall_body_id_base,
        local_vertices,
        vertex_count,
        body->position_m,
        body->angle_rad,
        room_width_m,
        room_height_m,
        out_manifolds,
        manifold_capacity);
    if (contact_count >= 0) {
        return contact_count;
    }

    const double c = cos(body->angle_rad);
    const double s = sin(body->angle_rad);
    BallCollisionVec2 world_vertices[4];
    for (int i = 0; i < vertex_count; ++i) {
        world_vertices[i] = ball_collision_vec2(
            body->position_m.x + local_vertices[i].x * c - local_vertices[i].y * s,
            body->position_m.y + local_vertices[i].x * s + local_vertices[i].y * c);
    }

    double min_x = world_vertices[0].x;
    double max_x = world_vertices[0].x;
    double min_y = world_vertices[0].y;
    double max_y = world_vertices[0].y;
    for (int i = 1; i < vertex_count; ++i) {
        if (world_vertices[i].x < min_x) {
            min_x = world_vertices[i].x;
        }
        if (world_vertices[i].x > max_x) {
            max_x = world_vertices[i].x;
        }
        if (world_vertices[i].y < min_y) {
            min_y = world_vertices[i].y;
        }
        if (world_vertices[i].y > max_y) {
            max_y = world_vertices[i].y;
        }
    }

    const double depths[BALL_ROOM_WALL_COUNT] = {
        -min_x,
        max_x - room_width_m,
        -min_y,
        max_y - room_height_m,
    };
    const BallCollisionVec2 normals[BALL_ROOM_WALL_COUNT] = {
        {-1.0, 0.0},
        {1.0, 0.0},
        {0.0, -1.0},
        {0.0, 1.0},
    };
    const double extrema[BALL_ROOM_WALL_COUNT] = {
        min_x,
        max_x,
        min_y,
        max_y,
    };
    int count = 0;
    for (int wall_index = 0; wall_index < BALL_ROOM_WALL_COUNT; ++wall_index) {
        if (depths[wall_index] < 0.0) {
            continue;
        }
        BallCollisionVec2 points[BALL_CONTACT_MAX_POINTS_2D];
        int point_count = 0;
        for (int i = 0; i < vertex_count && point_count < BALL_CONTACT_MAX_POINTS_2D; ++i) {
            const double coordinate =
                (wall_index == BALL_ROOM_WALL_LEFT || wall_index == BALL_ROOM_WALL_RIGHT)
                    ? world_vertices[i].x
                    : world_vertices[i].y;
            if (fabs(coordinate - extrema[wall_index]) > 1.0e-9) {
                continue;
            }
            points[point_count] = world_vertices[i];
            if (wall_index == BALL_ROOM_WALL_LEFT) {
                points[point_count].x = 0.0;
            } else if (wall_index == BALL_ROOM_WALL_RIGHT) {
                points[point_count].x = room_width_m;
            } else if (wall_index == BALL_ROOM_WALL_FLOOR) {
                points[point_count].y = 0.0;
            } else {
                points[point_count].y = room_height_m;
            }
            ++point_count;
        }
        if (point_count <= 0 ||
            count >= manifold_capacity ||
            !ball_contact_manifold_init(
                &out_manifolds[count],
                body->id,
                wall_body_id_base + wall_index,
                body->shape.kind,
                BALL_COLLISION_SHAPE_BOX,
                normals[wall_index],
                depths[wall_index],
                points,
                point_count)) {
            return -1;
        }
        ++count;
    }
    return count;
}

static int ball_rigid_random_scene_box_box_contact(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallContactManifold2D* out_manifold) {
    if (body_a == NULL ||
        body_b == NULL ||
        out_manifold == NULL ||
        body_a->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        body_b->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return -1;
    }

    const double half_width_sum = body_a->shape.data.box.half_width_m + body_b->shape.data.box.half_width_m;
    const double half_height_sum = body_a->shape.data.box.half_height_m + body_b->shape.data.box.half_height_m;
    const double delta_x = body_b->position_m.x - body_a->position_m.x;
    const double delta_y = body_b->position_m.y - body_a->position_m.y;
    const double overlap_x = half_width_sum - fabs(delta_x);
    const double overlap_y = half_height_sum - fabs(delta_y);
    if (overlap_x < 0.0 || overlap_y < 0.0) {
        return 0;
    }

    BallCollisionVec2 normal = ball_collision_vec2(0.0, 0.0);
    double depth = overlap_x;
    if (overlap_x <= overlap_y) {
        normal = ball_collision_vec2(delta_x >= 0.0 ? 1.0 : -1.0, 0.0);
    } else {
        depth = overlap_y;
        normal = ball_collision_vec2(0.0, delta_y >= 0.0 ? 1.0 : -1.0);
    }

    const BallCollisionVec2 contact_point = ball_collision_vec2(
        (body_a->position_m.x + body_b->position_m.x) * 0.5,
        (body_a->position_m.y + body_b->position_m.y) * 0.5);
    if (!ball_contact_manifold_init(
            out_manifold,
            body_a->id,
            body_b->id,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            normal,
            depth,
            &contact_point,
            1)) {
        return -1;
    }

    return 1;
}

static bool ball_rigid_random_scene_step_once(
    BallRigidRandomSceneStepSummary2D* summary,
    BallRigidBody2D* bodies,
    double dt_s,
    int* out_contact_count) {
    if (summary == NULL || bodies == NULL || dt_s <= 0.0 || out_contact_count == NULL) {
        return false;
    }

    const int body_count = summary->scene.body_count;
    const double gravity_y = summary->scene.config.gravity_y_mps2;
    int contact_count = 0;

    for (int i = 0; i < body_count; ++i) {
        bodies[i].velocity_mps.y += gravity_y * dt_s;
        bodies[i].position_m.x += bodies[i].velocity_mps.x * dt_s;
        bodies[i].position_m.y += bodies[i].velocity_mps.y * dt_s;
        bodies[i].angle_rad += bodies[i].angular_velocity_radps * dt_s;
    }

    for (int i = 0; i < body_count; ++i) {
        BallContactManifold2D wall_contacts[BALL_ROOM_WALL_COUNT];
        const int wall_contact_count = ball_rigid_random_scene_body_room_contacts(
            &bodies[i],
            BALL_RIGID_RANDOM_SCENE_WALL_BODY_ID_BASE,
            summary->scene.config.room_width_m,
            summary->scene.config.room_height_m,
            wall_contacts,
            BALL_ROOM_WALL_COUNT);
        if (wall_contact_count < 0) {
            return false;
        }
        for (int contact_index = 0; contact_index < wall_contact_count; ++contact_index) {
            if (!ball_rigid_random_scene_solve_wall_contact(
                    &bodies[i],
                    &wall_contacts[contact_index],
                    summary->scene.config.restitution,
                    summary->scene.config.friction,
                    summary)) {
                return false;
            }
            ++contact_count;
        }
    }

    for (int a = 0; a < body_count; ++a) {
        for (int b = a + 1; b < body_count; ++b) {
            BallContactManifold2D pair_contact;
            const int pair_contact_count = ball_rigid_random_scene_box_box_contact(
                &bodies[a],
                &bodies[b],
                &pair_contact);
            if (pair_contact_count < 0) {
                return false;
            }
            if (pair_contact_count > 0) {
                if (!ball_rigid_random_scene_solve_contact(
                        &bodies[a],
                        &bodies[b],
                        &pair_contact,
                        summary->scene.config.restitution,
                        summary->scene.config.friction,
                        summary)) {
                    return false;
                }
                ++contact_count;
            }
        }
    }

    *out_contact_count = contact_count;
    return true;
}

static bool ball_rigid_random_scene_runtime_to_step_summary(
    const BallRigidRandomSceneRuntime2D* runtime,
    BallRigidRandomSceneStepSummary2D* out_summary) {
    if (runtime == NULL || out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->scene = runtime->scene;
    out_summary->frame_count = runtime->frame_index;
    out_summary->sample_stride = BALL_RIGID_RANDOM_SCENE_STEP_SAMPLE_STRIDE;
    out_summary->frames_with_contacts = runtime->total_contacts_solved > 0 ? 1 : 0;
    out_summary->max_contacts_per_frame = runtime->last_contact_count;
    out_summary->final_contact_count = runtime->last_contact_count;
    out_summary->escaped_body_count = runtime->escaped_body_count;
    out_summary->invalid_number_count = runtime->invalid_number_count;
    out_summary->total_contacts_solved = runtime->total_contacts_solved;
    out_summary->max_overlap_m = runtime->max_overlap_m;
    out_summary->total_normal_impulse_kg_mps = runtime->total_normal_impulse_kg_mps;
    out_summary->total_correction_depth_m = runtime->total_correction_depth_m;
    out_summary->contact_world_ccd_pair_candidate_count = runtime->contact_world_ccd_pair_candidate_count;
    out_summary->contact_world_ccd_pair_discrete_miss_count = runtime->contact_world_ccd_pair_discrete_miss_count;
    out_summary->contact_world_ccd_pair_toi_contact_count = runtime->contact_world_ccd_pair_toi_contact_count;
    out_summary->contact_world_ccd_pair_solver_contact_count = runtime->contact_world_ccd_pair_solver_contact_count;
    out_summary->contact_world_ccd_pair_frame_count = runtime->contact_world_ccd_pair_frame_count;
    out_summary->contact_world_ccd_pair_proxy_box_contact_count =
        runtime->contact_world_ccd_pair_proxy_box_contact_count;
    out_summary->contact_world_ccd_pair_exact_polygon_contact_count =
        runtime->contact_world_ccd_pair_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_rotated_exact_polygon_contact_count =
        runtime->contact_world_ccd_pair_rotated_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count =
        runtime->contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_compound_exact_polygon_contact_count =
        runtime->contact_world_ccd_pair_compound_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_compound_part_test_count =
        runtime->contact_world_ccd_pair_compound_part_test_count;
    out_summary->contact_world_ccd_pair_compound_part_contact_count =
        runtime->contact_world_ccd_pair_compound_part_contact_count;
    out_summary->contact_world_ccd_pair_compound_stored_contact_count =
        runtime->contact_world_ccd_pair_compound_stored_contact_count;
    out_summary->contact_world_ccd_pair_compound_reduced_contact_count =
        runtime->contact_world_ccd_pair_compound_reduced_contact_count;
    out_summary->contact_world_ccd_pair_compound_pending_count =
        runtime->contact_world_ccd_pair_compound_pending_count;
    out_summary->risk_frame_count = runtime->risk_frame_count;
    out_summary->medium_risk_frame_count = runtime->medium_risk_frame_count;
    out_summary->high_risk_frame_count = runtime->high_risk_frame_count;
    out_summary->worst_risk_frame = runtime->worst_risk_frame;
    return true;
}

bool ball_rigid_random_scene_runtime_integrate_dt(
    BallRigidRandomSceneRuntime2D* runtime,
    double dt_s,
    int* out_contact_count) {
    if (runtime == NULL || runtime->scene.body_count <= 0 || dt_s <= 0.0 || out_contact_count == NULL) {
        return false;
    }

    BallRigidRandomSceneStepSummary2D summary;
    if (!ball_rigid_random_scene_runtime_to_step_summary(runtime, &summary)) {
        return false;
    }

    int contact_count = 0;
    if (!ball_rigid_random_scene_step_once(&summary, runtime->bodies, dt_s, &contact_count)) {
        return false;
    }

    runtime->last_contact_count = contact_count;
    runtime->total_contacts_solved = summary.total_contacts_solved;
    runtime->max_overlap_m = summary.max_overlap_m;
    runtime->total_normal_impulse_kg_mps = summary.total_normal_impulse_kg_mps;
    runtime->total_correction_depth_m = summary.total_correction_depth_m;
    runtime->escaped_body_count = ball_rigid_random_scene_count_escaped_bodies(
        runtime->bodies,
        runtime->scene.body_count,
        runtime->scene.config.room_width_m,
        runtime->scene.config.room_height_m);
    runtime->invalid_number_count = ball_rigid_random_scene_count_invalid_bodies(
        runtime->bodies,
        runtime->scene.body_count);
    *out_contact_count = contact_count;
    return runtime->invalid_number_count == 0;
}

bool ball_rigid_random_scene_runtime_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneRuntime2D* out_runtime) {
    if (config == NULL || out_runtime == NULL) {
        return false;
    }

    memset(out_runtime, 0, sizeof(*out_runtime));
    if (!ball_rigid_random_scene_init(config, &out_runtime->scene)) {
        return false;
    }

    for (int i = 0; i < out_runtime->scene.body_count; ++i) {
        if (!ball_rigid_random_scene_proxy_body_from_descriptor(
                &out_runtime->scene.config,
                &out_runtime->scene.bodies[i],
                &out_runtime->bodies[i])) {
            return false;
        }
    }

    return true;
}

bool ball_rigid_random_scene_runtime_step(BallRigidRandomSceneRuntime2D* runtime) {
    if (runtime == NULL || runtime->scene.body_count <= 0) {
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

    int contact_count = 0;
    if (!ball_rigid_random_scene_runtime_integrate_dt(
            runtime,
            runtime->scene.config.fixed_dt_s,
            &contact_count)) {
        return false;
    }

    runtime->frame_index += 1;
    runtime->last_contact_count = contact_count;
    return runtime->invalid_number_count == 0;
}

bool ball_rigid_random_scene_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomScene2D* out_scene) {
    if (config == NULL ||
        out_scene == NULL ||
        !ball_rigid_random_scene_profile_valid(config->profile_name) ||
        config->body_count_min < 1 ||
        config->body_count_max < config->body_count_min ||
        config->body_count_max > BALL_RIGID_RANDOM_SCENE_MAX_BODIES ||
        config->room_width_m <= 0.0 ||
        config->room_height_m <= 0.0 ||
        config->fixed_dt_s <= 0.0 ||
        config->density_kg_per_m2 <= 0.0 ||
        config->restitution < 0.0 ||
        config->friction < 0.0) {
        return false;
    }

    memset(out_scene, 0, sizeof(*out_scene));
    out_scene->config = *config;
    if (!ball_rigid_world_init(&out_scene->world, BALL_RIGID_WORLD_MAX_BODIES)) {
        return false;
    }

    uint32_t rng_state = ball_rigid_random_scene_seed_state(config->seed);
    const int body_count = ball_rigid_random_scene_int_range(&rng_state, config->body_count_min, config->body_count_max);
    for (int i = 0; i < body_count; ++i) {
        const bool make_compound = (i % 2) == 0;
        BallRigidRandomSceneBodyDescriptor2D descriptor = {0};
        BallCollisionShape2D world_shape = {0};
        BallCollisionAabb2D local_aabb = {0};
        double mass = 0.0;
        double inertia = 0.0;
        int polygon_vertices = 0;
        int compound_parts = 0;

        descriptor.body_id = BALL_RIGID_RANDOM_SCENE_BODY_ID_BASE + i;
        descriptor.position_m = ball_collision_vec2(
            ball_rigid_random_scene_range(&rng_state, 0.9, config->room_width_m - 0.9),
            ball_rigid_random_scene_range(&rng_state, 1.1, config->room_height_m - 0.9));
        descriptor.velocity_mps = ball_collision_vec2(
            ball_rigid_random_scene_range(&rng_state, -1.2, 1.2),
            ball_rigid_random_scene_range(&rng_state, -0.8, 1.0));
        descriptor.angle_rad = ball_rigid_random_scene_range(&rng_state, -0.65, 0.65);
        descriptor.angular_velocity_radps = ball_rigid_random_scene_range(&rng_state, -1.4, 1.4);
        descriptor.inverse_mass = 0.0;
        descriptor.inverse_inertia = 0.0;
        descriptor.exact_compound_index = -1;

        if (make_compound && out_scene->compound_body_count < BALL_RIGID_RANDOM_SCENE_MAX_COMPOUNDS) {
            compound_parts = ball_rigid_random_scene_int_range(&rng_state, 2, 3);
            const int compound_index = out_scene->compound_body_count;
            if (!ball_rigid_random_scene_compound_proxy_shape(
                    &rng_state,
                    compound_parts,
                    config->density_kg_per_m2,
                    &out_scene->compounds[compound_index],
                    &world_shape,
                    &local_aabb,
                    &descriptor.local_center_of_mass_m,
                    &mass,
                    &inertia)) {
                return false;
            }
            descriptor.role = "generated_compound";
            descriptor.fixture_label = "random_compound";
            descriptor.shape_family = "generated_compound";
            descriptor.compound_part_count = compound_parts;
            descriptor.polygon_vertex_count = 0;
            descriptor.exact_compound_index = compound_index;
        } else {
            polygon_vertices = ball_rigid_random_scene_int_range(&rng_state, 4, 7);
            if (!ball_rigid_random_scene_polygon_shape(&rng_state, polygon_vertices, &world_shape) ||
                !ball_collision_shape_aabb(&world_shape, &local_aabb)) {
                return false;
            }
            mass = ball_collision_aabb_width(&local_aabb) * ball_collision_aabb_height(&local_aabb) * config->density_kg_per_m2;
            inertia = ball_rigid_body_compute_shape_inertia(mass, &world_shape);
            descriptor.role = "convex_polygon";
            descriptor.fixture_label = "random_polygon";
            descriptor.shape_family = "convex_polygon";
            descriptor.local_center_of_mass_m = ball_collision_vec2(0.0, 0.0);
            descriptor.compound_part_count = 0;
            descriptor.polygon_vertex_count = polygon_vertices;
            descriptor.exact_convex_shape = world_shape;
            descriptor.exact_convex_available = 1;
        }

        if (mass <= 0.0 || inertia <= 0.0) {
            return false;
        }
        descriptor.world_shape_kind = world_shape.kind;
        descriptor.local_aabb = local_aabb;
        descriptor.mass_kg = mass;
        descriptor.inverse_mass = 1.0 / mass;
        descriptor.inertia_kg_m2 = inertia;
        descriptor.inverse_inertia = 1.0 / inertia;

        if (!ball_rigid_random_scene_store_body(out_scene, i, &descriptor, &world_shape)) {
            return false;
        }
    }

    out_scene->generator_final_state = (uint64_t)rng_state;
    return true;
}

bool ball_rigid_random_scene_step_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneStepSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    if (!ball_rigid_random_scene_init(config, &out_summary->scene)) {
        return false;
    }
    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->sample_stride = BALL_RIGID_RANDOM_SCENE_STEP_SAMPLE_STRIDE;

    BallRigidRandomSceneRuntime2D runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &runtime)) {
        return false;
    }

    ball_rigid_random_scene_compute_energy(
        runtime.bodies,
        runtime.scene.body_count,
        &out_summary->kinetic_energy_initial_j);
    ball_rigid_random_scene_capture_sample(out_summary, runtime.bodies, 0, 0);
    BallRigidRandomSceneRiskFrame2D initial_risk_frame;
    if (!ball_rigid_random_scene_risk_frame_init(
            &runtime.scene,
            runtime.bodies,
            runtime.scene.body_count,
            0,
            &initial_risk_frame)) {
        return false;
    }
    ball_rigid_random_scene_capture_trace_frame(out_summary, &runtime, &initial_risk_frame, 0, 0);

    int final_contact_count = 0;
    for (int frame = 1; frame <= out_summary->frame_count; ++frame) {
        if (!ball_rigid_contact_world_runtime_step_random_scene(&runtime)) {
            return false;
        }
        const int contact_count = runtime.last_contact_count;
        if (contact_count > 0) {
            ++out_summary->frames_with_contacts;
        }
        if (contact_count > out_summary->max_contacts_per_frame) {
            out_summary->max_contacts_per_frame = contact_count;
        }
        final_contact_count = contact_count;
        if ((frame % out_summary->sample_stride) == 0) {
            ball_rigid_random_scene_capture_sample(out_summary, runtime.bodies, frame, contact_count);
            ball_rigid_random_scene_capture_trace_frame(
                out_summary,
                &runtime,
                &runtime.current_risk_frame,
                frame,
                contact_count);
        }
    }

    out_summary->final_contact_count = final_contact_count;
    out_summary->total_contacts_solved = runtime.total_contacts_solved;
    out_summary->max_overlap_m = runtime.max_overlap_m;
    out_summary->total_normal_impulse_kg_mps = runtime.total_normal_impulse_kg_mps;
    out_summary->total_correction_depth_m = runtime.total_correction_depth_m;
    out_summary->contact_world_ccd_pair_candidate_count = runtime.contact_world_ccd_pair_candidate_count;
    out_summary->contact_world_ccd_pair_discrete_miss_count = runtime.contact_world_ccd_pair_discrete_miss_count;
    out_summary->contact_world_ccd_pair_toi_contact_count = runtime.contact_world_ccd_pair_toi_contact_count;
    out_summary->contact_world_ccd_pair_solver_contact_count = runtime.contact_world_ccd_pair_solver_contact_count;
    out_summary->contact_world_ccd_pair_frame_count = runtime.contact_world_ccd_pair_frame_count;
    out_summary->contact_world_ccd_pair_proxy_box_contact_count =
        runtime.contact_world_ccd_pair_proxy_box_contact_count;
    out_summary->contact_world_ccd_pair_exact_polygon_contact_count =
        runtime.contact_world_ccd_pair_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_rotated_exact_polygon_contact_count =
        runtime.contact_world_ccd_pair_rotated_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count =
        runtime.contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_compound_exact_polygon_contact_count =
        runtime.contact_world_ccd_pair_compound_exact_polygon_contact_count;
    out_summary->contact_world_ccd_pair_compound_part_test_count =
        runtime.contact_world_ccd_pair_compound_part_test_count;
    out_summary->contact_world_ccd_pair_compound_part_contact_count =
        runtime.contact_world_ccd_pair_compound_part_contact_count;
    out_summary->contact_world_ccd_pair_compound_stored_contact_count =
        runtime.contact_world_ccd_pair_compound_stored_contact_count;
    out_summary->contact_world_ccd_pair_compound_reduced_contact_count =
        runtime.contact_world_ccd_pair_compound_reduced_contact_count;
    out_summary->contact_world_ccd_pair_compound_pending_count =
        runtime.contact_world_ccd_pair_compound_pending_count;
    out_summary->escaped_body_count = runtime.escaped_body_count;
    out_summary->invalid_number_count = runtime.invalid_number_count;
    out_summary->risk_frame_count = runtime.risk_frame_count;
    out_summary->medium_risk_frame_count = runtime.medium_risk_frame_count;
    out_summary->high_risk_frame_count = runtime.high_risk_frame_count;
    out_summary->worst_risk_frame = runtime.worst_risk_frame;
    ball_rigid_random_scene_compute_energy(
        runtime.bodies,
        runtime.scene.body_count,
        &out_summary->kinetic_energy_final_j);
    out_summary->kinetic_energy_ratio = out_summary->kinetic_energy_initial_j > 0.0
        ? out_summary->kinetic_energy_final_j / out_summary->kinetic_energy_initial_j
        : 0.0;

    return true;
}
