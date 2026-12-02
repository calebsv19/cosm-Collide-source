#include "physics/rigid3d/rigid_convex_multibody_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    MULTIBODY_SCENARIO_COUNT = 3,
    MULTIBODY_SCALE_COUNT = 3,
    MULTIBODY_ORDER_COUNT = 2,
    MULTIBODY_FRAMES_PER_RUN = 360,
    MULTIBODY_MAX_BODIES = 6,
    MULTIBODY_STACK = 0,
    MULTIBODY_CORNER = 1,
    MULTIBODY_CASCADE = 2
};

static const double MULTIBODY_DT_S = 1.0 / 240.0;
static const double MULTIBODY_SCALES[MULTIBODY_SCALE_COUNT] = {0.25, 1.0, 4.0};

typedef struct MultibodyBody {
    BallRigidBody3D body;
    const BallCollisionConvexHull3D* hull;
} MultibodyBody;

typedef struct MultibodyScene {
    int scenario;
    int scale_index;
    int order;
    double scale;
    bool z_up;
    BallCollisionVec3 gravity_mps2;
    double horizontal_bound_m;
    int body_count;
    int dynamic_count;
    int wall_body_id;
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    MultibodyBody bodies[MULTIBODY_MAX_BODIES];
    BallRigid3DConvexConstraintWorld world;
    BallRigid3DConvexWorldConfig config;
    double initial_energy;
    int simultaneous_frames;
    int anchored_frames;
    int dynamic_pair_frames;
    int warm_frames;
    int wall_contact_frames;
    int high_degree_frames;
    int maximum_constraints;
    double maximum_terminal_horizontal_speed_mps;
} MultibodyScene;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 value, double factor) {
    return ball_collision_geometry_vec3_scale(value, factor);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static BallCollisionVec3 map_half(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, value.z, value.y);
}

static double length_vec(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!(norm > 0.0) || !isfinite(norm))
        return ball_collision_vec3(NAN, NAN, NAN);
    const BallCollisionQuat3D n = {q.w/norm, q.x/norm, q.y/norm, q.z/norm};
    const BallCollisionQuat3D p = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(n, p), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static void update_max(double* value, double candidate) {
    if (isfinite(candidate) && candidate > *value) *value = candidate;
}

static void record_failure(
    BallRigid3DConvexMultibodyAuditSummary* summary,
    BallRigid3DConvexMultibodyAuditFailureStage stage,
    int scenario,
    int scale_index,
    int order,
    int frame,
    BallRigid3DConvexWorldFailureKind world_failure) {
    ++summary->failures;
    if (summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_scenario = scenario;
        summary->first_failure_scale = scale_index;
        summary->first_failure_order = order;
        summary->first_failure_frame = frame;
        summary->first_world_failure = world_failure;
    }
}

static bool scaled_hull(
    const BallCollisionConvexHull3D* source,
    double scale,
    const char* name,
    BallCollisionConvexHull3D* out) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    if (source == NULL || out == NULL) return false;
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scale_vec(source->local_vertices[i], scale);
    return ball_collision_convex_hull_3d_init(
        out, name, vertices, source->vertex_count,
        source->faces, source->face_count);
}

static bool map_hull(BallCollisionConvexHull3D* hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    for (int i = 0; i < hull->vertex_count; ++i)
        vertices[i] = map_vec(hull->local_vertices[i]);
    for (int i = 0; i < hull->face_count; ++i) {
        faces[i] = hull->faces[i];
        faces[i].outward_normal = map_vec(faces[i].outward_normal);
    }
    BallCollisionConvexHull3D mapped;
    if (!ball_collision_convex_hull_3d_init(&mapped, hull->name, vertices,
            hull->vertex_count, faces, hull->face_count)) return false;
    *hull = mapped;
    return true;
}

static bool scene_hulls_init(MultibodyScene* scene) {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    return scene != NULL &&
        ball_collision_convex_hull_3d_wedge_fixture(&wedge) &&
        ball_collision_convex_hull_3d_beveled_box_fixture(&beveled) &&
        (!scene->z_up || (map_hull(&wedge) && map_hull(&beveled))) &&
        scaled_hull(&wedge, scene->scale, "multibody_wedge_v1", &scene->wedge) &&
        scaled_hull(&beveled, scene->scale, "multibody_beveled_v1", &scene->beveled);
}

static bool dynamic_body_init(
    MultibodyScene* scene,
    int body_index,
    int kind,
    BallCollisionVec3 velocity) {
    if (scene == NULL || body_index < 0 || body_index >= MULTIBODY_MAX_BODIES)
        return false;
    const int id = 5100 + scene->scenario * 100 + body_index;
    const double s = scene->scale;
    if (scene->z_up) velocity = map_vec(velocity);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.02, 0.72);
    MultibodyBody* out = &scene->bodies[body_index];
    memset(out, 0, sizeof(*out));
    if (kind == 0) {
        return ball_rigid_body_init_dynamic_3d(&out->body, id,
            ball_collision_shape_3d_sphere(0.35*s),
            ball_collision_vec3(0.0, 0.0, 0.0), velocity, 1.0, material);
    }
    if (kind == 1) {
        BallCollisionVec3 half_extents = ball_collision_vec3(0.38*s, 0.36*s, 0.34*s);
        if (scene->z_up) half_extents = map_half(half_extents);
        return ball_rigid_body_init_dynamic_3d(&out->body, id,
            ball_collision_shape_3d_box(half_extents),
            ball_collision_vec3(0.0, 0.0, 0.0), velocity, 1.0, material);
    }
    const BallCollisionConvexHull3D* hull = kind == 2 ? &scene->wedge : &scene->beveled;
    BallRigid3DConvexBody convex;
    if (!ball_rigid3d_convex_body_init_dynamic(&convex, id, hull,
            ball_collision_vec3(0.0, 0.0, 0.0), velocity, 1.0, material))
        return false;
    out->body = convex.body;
    out->hull = hull;
    return true;
}

static bool static_box_init(
    MultibodyScene* scene,
    int body_index,
    BallCollisionVec3 half_extents,
    BallCollisionVec3 center) {
    if (scene == NULL || body_index < 0 || body_index >= MULTIBODY_MAX_BODIES)
        return false;
    MultibodyBody* out = &scene->bodies[body_index];
    memset(out, 0, sizeof(*out));
    if (scene->z_up) {
        half_extents = map_half(half_extents);
        center = map_vec(center);
    }
    return ball_rigid_body_init_static_3d(&out->body,
        5100 + scene->scenario * 100 + body_index,
        ball_collision_shape_3d_box(half_extents), center,
        ball_collision_quat3d_identity(), ball_rigid_body_material_3d(0.0, 0.82));
}

static bool body_shape(const MultibodyBody* body, BallGjkShape3D* out) {
    if (body == NULL || out == NULL || !ball_rigid_body_validate_3d(&body->body))
        return false;
    if (body->hull != NULL) {
        const BallCollisionVec3 origin = sub(body->body.position_m,
            quat_rotate(body->body.orientation, body->hull->local_centroid_m));
        *out = ball_gjk_shape_3d_hull(body->hull, origin, body->body.orientation);
    } else if (body->body.shape.kind == BALL_COLLISION_SHAPE_3D_SPHERE) {
        *out = ball_gjk_shape_3d_sphere(body->body.position_m,
            body->body.shape.data.sphere.radius_m);
    } else {
        *out = ball_gjk_shape_3d_box(body->body.position_m,
            body->body.orientation, body->body.shape.data.box.half_extents_m);
    }
    return ball_gjk_shape_3d_validate(out);
}

static bool body_aabb(const MultibodyBody* body, BallCollisionAabb3D* out) {
    BallGjkShape3D shape;
    return body_shape(body, &shape) &&
        ball_collision_convex_broadphase_3d_shape_aabb(&shape, 0.0, out);
}

static bool set_body_bottom(MultibodyScene* scene, MultibodyBody* body,
    double target_up) {
    BallCollisionAabb3D bounds;
    if (!body_aabb(body, &bounds)) return false;
    if (scene->z_up) body->body.position_m.z += target_up - bounds.min_m.z;
    else body->body.position_m.y += target_up - bounds.min_m.y;
    return body_aabb(body, &bounds);
}

static bool set_body_min_x(MultibodyBody* body, double target_x) {
    BallCollisionAabb3D bounds;
    if (!body_aabb(body, &bounds)) return false;
    body->body.position_m.x += target_x - bounds.min_m.x;
    return body_aabb(body, &bounds);
}

static bool place_right_of(
    const MultibodyBody* left,
    MultibodyBody* right,
    double separation) {
    BallCollisionAabb3D left_bounds;
    BallCollisionAabb3D right_bounds;
    if (!body_aabb(left, &left_bounds) || !body_aabb(right, &right_bounds))
        return false;
    right->body.position_m.x +=
        left_bounds.max_m.x + separation - right_bounds.min_m.x;
    return true;
}

static bool place_above(
    const MultibodyScene* scene,
    const MultibodyBody* lower,
    MultibodyBody* upper,
    double separation) {
    BallCollisionAabb3D lower_bounds;
    BallCollisionAabb3D upper_bounds;
    if (!body_aabb(lower, &lower_bounds) || !body_aabb(upper, &upper_bounds))
        return false;
    if (scene->z_up) upper->body.position_m.z +=
        lower_bounds.max_m.z + separation - upper_bounds.min_m.z;
    else upper->body.position_m.y +=
        lower_bounds.max_m.y + separation - upper_bounds.min_m.y;
    return true;
}

static bool integrate_body(BallRigidBody3D* body, double dt_s,
    BallCollisionVec3 gravity_mps2) {
    if (body == NULL || body->is_static || !ball_rigid_body_validate_3d(body))
        return false;
    body->velocity_mps = add(body->velocity_mps,
        scale_vec(gravity_mps2, dt_s));
    body->position_m = add(body->position_m, scale_vec(body->velocity_mps, dt_s));
    const double angular_speed = length_vec(body->angular_velocity_radps);
    if (angular_speed > 0.0) {
        const double half = 0.5 * angular_speed * dt_s;
        const double factor = sin(half) / angular_speed;
        const BallCollisionQuat3D delta = {
            cos(half), body->angular_velocity_radps.x*factor,
            body->angular_velocity_radps.y*factor,
            body->angular_velocity_radps.z*factor};
        const BallCollisionQuat3D q = quat_mul(delta, body->orientation);
        const double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
        if (!(norm > 0.0) || !isfinite(norm)) return false;
        body->orientation = (BallCollisionQuat3D){
            q.w/norm, q.x/norm, q.y/norm, q.z/norm};
    }
    return ball_rigid_body_validate_3d(body);
}

static double body_energy(const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2) {
    if (body->is_static) return 0.0;
    const BallCollisionQuat3D inverse = {
        body->orientation.w, -body->orientation.x,
        -body->orientation.y, -body->orientation.z};
    const BallCollisionVec3 local_angular =
        quat_rotate(inverse, body->angular_velocity_radps);
    const double linear = 0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps, body->velocity_mps);
    const double angular = 0.5 * (
        body->inertia_kg_m2.x*local_angular.x*local_angular.x +
        body->inertia_kg_m2.y*local_angular.y*local_angular.y +
        body->inertia_kg_m2.z*local_angular.z*local_angular.z);
    return linear + angular - body->mass_kg *
        ball_collision_geometry_vec3_dot(gravity_mps2, body->position_m);
}

static double scene_energy(const MultibodyScene* scene) {
    double energy = 0.0;
    for (int i = 0; i < scene->body_count; ++i)
        energy += body_energy(&scene->bodies[i].body, scene->gravity_mps2);
    return energy;
}

static bool scene_add_world_bodies(MultibodyScene* scene) {
    ball_rigid3d_convex_constraint_world_init(&scene->world);
    if (scene->order == 0) {
        for (int i = 0; i < scene->body_count; ++i)
            if (!ball_rigid3d_convex_constraint_world_add_body(
                    &scene->world, &scene->bodies[i].body, scene->bodies[i].hull))
                return false;
    } else {
        for (int i = scene->body_count - 1; i >= 0; --i)
            if (!ball_rigid3d_convex_constraint_world_add_body(
                    &scene->world, &scene->bodies[i].body, scene->bodies[i].hull))
                return false;
    }
    return ball_rigid3d_convex_constraint_world_validate(&scene->world);
}

static bool scene_init(
    int scenario,
    int scale_index,
    int order,
    bool z_up,
    MultibodyScene* out) {
    if (out == NULL || scenario < 0 || scenario >= MULTIBODY_SCENARIO_COUNT ||
        scale_index < 0 || scale_index >= MULTIBODY_SCALE_COUNT ||
        order < 0 || order >= MULTIBODY_ORDER_COUNT) return false;
    MultibodyScene scene = {
        .scenario = scenario,
        .scale_index = scale_index,
        .order = order,
        .z_up = z_up,
        .scale = MULTIBODY_SCALES[scale_index],
        .gravity_mps2 = z_up
            ? (BallCollisionVec3){0.0, 0.0, -9.81 * MULTIBODY_SCALES[scale_index]}
            : (BallCollisionVec3){0.0, -9.81 * MULTIBODY_SCALES[scale_index], 0.0},
        .horizontal_bound_m = 8.0 * MULTIBODY_SCALES[scale_index],
        .wall_body_id = -1
    };
    if (!scene_hulls_init(&scene)) return false;
    const double s = scene.scale;
    const double overlap = -0.002*s;
    if (scenario == MULTIBODY_STACK) {
        scene.body_count = 4;
        scene.dynamic_count = 3;
        if (!static_box_init(&scene, 0, ball_collision_vec3(3.0*s, 0.2*s, 3.0*s),
                ball_collision_vec3(0.0, -0.2*s, 0.0)) ||
            !dynamic_body_init(&scene, 1, 1, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 2, 3, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 3, 1, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !set_body_bottom(&scene, &scene.bodies[1], overlap) ||
            !place_above(&scene, &scene.bodies[1], &scene.bodies[2], overlap) ||
            !place_above(&scene, &scene.bodies[2], &scene.bodies[3], overlap)) return false;
    } else if (scenario == MULTIBODY_CORNER) {
        scene.body_count = 5;
        scene.dynamic_count = 3;
        if (!static_box_init(&scene, 0, ball_collision_vec3(3.0*s, 0.2*s, 3.0*s),
                ball_collision_vec3(0.0, -0.2*s, 0.0)) ||
            !static_box_init(&scene, 1, ball_collision_vec3(0.2*s, 2.0*s, 3.0*s),
                ball_collision_vec3(-0.2*s, 2.0*s, 0.0)) ||
            !dynamic_body_init(&scene, 2, 0, ball_collision_vec3(-0.05*s, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 3, 1, ball_collision_vec3(-0.35*s, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 4, 2, ball_collision_vec3(-0.65*s, 0.0, 0.0)) ||
            !set_body_bottom(&scene, &scene.bodies[2], overlap) ||
            !set_body_bottom(&scene, &scene.bodies[3], overlap) ||
            !set_body_bottom(&scene, &scene.bodies[4], overlap) ||
            !set_body_min_x(&scene.bodies[2], overlap) ||
            !place_right_of(&scene.bodies[2], &scene.bodies[3], overlap) ||
            !place_right_of(&scene.bodies[3], &scene.bodies[4], overlap)) return false;
        scene.wall_body_id = scene.bodies[1].body.id;
    } else {
        scene.body_count = 6;
        scene.dynamic_count = 5;
        if (!static_box_init(&scene, 0, ball_collision_vec3(5.0*s, 0.2*s, 3.0*s),
                ball_collision_vec3(0.0, -0.2*s, 0.0)) ||
            !dynamic_body_init(&scene, 1, 0, ball_collision_vec3(2.0*s, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 2, 0, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 3, 0, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 4, 0, ball_collision_vec3(0.0, 0.0, 0.0)) ||
            !dynamic_body_init(&scene, 5, 0, ball_collision_vec3(0.0, 0.0, 0.0)))
            return false;
        scene.bodies[0].body.material.friction = 0.08;
        for (int i = 1; i < scene.body_count; ++i) {
            scene.bodies[i].body.material.friction = 0.08;
            scene.bodies[i].body.material.restitution = 0.15;
        }
        for (int i = 1; i < scene.body_count; ++i)
            if (!set_body_bottom(&scene, &scene.bodies[i], overlap)) return false;
        if (!set_body_min_x(&scene.bodies[2], -0.25*s) ||
            !place_right_of(&scene.bodies[2], &scene.bodies[3], overlap) ||
            !place_right_of(&scene.bodies[3], &scene.bodies[4], overlap) ||
            !place_right_of(&scene.bodies[4], &scene.bodies[5], overlap)) return false;
        BallCollisionAabb3D incoming;
        BallCollisionAabb3D target;
        if (!body_aabb(&scene.bodies[1], &incoming) ||
            !body_aabb(&scene.bodies[2], &target)) return false;
        scene.bodies[1].body.position_m.x +=
            target.min_m.x - 0.20*s - incoming.max_m.x;
    }
    scene.config = ball_rigid3d_convex_constraint_world_default_config();
    scene.config.minimum_penetration_depth_m *= s;
    scene.config.broadphase_aabb_padding_m *= s;
    scene.config.pair_solver.position_slop_m *= s;
    scene.config.pair_solver.max_position_correction_m *= s;
    *out = scene;
    for (int i = 0; i < out->body_count; ++i) {
        if (scene.bodies[i].hull == &scene.wedge)
            out->bodies[i].hull = &out->wedge;
        else if (scene.bodies[i].hull == &scene.beveled)
            out->bodies[i].hull = &out->beveled;
    }
    if (!scene_add_world_bodies(out)) return false;
    out->initial_energy = scene_energy(out);
    if (!(out->initial_energy > 0.0) || !isfinite(out->initial_energy)) return false;
    return true;
}

static bool result_has_dynamic_pair(
    const BallRigid3DConvexConstraintWorld* world) {
    for (int i = 0; i < world->constraint_count; ++i) {
        const BallRigid3DConvexWorldConstraint* constraint = &world->constraints[i];
        if (!world->bodies[constraint->body_a_index].body->is_static &&
            !world->bodies[constraint->body_b_index].body->is_static) return true;
    }
    return false;
}

static bool result_has_body_id(
    const BallRigid3DConvexConstraintWorld* world,
    int body_id) {
    for (int i = 0; i < world->constraint_count; ++i) {
        const BallRigid3DConvexWorldConstraint* constraint = &world->constraints[i];
        if (world->bodies[constraint->body_a_index].body->id == body_id ||
            world->bodies[constraint->body_b_index].body->id == body_id) return true;
    }
    return false;
}

static bool world_ref_shape(
    const BallRigid3DConvexWorldBodyRef* ref,
    BallGjkShape3D* out) {
    MultibodyBody body = {.body = *ref->body, .hull = ref->hull};
    return body_shape(&body, out);
}

static void record_residuals(
    MultibodyScene* scene,
    BallRigid3DConvexMultibodyAuditSummary* summary,
    int frame,
    int pair_count,
    const int* body_a_indices,
    const int* body_b_indices) {
    for (int i = 0; i < pair_count; ++i) {
        BallGjkShape3D shape_a;
        BallGjkShape3D shape_b;
        BallConvexPenetrationResult3D penetration;
        ++summary->residual_penetration_checks;
        if (!world_ref_shape(&scene->world.bodies[body_a_indices[i]], &shape_a) ||
            !world_ref_shape(&scene->world.bodies[body_b_indices[i]], &shape_b) ||
            !ball_convex_penetration_3d(&shape_a, &shape_b, 128, &penetration)) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_RESIDUAL_PENETRATION,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
            continue;
        }
        const double residual = penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP
            ? penetration.penetration_depth_m : 0.0;
        update_max(&summary->maximum_residual_penetration_m, residual);
        if (!isfinite(residual) || residual > 0.12*scene->scale)
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_RESIDUAL_PENETRATION,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
    }
}

static bool record_scene_state(
    MultibodyScene* scene,
    BallRigid3DConvexMultibodyAuditSummary* summary,
    int frame) {
    for (int i = 0; i < scene->body_count; ++i) {
        BallRigidBody3D* body = &scene->bodies[i].body;
        if (body->is_static) continue;
        ++summary->finite_state_checks;
        if (!ball_rigid_body_validate_3d(body) ||
            !isfinite(body->position_m.x) || !isfinite(body->position_m.y) ||
            !isfinite(body->position_m.z) || !isfinite(body->velocity_mps.x) ||
            !isfinite(body->velocity_mps.y) || !isfinite(body->velocity_mps.z) ||
            !isfinite(body->angular_velocity_radps.x) ||
            !isfinite(body->angular_velocity_radps.y) ||
            !isfinite(body->angular_velocity_radps.z)) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_BODY_STATE,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
            return false;
        }
        update_max(&summary->maximum_linear_speed_mps, length_vec(body->velocity_mps));
        update_max(&summary->maximum_angular_speed_radps,
            length_vec(body->angular_velocity_radps));
        BallCollisionAabb3D bounds;
        ++summary->containment_checks;
        if (!body_aabb(&scene->bodies[i], &bounds)) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTAINMENT,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
            return false;
        }
        const double floor_margin = scene->z_up ? bounds.min_m.z : bounds.min_m.y;
        if (floor_margin < summary->minimum_floor_margin_m)
            summary->minimum_floor_margin_m = floor_margin;
        if (scene->scenario == MULTIBODY_CORNER &&
            bounds.min_m.x < summary->minimum_wall_margin_m)
            summary->minimum_wall_margin_m = bounds.min_m.x;
        const double transverse = scene->z_up
            ? body->position_m.y : body->position_m.z;
        if (floor_margin < -0.12*scene->scale ||
            fabs(body->position_m.x) > scene->horizontal_bound_m ||
            fabs(transverse) > scene->horizontal_bound_m ||
            (scene->scenario == MULTIBODY_CORNER && bounds.min_m.x < -0.12*scene->scale))
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTAINMENT,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
    }
    const double ratio = scene_energy(scene) / scene->initial_energy;
    ++summary->energy_checks;
    update_max(&summary->maximum_energy_ratio, ratio);
    if (!isfinite(ratio) || ratio > 1.10)
        record_failure(summary,
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ENERGY,
            scene->scenario, scene->scale_index, scene->order, frame,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
    return true;
}

static bool scene_step(
    MultibodyScene* scene,
    int frame,
    BallRigid3DConvexMultibodyAuditSummary* summary,
    BallRigid3DConvexWorldResult* out_result) {
    for (int i = 0; i < scene->body_count; ++i) {
        if (scene->bodies[i].body.is_static) continue;
        if (!integrate_body(&scene->bodies[i].body,
                MULTIBODY_DT_S, scene->gravity_mps2)) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_INTEGRATION,
                scene->scenario, scene->scale_index, scene->order, frame,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
            return false;
        }
    }
    if (!ball_rigid3d_convex_constraint_world_prepare(
            &scene->world, (unsigned long)frame, &scene->config)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_WORLD,
            scene->scenario, scene->scale_index, scene->order, frame,
            scene->world.last_result.failure_kind);
        return false;
    }
    const int pair_count = scene->world.constraint_count;
    int body_a_indices[BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS];
    int body_b_indices[BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS];
    for (int i = 0; i < pair_count; ++i) {
        body_a_indices[i] = scene->world.constraints[i].body_a_index;
        body_b_indices[i] = scene->world.constraints[i].body_b_index;
    }
    const bool dynamic_pair = result_has_dynamic_pair(&scene->world);
    const bool wall_contact = scene->wall_body_id >= 0 &&
        result_has_body_id(&scene->world, scene->wall_body_id);
    BallRigid3DConvexWorldResult result;
    if (!ball_rigid3d_convex_constraint_world_solve_prepared(
            &scene->world, &result)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_WORLD,
            scene->scenario, scene->scale_index, scene->order, frame,
            scene->world.last_result.failure_kind);
        return false;
    }
    ++summary->frames;
    ++summary->world_steps;
    update_max(&summary->maximum_penetration_depth_m,
        result.max_penetration_depth_m);
    if (result.constraints_solved > 0) ++summary->contact_frames;
    if (result.constraints_solved > 1) {
        ++summary->simultaneous_contact_frames;
        ++scene->simultaneous_frames;
    }
    if (result.anchored_constraint_islands > 0) {
        ++summary->anchored_contact_frames;
        ++scene->anchored_frames;
    }
    if (dynamic_pair) {
        ++summary->dynamic_pair_contact_frames;
        ++scene->dynamic_pair_frames;
    }
    if (result.warm_started_points > 0) {
        ++summary->warm_started_frames;
        ++scene->warm_frames;
    }
    if (wall_contact)
        ++scene->wall_contact_frames;
    if (result.max_constraints_per_body >= 3) {
        ++summary->high_degree_frames;
        ++scene->high_degree_frames;
    }
    if (result.constraints_solved > scene->maximum_constraints)
        scene->maximum_constraints = result.constraints_solved;
    if (result.constraints_solved > summary->maximum_constraints)
        summary->maximum_constraints = result.constraints_solved;
    if (result.max_constraints_per_body > summary->maximum_constraints_per_body)
        summary->maximum_constraints_per_body = result.max_constraints_per_body;
    if (result.constraint_islands > summary->maximum_constraint_islands)
        summary->maximum_constraint_islands = result.constraint_islands;
    if (scene->scenario == MULTIBODY_CASCADE) {
        const BallCollisionVec3 velocity = scene->bodies[5].body.velocity_mps;
        const double transverse = scene->z_up ? velocity.y : velocity.z;
        const double horizontal_speed = sqrt(
            velocity.x*velocity.x + transverse*transverse);
        update_max(&scene->maximum_terminal_horizontal_speed_mps,
            horizontal_speed);
        update_max(&summary->maximum_cascade_terminal_speed_mps,
            horizontal_speed);
    }
    if ((frame & 3) == 0)
        record_residuals(scene, summary, frame, pair_count,
            body_a_indices, body_b_indices);
    if (!record_scene_state(scene, summary, frame)) return false;
    *out_result = result;
    return true;
}

static double quat_error(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    const double direct = sqrt((a.w-b.w)*(a.w-b.w) + (a.x-b.x)*(a.x-b.x) +
        (a.y-b.y)*(a.y-b.y) + (a.z-b.z)*(a.z-b.z));
    const double negated = sqrt((a.w+b.w)*(a.w+b.w) + (a.x+b.x)*(a.x+b.x) +
        (a.y+b.y)*(a.y+b.y) + (a.z+b.z)*(a.z+b.z));
    return fmin(direct, negated);
}

static double body_state_error(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    return fmax(fmax(length_vec(sub(a->position_m, b->position_m)),
        length_vec(sub(a->velocity_mps, b->velocity_mps))),
        fmax(length_vec(sub(a->angular_velocity_radps, b->angular_velocity_radps)),
            quat_error(a->orientation, b->orientation)));
}

static void compare_orders(
    const MultibodyScene* a,
    const MultibodyScene* b,
    const BallRigid3DConvexWorldResult* result_a,
    const BallRigid3DConvexWorldResult* result_b,
    int frame,
    BallRigid3DConvexMultibodyAuditSummary* summary) {
    ++summary->order_parity_checks;
    double error = fabs(result_a->solved_impulse_kg_mps -
        result_b->solved_impulse_kg_mps);
    for (int i = 0; i < a->body_count; ++i)
        update_max(&error, body_state_error(&a->bodies[i].body, &b->bodies[i].body));
    update_max(&summary->maximum_order_state_error, error);
    if (result_a->constraints_prepared != result_b->constraints_prepared ||
        result_a->constraints_solved != result_b->constraints_solved ||
        result_a->constraint_islands != result_b->constraint_islands ||
        result_a->anchored_constraint_islands != result_b->anchored_constraint_islands ||
        result_a->max_constraints_per_body != result_b->max_constraints_per_body ||
        !isfinite(error) || error > 1.0e-9)
        record_failure(summary,
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ORDER_PARITY,
            a->scenario, a->scale_index, -1, frame,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
}

static bool run_exercised(const MultibodyScene* scene) {
    if (scene->simultaneous_frames <= 0 || scene->anchored_frames <= 0 ||
        scene->dynamic_pair_frames <= 0 || scene->warm_frames <= 0)
        return false;
    if (scene->scenario == MULTIBODY_STACK)
        return scene->maximum_constraints >= 3;
    if (scene->scenario == MULTIBODY_CORNER)
        return scene->maximum_constraints >= 4 && scene->wall_contact_frames > 0 &&
            scene->high_degree_frames > 0;
    return scene->maximum_constraints >= 5 &&
        scene->maximum_terminal_horizontal_speed_mps > 0.03*scene->scale;
}

static void run_grid(bool z_up,
    BallRigid3DConvexMultibodyAuditSummary* summary) {
    for (int scenario = 0; scenario < MULTIBODY_SCENARIO_COUNT; ++scenario) {
        for (int scale_index = 0; scale_index < MULTIBODY_SCALE_COUNT; ++scale_index) {
            MultibodyScene scenes[MULTIBODY_ORDER_COUNT];
            bool ready = true;
            for (int order = 0; order < MULTIBODY_ORDER_COUNT; ++order) {
                if (!scene_init(scenario, scale_index, order, z_up, &scenes[order])) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_FIXTURE,
                        scenario, scale_index, order, 0,
                        BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    ready = false;
                } else {
                    ++summary->runs;
                }
            }
            if (!ready) continue;
            for (int frame = 0; frame < MULTIBODY_FRAMES_PER_RUN; ++frame) {
                BallRigid3DConvexWorldResult results[MULTIBODY_ORDER_COUNT];
                const bool first_ok = scene_step(&scenes[0], frame, summary, &results[0]);
                const bool second_ok = scene_step(&scenes[1], frame, summary, &results[1]);
                if (!first_ok || !second_ok) break;
                compare_orders(&scenes[0], &scenes[1], &results[0], &results[1],
                    frame, summary);
            }
            for (int order = 0; order < MULTIBODY_ORDER_COUNT; ++order) {
                if (!run_exercised(&scenes[order])) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTACT_GRAPH,
                        scenario, scale_index, order, MULTIBODY_FRAMES_PER_RUN,
                        BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                } else if (scenario == MULTIBODY_STACK) {
                    ++summary->stack_runs_exercised;
                } else if (scenario == MULTIBODY_CORNER) {
                    ++summary->corner_runs_exercised;
                } else {
                    ++summary->cascade_runs_exercised;
                }
            }
        }
    }
}

const char* ball_rigid3d_convex_multibody_audit_failure_stage_name(
    BallRigid3DConvexMultibodyAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_INTEGRATION: return "integration";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_WORLD: return "world";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_BODY_STATE: return "body_state";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTACT_GRAPH: return "contact_graph";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_RESIDUAL_PENETRATION: return "residual_penetration";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ENERGY: return "energy";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTAINMENT: return "containment";
        case BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ORDER_PARITY: return "order_parity";
    }
    return "unknown";
}

bool ball_rigid3d_convex_multibody_audit_summary_validate(
    const BallRigid3DConvexMultibodyAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        summary->coordinate_system != NULL &&
        summary->scenario_families == MULTIBODY_SCENARIO_COUNT &&
        summary->scale_variants == MULTIBODY_SCALE_COUNT &&
        summary->order_variants == MULTIBODY_ORDER_COUNT &&
        summary->runs >= 0 && summary->frames >= 0 &&
        summary->world_steps == summary->frames && summary->failures >= 0 &&
        isfinite(summary->maximum_penetration_depth_m) &&
        isfinite(summary->maximum_residual_penetration_m) &&
        isfinite(summary->maximum_linear_speed_mps) &&
        isfinite(summary->maximum_angular_speed_radps) &&
        isfinite(summary->maximum_cascade_terminal_speed_mps) &&
        isfinite(summary->maximum_energy_ratio) &&
        isfinite(summary->minimum_floor_margin_m) &&
        isfinite(summary->minimum_wall_margin_m) &&
        isfinite(summary->maximum_order_state_error);
}

bool ball_rigid3d_convex_multibody_audit_run(
    const char* profile_name,
    BallRigid3DConvexMultibodyAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    const char* profile = profile_name != NULL && profile_name[0] != '\0'
        ? profile_name : "convex_multibody_stress_z_up_v2";
    const bool z_up = strcmp(profile, "convex_multibody_stress_z_up_v2") == 0;
    BallRigid3DConvexMultibodyAuditSummary summary = {
        .profile_name = profile,
        .coordinate_system = z_up ? "right_handed_z_up_meters" :
            "right_handed_y_up_meters",
        .scenario_families = MULTIBODY_SCENARIO_COUNT,
        .scale_variants = MULTIBODY_SCALE_COUNT,
        .order_variants = MULTIBODY_ORDER_COUNT,
        .minimum_floor_margin_m = DBL_MAX,
        .minimum_wall_margin_m = DBL_MAX,
        .first_failure_scenario = -1,
        .first_failure_scale = -1,
        .first_failure_order = -1,
        .first_failure_frame = -1
    };
    if (strcmp(profile, "convex_multibody_stress_v1") != 0 && !z_up) {
        summary.minimum_floor_margin_m = 0.0;
        summary.minimum_wall_margin_m = 0.0;
        record_failure(&summary,
            BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_PROFILE,
            -1, -1, -1, -1, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
        *out_summary = summary;
        return true;
    }
    run_grid(z_up, &summary);
    if (summary.minimum_floor_margin_m == DBL_MAX)
        summary.minimum_floor_margin_m = 0.0;
    if (summary.minimum_wall_margin_m == DBL_MAX)
        summary.minimum_wall_margin_m = 0.0;
    *out_summary = summary;
    return ball_rigid3d_convex_multibody_audit_summary_validate(out_summary);
}

bool ball_rigid3d_convex_multibody_audit_summary_write(
    const BallRigid3DConvexMultibodyAuditSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid3d_convex_multibody_audit_summary_validate(summary) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_multibody_audit profile=%s coordinate_system=%s scenarios=%d scales=%d orders=%d runs=%d frames=%d steps=%d finite=%d energy=%d containment=%d residual=%d order_checks=%d contact_frames=%d simultaneous=%d anchored=%d dynamic_pairs=%d warm=%d high_degree=%d stack_runs=%d corner_runs=%d cascade_runs=%d max_constraints=%d max_degree=%d max_islands=%d max_depth=%.9fm max_residual=%.9fm peak_linear=%.9fmps peak_angular=%.9fradps cascade_terminal=%.9fmps max_energy_ratio=%.12f min_floor_margin=%.9fm min_wall_margin=%.9fm max_order_error=%.12f failures=%d first_stage=%s first_scenario=%d first_scale=%d first_order=%d first_frame=%d first_world=%s\n",
        summary->profile_name, summary->coordinate_system,
        summary->scenario_families,
        summary->scale_variants, summary->order_variants, summary->runs,
        summary->frames, summary->world_steps, summary->finite_state_checks,
        summary->energy_checks, summary->containment_checks,
        summary->residual_penetration_checks, summary->order_parity_checks,
        summary->contact_frames, summary->simultaneous_contact_frames,
        summary->anchored_contact_frames, summary->dynamic_pair_contact_frames,
        summary->warm_started_frames, summary->high_degree_frames,
        summary->stack_runs_exercised, summary->corner_runs_exercised,
        summary->cascade_runs_exercised, summary->maximum_constraints,
        summary->maximum_constraints_per_body,
        summary->maximum_constraint_islands,
        summary->maximum_penetration_depth_m,
        summary->maximum_residual_penetration_m,
        summary->maximum_linear_speed_mps,
        summary->maximum_angular_speed_radps,
        summary->maximum_cascade_terminal_speed_mps,
        summary->maximum_energy_ratio, summary->minimum_floor_margin_m,
        summary->minimum_wall_margin_m, summary->maximum_order_state_error,
        summary->failures,
        ball_rigid3d_convex_multibody_audit_failure_stage_name(
            summary->first_failure_stage),
        summary->first_failure_scenario, summary->first_failure_scale,
        summary->first_failure_order, summary->first_failure_frame,
        ball_rigid3d_convex_constraint_world_failure_name(
            summary->first_world_failure));
    return written >= 0 && (size_t)written < buffer_size;
}
