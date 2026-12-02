#include "physics/rigid3d/rigid_convex_temporal_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    TEMPORAL_SHAPE_COUNT = 4,
    TEMPORAL_PAIR_COUNT = 10,
    TEMPORAL_SCALE_COUNT = 3,
    TEMPORAL_PAIR_FRAMES = 360,
    TEMPORAL_CONTAINMENT_FRAMES = 480
};

static const double TEMPORAL_DT_S = 1.0 / 240.0;
static const double TEMPORAL_SCALES[TEMPORAL_SCALE_COUNT] = {0.25, 1.0, 4.0};

typedef struct TemporalFixtures {
    BallCollisionConvexHull3D wedge[TEMPORAL_SCALE_COUNT];
    BallCollisionConvexHull3D beveled[TEMPORAL_SCALE_COUNT];
} TemporalFixtures;

typedef struct TemporalBody {
    BallRigidBody3D body;
    const BallCollisionConvexHull3D* hull;
} TemporalBody;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 v, double scale) {
    return ball_collision_geometry_vec3_scale(v, scale);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, -v.z, v.y);
}

static BallCollisionVec3 map_half(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, v.z, v.y);
}

static double length_vec(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_length(v);
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D map_quat(BallCollisionQuat3D q) {
    const double h = 0.70710678118654752440;
    const BallCollisionQuat3D basis = {h, h, 0.0, 0.0};
    const BallCollisionQuat3D inverse = {h, -h, 0.0, 0.0};
    return quat_mul(quat_mul(basis, q), inverse);
}

static BallCollisionQuat3D quat_axis_angle(BallCollisionVec3 axis, double angle) {
    BallCollisionVec3 unit;
    if (!ball_collision_geometry_vec3_normalize(axis, &unit))
        return ball_collision_quat3d_identity();
    const double half = 0.5 * angle;
    const double s = sin(half);
    return (BallCollisionQuat3D){cos(half), unit.x*s, unit.y*s, unit.z*s};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!(norm > 0.0) || !isfinite(norm)) return ball_collision_vec3(NAN, NAN, NAN);
    const BallCollisionQuat3D n = {q.w/norm, q.x/norm, q.y/norm, q.z/norm};
    const BallCollisionQuat3D p = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(n, p), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static bool integrate(BallRigidBody3D* body, double dt_s,
    BallCollisionVec3 gravity_mps2) {
    if (body == NULL || body->is_static || !ball_rigid_body_validate_3d(body))
        return false;
    body->velocity_mps = add(body->velocity_mps,
        scale_vec(gravity_mps2, dt_s));
    body->position_m = add(body->position_m, scale_vec(body->velocity_mps, dt_s));
    const double angular_speed = length_vec(body->angular_velocity_radps);
    if (angular_speed > 0.0) {
        const double half = 0.5 * angular_speed * dt_s;
        const double s = sin(half) / angular_speed;
        const BallCollisionQuat3D delta = {
            cos(half), body->angular_velocity_radps.x*s,
            body->angular_velocity_radps.y*s, body->angular_velocity_radps.z*s};
        const BallCollisionQuat3D q = quat_mul(delta, body->orientation);
        const double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
        if (!(norm > 0.0) || !isfinite(norm)) return false;
        body->orientation = (BallCollisionQuat3D){
            q.w/norm, q.x/norm, q.y/norm, q.z/norm};
    }
    return ball_rigid_body_validate_3d(body);
}

static void update_max(double* value, double candidate) {
    if (isfinite(candidate) && candidate > *value) *value = candidate;
}

static void record_failure(BallRigid3DConvexTemporalAuditSummary* summary,
    BallRigid3DConvexTemporalAuditFailureStage stage, int case_index,
    int frame, BallRigid3DConvexWorldFailureKind world_failure) {
    ++summary->failures;
    if (summary->first_failure_stage == BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_case = case_index;
        summary->first_failure_frame = frame;
        summary->first_world_failure = world_failure;
    }
}

static bool scaled_hull(const BallCollisionConvexHull3D* source, double scale,
    const char* name, BallCollisionConvexHull3D* out) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    if (source == NULL || out == NULL) return false;
    for (int i = 0; i < source->vertex_count; ++i)
        vertices[i] = scale_vec(source->local_vertices[i], scale);
    return ball_collision_convex_hull_3d_init(out, name, vertices,
        source->vertex_count, source->faces, source->face_count);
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

static bool fixtures_init(TemporalFixtures* fixtures, bool z_up) {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    if (fixtures == NULL || !ball_collision_convex_hull_3d_wedge_fixture(&wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&beveled) ||
        (z_up && (!map_hull(&wedge) || !map_hull(&beveled)))) return false;
    for (int i = 0; i < TEMPORAL_SCALE_COUNT; ++i)
        if (!scaled_hull(&wedge, TEMPORAL_SCALES[i], "temporal_wedge_v1",
                &fixtures->wedge[i]) ||
            !scaled_hull(&beveled, TEMPORAL_SCALES[i], "temporal_beveled_v1",
                &fixtures->beveled[i])) return false;
    return true;
}

static bool body_init(const TemporalFixtures* fixtures, int scale_index, int kind,
    int id, BallCollisionVec3 position, BallCollisionVec3 velocity,
    BallCollisionQuat3D orientation, bool is_static, bool z_up,
    TemporalBody* out) {
    if (fixtures == NULL || out == NULL || scale_index < 0 ||
        scale_index >= TEMPORAL_SCALE_COUNT) return false;
    const double s = TEMPORAL_SCALES[scale_index];
    if (z_up) {
        position = map_vec(position);
        velocity = map_vec(velocity);
        orientation = map_quat(orientation);
    }
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.05, 0.35);
    TemporalBody result = {0};
    if (kind == 0) {
        const BallCollisionShape3D shape = ball_collision_shape_3d_sphere(0.5*s);
        if (is_static) {
            if (!ball_rigid_body_init_static_3d(&result.body, id, shape, position,
                    orientation, material)) return false;
        } else if (!ball_rigid_body_init_dynamic_3d(&result.body, id, shape,
                position, velocity, 1.0, material)) return false;
    } else if (kind == 1) {
        BallCollisionVec3 half_extents = ball_collision_vec3(0.5*s, 0.4*s, 0.45*s);
        if (z_up) half_extents = map_half(half_extents);
        const BallCollisionShape3D shape = ball_collision_shape_3d_box(half_extents);
        if (is_static) {
            if (!ball_rigid_body_init_static_3d(&result.body, id, shape, position,
                    orientation, material)) return false;
        } else if (!ball_rigid_body_init_dynamic_3d(&result.body, id, shape,
                position, velocity, 1.0, material)) return false;
    } else {
        const BallCollisionConvexHull3D* hull = kind == 2
            ? &fixtures->wedge[scale_index] : &fixtures->beveled[scale_index];
        BallRigid3DConvexBody convex;
        if (is_static) {
            if (!ball_rigid3d_convex_body_init_static(&convex, id, hull,
                    position, orientation, material)) return false;
        } else if (!ball_rigid3d_convex_body_init_dynamic(&convex, id, hull,
                position, velocity, 1.0, material)) return false;
        result.body = convex.body;
        result.hull = hull;
        result.body.orientation = orientation;
    }
    result.body.orientation = orientation;
    if (!ball_rigid_body_validate_3d(&result.body)) return false;
    *out = result;
    return true;
}

static bool body_shape(const TemporalBody* body, BallGjkShape3D* out) {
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
        *out = ball_gjk_shape_3d_box(body->body.position_m, body->body.orientation,
            body->body.shape.data.box.half_extents_m);
    }
    return ball_gjk_shape_3d_validate(out);
}

static double body_energy(const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2) {
    const BallCollisionQuat3D inverse = {body->orientation.w, -body->orientation.x,
        -body->orientation.y, -body->orientation.z};
    const BallCollisionVec3 local_angular = quat_rotate(inverse,
        body->angular_velocity_radps);
    const double linear = 0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps, body->velocity_mps);
    const double angular = 0.5 * (
        body->inertia_kg_m2.x*local_angular.x*local_angular.x +
        body->inertia_kg_m2.y*local_angular.y*local_angular.y +
        body->inertia_kg_m2.z*local_angular.z*local_angular.z);
    const double potential = -body->mass_kg *
        ball_collision_geometry_vec3_dot(gravity_mps2, body->position_m);
    return linear + angular + potential;
}

static bool record_body_state(BallRigid3DConvexTemporalAuditSummary* summary,
    const BallRigidBody3D* body, int case_index, int frame) {
    ++summary->finite_state_checks;
    if (!ball_rigid_body_validate_3d(body) || !isfinite(body->position_m.x) ||
        !isfinite(body->position_m.y) || !isfinite(body->position_m.z) ||
        !isfinite(body->velocity_mps.x) || !isfinite(body->velocity_mps.y) ||
        !isfinite(body->velocity_mps.z) ||
        !isfinite(body->angular_velocity_radps.x) ||
        !isfinite(body->angular_velocity_radps.y) ||
        !isfinite(body->angular_velocity_radps.z)) {
        record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_BODY_STATE,
            case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
        return false;
    }
    update_max(&summary->maximum_linear_speed_mps, length_vec(body->velocity_mps));
    update_max(&summary->maximum_angular_speed_radps,
        length_vec(body->angular_velocity_radps));
    return true;
}

static bool residual_depth(const TemporalBody* a, const TemporalBody* b,
    double* out_depth) {
    BallGjkShape3D shape_a;
    BallGjkShape3D shape_b;
    BallConvexPenetrationResult3D penetration;
    if (out_depth == NULL || !body_shape(a, &shape_a) || !body_shape(b, &shape_b) ||
        !ball_convex_penetration_3d(&shape_a, &shape_b, 128, &penetration))
        return false;
    *out_depth = penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP
        ? penetration.penetration_depth_m : 0.0;
    return true;
}

static void run_pair_cases(const TemporalFixtures* fixtures,
    bool z_up, BallRigid3DConvexTemporalAuditSummary* summary) {
    int case_index = 0;
    for (int kind_a = 0; kind_a < TEMPORAL_SHAPE_COUNT; ++kind_a) {
        for (int kind_b = kind_a; kind_b < TEMPORAL_SHAPE_COUNT; ++kind_b) {
            for (int scale_index = 0; scale_index < TEMPORAL_SCALE_COUNT;
                    ++scale_index, ++case_index) {
                const double s = TEMPORAL_SCALES[scale_index];
                const double speed = (scale_index == 0 ? 0.9 :
                    (scale_index == 1 ? 2.0 : 6.0)) * s;
                const BallCollisionQuat3D qa = scale_index == 0
                    ? ball_collision_quat3d_identity()
                    : quat_axis_angle(ball_collision_vec3(0.2, 0.9, 0.3), 0.22 + 0.11*scale_index);
                const BallCollisionQuat3D qb = scale_index == 0
                    ? ball_collision_quat3d_identity()
                    : quat_axis_angle(ball_collision_vec3(-0.5, 0.3, 0.8), -0.28 - 0.09*scale_index);
                TemporalBody a;
                TemporalBody b;
                if (!body_init(fixtures, scale_index, kind_a, 3001,
                        ball_collision_vec3(-1.1*s, -0.04*s, 0.03*s),
                        ball_collision_vec3(speed, 0.0, 0.0), qa, false, z_up, &a) ||
                    !body_init(fixtures, scale_index, kind_b, 3002,
                        ball_collision_vec3(1.1*s, 0.04*s, -0.03*s),
                        ball_collision_vec3(-speed, 0.0, 0.0), qb, false, z_up, &b)) {
                    record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                        case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    continue;
                }
                BallRigid3DConvexConstraintWorld world;
                ball_rigid3d_convex_constraint_world_init(&world);
                BallRigid3DConvexWorldConfig config =
                    ball_rigid3d_convex_constraint_world_default_config();
                config.minimum_penetration_depth_m *= s;
                config.broadphase_aabb_padding_m *= s;
                config.pair_solver.position_slop_m *= s;
                config.pair_solver.max_position_correction_m *= s;
                if (!ball_rigid3d_convex_constraint_world_add_body(
                        &world, &a.body, a.hull) ||
                    !ball_rigid3d_convex_constraint_world_add_body(
                        &world, &b.body, b.hull)) {
                    record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                        case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    continue;
                }
                ++summary->pair_cases;
                const BallCollisionVec3 initial_momentum = add(
                    scale_vec(a.body.velocity_mps, a.body.mass_kg),
                    scale_vec(b.body.velocity_mps, b.body.mass_kg));
                const BallCollisionVec3 zero_gravity = ball_collision_vec3(0.0, 0.0, 0.0);
                const double initial_energy = body_energy(&a.body, zero_gravity) +
                    body_energy(&b.body, zero_gravity);
                bool contact_seen = false;
                bool response_seen = false;
                for (int frame = 0; frame < TEMPORAL_PAIR_FRAMES; ++frame) {
                    if (!integrate(&a.body, TEMPORAL_DT_S, zero_gravity) ||
                        !integrate(&b.body, TEMPORAL_DT_S, zero_gravity)) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_INTEGRATION,
                            case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                        break;
                    }
                    BallRigid3DConvexWorldResult result;
                    if (!ball_rigid3d_convex_constraint_world_step(&world,
                            (unsigned long)frame, &config, &result)) {
                        record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_WORLD,
                            case_index, frame, world.last_result.failure_kind);
                        break;
                    }
                    ++summary->frames;
                    ++summary->world_steps;
                    update_max(&summary->maximum_penetration_depth_m,
                        result.max_penetration_depth_m);
                    if (result.constraints_solved > 0) {
                        contact_seen = true;
                        ++summary->contact_frames;
                    }
                    if (result.solved_impulse_kg_mps > 1.0e-8*s) {
                        response_seen = true;
                        ++summary->response_frames;
                    }
                    if (!record_body_state(summary, &a.body, case_index, frame) ||
                        !record_body_state(summary, &b.body, case_index, frame)) break;
                    const BallCollisionVec3 momentum = add(
                        scale_vec(a.body.velocity_mps, a.body.mass_kg),
                        scale_vec(b.body.velocity_mps, b.body.mass_kg));
                    const double drift = length_vec(sub(momentum, initial_momentum));
                    ++summary->momentum_checks;
                    update_max(&summary->maximum_momentum_drift_kg_mps, drift);
                    if (drift > 1.0e-6) record_failure(summary,
                        BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_MOMENTUM,
                        case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    const double energy = body_energy(&a.body, zero_gravity) +
                        body_energy(&b.body, zero_gravity);
                    const double ratio = initial_energy > 1.0e-12
                        ? energy / initial_energy : 0.0;
                    ++summary->energy_checks;
                    update_max(&summary->maximum_energy_ratio, ratio);
                    if (!isfinite(ratio) || ratio > 1.02) record_failure(summary,
                        BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_ENERGY,
                        case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    if (result.overlap_pairs > 0) {
                        double residual = 0.0;
                        ++summary->residual_penetration_checks;
                        if (!residual_depth(&a, &b, &residual)) {
                            record_failure(summary,
                                BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_RESIDUAL_PENETRATION,
                                case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                        } else {
                            update_max(&summary->maximum_residual_penetration_m, residual);
                            if (residual > 0.08*s) record_failure(summary,
                                BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_RESIDUAL_PENETRATION,
                                case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                        }
                    }
                }
                if (!contact_seen || !response_seen) record_failure(summary,
                    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTACT_EXPECTATION,
                    case_index, TEMPORAL_PAIR_FRAMES,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                if (length_vec(a.body.angular_velocity_radps) > 1.0e-7 ||
                    length_vec(b.body.angular_velocity_radps) > 1.0e-7)
                    ++summary->angular_response_cases;
            }
        }
    }
}

static void run_containment_cases(const TemporalFixtures* fixtures,
    bool z_up, BallRigid3DConvexTemporalAuditSummary* summary) {
    int case_index = TEMPORAL_PAIR_COUNT * TEMPORAL_SCALE_COUNT;
    for (int kind = 0; kind < TEMPORAL_SHAPE_COUNT; ++kind) {
        for (int scale_index = 0; scale_index < TEMPORAL_SCALE_COUNT;
                ++scale_index, ++case_index) {
            const double s = TEMPORAL_SCALES[scale_index];
            TemporalBody dynamic;
            if (!body_init(fixtures, scale_index, kind, 4001,
                    ball_collision_vec3(-0.3*s, 0.0, 0.2*s),
                    ball_collision_vec3(0.15*s, 0.0, -0.10*s),
                    quat_axis_angle(ball_collision_vec3(0.3, 0.7, 0.2), 0.24),
                    false, z_up, &dynamic)) {
                record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                    case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                continue;
            }
            BallGjkShape3D initial_shape;
            BallCollisionAabb3D initial_aabb;
            if (!body_shape(&dynamic, &initial_shape) ||
                !ball_collision_convex_broadphase_3d_shape_aabb(
                    &initial_shape, 0.0, &initial_aabb)) {
                record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                    case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                continue;
            }
            if (z_up) dynamic.body.position_m.z += -initial_aabb.min_m.z - 0.002*s;
            else dynamic.body.position_m.y += -initial_aabb.min_m.y - 0.002*s;
            BallRigidBody3D floor;
            BallCollisionVec3 floor_half = ball_collision_vec3(5.0*s, 0.2*s, 5.0*s);
            BallCollisionVec3 floor_position = ball_collision_vec3(0.0, -0.2*s, 0.0);
            if (z_up) {
                floor_half = map_half(floor_half);
                floor_position = map_vec(floor_position);
            }
            if (!ball_rigid_body_init_static_3d(&floor, 4002,
                    ball_collision_shape_3d_box(floor_half), floor_position,
                    ball_collision_quat3d_identity(),
                    ball_rigid_body_material_3d(0.02, 0.55))) {
                record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                    case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                continue;
            }
            BallRigid3DConvexConstraintWorld world;
            ball_rigid3d_convex_constraint_world_init(&world);
            BallRigid3DConvexWorldConfig config =
                ball_rigid3d_convex_constraint_world_default_config();
            config.minimum_penetration_depth_m *= s;
            config.broadphase_aabb_padding_m *= s;
            config.pair_solver.position_slop_m *= s;
            config.pair_solver.max_position_correction_m *= s;
            if (!ball_rigid3d_convex_constraint_world_add_body(&world, &floor, NULL) ||
                !ball_rigid3d_convex_constraint_world_add_body(
                    &world, &dynamic.body, dynamic.hull)) {
                record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
                    case_index, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                continue;
            }
            ++summary->containment_cases;
            const BallCollisionVec3 gravity = z_up
                ? ball_collision_vec3(0.0, 0.0, -9.81*s)
                : ball_collision_vec3(0.0, -9.81*s, 0.0);
            const double initial_energy = body_energy(&dynamic.body, gravity);
            bool contact_seen = false;
            for (int frame = 0; frame < TEMPORAL_CONTAINMENT_FRAMES; ++frame) {
                if (!integrate(&dynamic.body, TEMPORAL_DT_S, gravity)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_INTEGRATION,
                        case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    break;
                }
                BallRigid3DConvexWorldResult result;
                if (!ball_rigid3d_convex_constraint_world_prepare(&world,
                        (unsigned long)frame, &config)) {
                    record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_WORLD,
                        case_index, frame, world.last_result.failure_kind);
                    break;
                }
                if (!ball_rigid3d_convex_constraint_world_solve_prepared(
                        &world, &result)) {
                    record_failure(summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_WORLD,
                        case_index, frame, world.last_result.failure_kind);
                    break;
                }
                ++summary->frames;
                ++summary->world_steps;
                update_max(&summary->maximum_penetration_depth_m,
                    result.max_penetration_depth_m);
                if (result.constraints_solved > 0) {
                    contact_seen = true;
                    ++summary->contact_frames;
                }
                if (result.solved_impulse_kg_mps > 1.0e-8*s)
                    ++summary->response_frames;
                if (!record_body_state(summary, &dynamic.body, case_index, frame)) break;
                BallGjkShape3D shape;
                BallCollisionAabb3D aabb;
                ++summary->containment_checks;
                if (!body_shape(&dynamic, &shape) ||
                    !ball_collision_convex_broadphase_3d_shape_aabb(&shape, 0.0, &aabb)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTAINMENT,
                        case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                    break;
                }
                const double margin = z_up ? aabb.min_m.z : aabb.min_m.y;
                if (margin < summary->minimum_containment_margin_m)
                    summary->minimum_containment_margin_m = margin;
                const double transverse = z_up
                    ? dynamic.body.position_m.y : dynamic.body.position_m.z;
                if (margin < -0.08*s || fabs(dynamic.body.position_m.x) > 4.0*s ||
                    fabs(transverse) > 4.0*s)
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTAINMENT,
                        case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
                const double ratio = initial_energy > 1.0e-12
                    ? body_energy(&dynamic.body, gravity) / initial_energy : 0.0;
                ++summary->energy_checks;
                update_max(&summary->maximum_energy_ratio, ratio);
                if (!isfinite(ratio) || ratio > 1.05) record_failure(summary,
                    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_ENERGY,
                    case_index, frame, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
            }
            if (!contact_seen) record_failure(summary,
                BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTACT_EXPECTATION,
                case_index, TEMPORAL_CONTAINMENT_FRAMES,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
        }
    }
}

const char* ball_rigid3d_convex_temporal_audit_failure_stage_name(
    BallRigid3DConvexTemporalAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_INTEGRATION: return "integration";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_WORLD: return "world";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_BODY_STATE: return "body_state";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTACT_EXPECTATION: return "contact_expectation";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_RESIDUAL_PENETRATION: return "residual_penetration";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_MOMENTUM: return "momentum";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_ENERGY: return "energy";
        case BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTAINMENT: return "containment";
    }
    return "unknown";
}

bool ball_rigid3d_convex_temporal_audit_summary_validate(
    const BallRigid3DConvexTemporalAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        summary->coordinate_system != NULL &&
        summary->shape_families == TEMPORAL_SHAPE_COUNT &&
        summary->pair_families == TEMPORAL_PAIR_COUNT &&
        summary->scale_variants == TEMPORAL_SCALE_COUNT &&
        summary->pair_cases >= 0 && summary->containment_cases >= 0 &&
        summary->frames >= 0 && summary->world_steps == summary->frames &&
        summary->failures >= 0 && isfinite(summary->maximum_penetration_depth_m) &&
        isfinite(summary->maximum_residual_penetration_m) &&
        isfinite(summary->maximum_linear_speed_mps) &&
        isfinite(summary->maximum_angular_speed_radps) &&
        isfinite(summary->maximum_momentum_drift_kg_mps) &&
        isfinite(summary->maximum_energy_ratio) &&
        isfinite(summary->minimum_containment_margin_m);
}

bool ball_rigid3d_convex_temporal_audit_run(const char* profile_name,
    BallRigid3DConvexTemporalAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    const char* profile = profile_name != NULL && profile_name[0] != '\0'
        ? profile_name : "convex_temporal_scale_z_up_v2";
    const bool z_up = strcmp(profile, "convex_temporal_scale_z_up_v2") == 0;
    BallRigid3DConvexTemporalAuditSummary summary = {
        .profile_name = profile,
        .coordinate_system = z_up ? "right_handed_z_up_meters" :
            "right_handed_y_up_meters",
        .shape_families = TEMPORAL_SHAPE_COUNT,
        .pair_families = TEMPORAL_PAIR_COUNT,
        .scale_variants = TEMPORAL_SCALE_COUNT,
        .first_failure_case = -1,
        .first_failure_frame = -1,
        .minimum_containment_margin_m = DBL_MAX
    };
    if (strcmp(profile, "convex_temporal_scale_v1") != 0 && !z_up) {
        summary.minimum_containment_margin_m = 0.0;
        record_failure(&summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_PROFILE,
            0, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
        *out_summary = summary;
        return true;
    }
    TemporalFixtures fixtures;
    if (!fixtures_init(&fixtures, z_up)) {
        summary.minimum_containment_margin_m = 0.0;
        record_failure(&summary, BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
            0, 0, BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE);
        *out_summary = summary;
        return true;
    }
    run_pair_cases(&fixtures, z_up, &summary);
    run_containment_cases(&fixtures, z_up, &summary);
    if (summary.minimum_containment_margin_m == DBL_MAX)
        summary.minimum_containment_margin_m = 0.0;
    *out_summary = summary;
    return ball_rigid3d_convex_temporal_audit_summary_validate(out_summary);
}

bool ball_rigid3d_convex_temporal_audit_summary_write(
    const BallRigid3DConvexTemporalAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (!ball_rigid3d_convex_temporal_audit_summary_validate(summary) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_temporal_audit profile=%s coordinate_system=%s shapes=%d pairs=%d scales=%d pair_cases=%d containment_cases=%d frames=%d steps=%d contact_frames=%d response_frames=%d angular_cases=%d finite=%d residual_checks=%d momentum=%d energy=%d containment=%d max_depth=%.9fm max_residual=%.9fm peak_linear=%.9fmps peak_angular=%.9fradps max_momentum_drift=%.12fkg_mps max_energy_ratio=%.12f min_containment_margin=%.9fm failures=%d first_stage=%s first_case=%d first_frame=%d first_world=%s\n",
        summary->profile_name, summary->coordinate_system,
        summary->shape_families, summary->pair_families,
        summary->scale_variants, summary->pair_cases, summary->containment_cases,
        summary->frames, summary->world_steps, summary->contact_frames,
        summary->response_frames, summary->angular_response_cases,
        summary->finite_state_checks, summary->residual_penetration_checks,
        summary->momentum_checks, summary->energy_checks,
        summary->containment_checks, summary->maximum_penetration_depth_m,
        summary->maximum_residual_penetration_m,
        summary->maximum_linear_speed_mps, summary->maximum_angular_speed_radps,
        summary->maximum_momentum_drift_kg_mps, summary->maximum_energy_ratio,
        summary->minimum_containment_margin_m, summary->failures,
        ball_rigid3d_convex_temporal_audit_failure_stage_name(
            summary->first_failure_stage),
        summary->first_failure_case, summary->first_failure_frame,
        ball_rigid3d_convex_constraint_world_failure_name(
            summary->first_world_failure));
    return written >= 0 && (size_t)written < buffer_size;
}
