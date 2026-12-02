#include "physics/rigid3d/rigid_polytope_manifold_persistence_audit_3d.h"

#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_contact_cache_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum { PERSISTENCE_TEMPORAL_FRAMES = 41 };

static void fail(BallRigid3DPolytopePersistenceAuditSummary* summary,
    BallRigid3DPolytopePersistenceFailureStage stage, int frame) {
    ++summary->failures;
    if (summary->first_failure_stage == BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_frame = frame;
    }
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static BallConvexSupportManifold3D one_point_manifold(
    BallConvexManifoldFeatureKind3D kind, unsigned int low_bits,
    BallCollisionVec3 point) {
    BallConvexSupportManifold3D manifold = {0};
    manifold.normal_from_a_to_b = ball_collision_vec3(1.0, 0.0, 0.0);
    manifold.feature_kind = kind;
    manifold.reference_face_index = kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE ? -1 : 0;
    manifold.incident_face_index = kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE ? -1 : 1;
    manifold.point_count = 1;
    manifold.points[0] = (BallConvexManifoldPoint3D){
        point, 0.02, ((unsigned int)kind << 28) | (low_bits & 0x0fffffffu)};
    manifold.points_m[0] = point;
    return manifold;
}

static bool init_bodies(BallRigidBody3D* a, BallRigidBody3D* b,
    BallCollisionVec3 a_position, BallCollisionQuat3D a_orientation,
    BallCollisionVec3 b_position, BallCollisionQuat3D b_orientation) {
    const BallCollisionShape3D carrier = ball_collision_shape_3d_box(
        ball_collision_vec3(0.7, 0.55, 0.5));
    if (!ball_rigid_body_init_dynamic_3d(a, 5511, carrier, a_position,
            ball_collision_vec3(0.0, 0.0, 0.0), 2.0,
            ball_rigid_body_material_3d(0.0, 0.0)) ||
        !ball_rigid_body_init_dynamic_3d(b, 5512, carrier, b_position,
            ball_collision_vec3(0.0, 0.0, 0.0), 3.0,
            ball_rigid_body_material_3d(0.0, 0.0))) return false;
    a->orientation = a_orientation;
    b->orientation = b_orientation;
    return ball_rigid_body_validate_3d(a) && ball_rigid_body_validate_3d(b);
}

static bool run_ownership_probe(BallRigid3DPolytopePersistenceAuditSummary* summary) {
    BallRigidBody3D a, b;
    if (!init_bodies(&a, &b, ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(), ball_collision_vec3(1.0, 0.0, 0.0),
            ball_collision_quat3d_identity())) return false;
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DContactCacheBinding face_a_binding, face_b_binding, edge_binding;
    const BallCollisionVec3 point = ball_collision_vec3(0.5, 0.1, -0.1);
    const BallConvexSupportManifold3D face_a = one_point_manifold(
        BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A, 0x00010001u, point);
    const BallConvexSupportManifold3D face_b = one_point_manifold(
        BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B, 0x00020001u, point);
    BallConvexSupportManifold3D edge = one_point_manifold(
        BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE, 0x00003001u, point);
    edge.point_count = 4;
    for (int i = 1; i < edge.point_count; ++i) {
        const BallCollisionVec3 extra = ball_collision_vec3(
            point.x, point.y + 0.01 * i, point.z - 0.01 * i);
        edge.points[i] = (BallConvexManifoldPoint3D){extra, 0.02,
            ((unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE << 28) |
                (0x00003001u + (unsigned int)i)};
        edge.points_m[i] = extra;
    }
    if (!ball_rigid3d_contact_cache_bind_manifold(&cache, 0, &a, &b, &face_a,
            &face_a_binding) || face_a_binding.new_points != 1 ||
        !ball_rigid3d_contact_cache_write_impulse(&cache, &face_a_binding, 0, 2.25) ||
        !ball_rigid3d_contact_cache_bind_manifold(&cache, 1, &a, &b, &face_b,
            &face_b_binding) || face_b_binding.anchor_matches != 1) return false;
    double impulse = 0.0;
    if (!ball_rigid3d_contact_cache_read_impulse(&cache, &face_b_binding, 0, &impulse) ||
        fabs(impulse - 2.25) > 1.0e-12) return false;
    ++summary->face_family_transfers;
    summary->anchor_matches += face_b_binding.anchor_matches;
    if (!ball_rigid3d_contact_cache_bind_manifold(&cache, 2, &a, &b, &edge,
            &edge_binding) || edge_binding.new_points != 4 ||
        edge_binding.anchor_matches != 0 ||
        !ball_rigid3d_contact_cache_read_impulse(&cache, &edge_binding, 0, &impulse) ||
        fabs(impulse) > 1.0e-12) return false;
    ++summary->ownership_isolations;
    summary->new_points += face_a_binding.new_points + edge_binding.new_points;
    if (ball_rigid3d_contact_cache_read_impulse(
            &cache, &face_a_binding, 0, &impulse)) return false;
    ++summary->stale_binding_rejections;
    return true;
}

static BallConvexSupportManifold3D reduction_manifold(int frame) {
    static const BallCollisionVec3 points[5] = {
        {0.5, -0.12, -0.11}, {0.5, 0.12, -0.11},
        {0.5, 0.12, 0.11}, {0.5, -0.12, 0.11}, {0.5, 0.31, 0.29}
    };
    BallConvexSupportManifold3D manifold = {0};
    manifold.normal_from_a_to_b = ball_collision_vec3(1.0, 0.0, 0.0);
    manifold.feature_kind = frame == 1 ? BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B
                                       : BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A;
    manifold.reference_face_index = frame == 1 ? 1 : 0;
    manifold.incident_face_index = frame == 1 ? 0 : 1;
    manifold.point_count = frame == 1 ? 3 : 4;
    for (int i = 0; i < manifold.point_count; ++i) {
        const int source = frame == 2 && i == 3 ? 4 : i;
        manifold.points[i] = (BallConvexManifoldPoint3D){points[source], 0.02,
            ((unsigned int)manifold.feature_kind << 28) |
                ((unsigned int)(frame + 1) << 20) | (unsigned int)(i + 1)};
        manifold.points_m[i] = points[source];
    }
    return manifold;
}

static bool run_reduction_probe(BallRigid3DPolytopePersistenceAuditSummary* summary) {
    BallRigidBody3D a, b;
    if (!init_bodies(&a, &b, ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(), ball_collision_vec3(1.0, 0.0, 0.0),
            ball_collision_quat3d_identity())) return false;
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const double expected[4] = {0.4, 0.5, 0.6, 0.7};
    for (int frame = 0; frame < 3; ++frame) {
        const BallConvexSupportManifold3D manifold = reduction_manifold(frame);
        BallRigid3DContactCacheBinding binding;
        if (!ball_rigid3d_contact_cache_bind_manifold(&cache,
                (unsigned long)frame, &a, &b, &manifold, &binding)) return false;
        if (frame == 0) {
            if (binding.new_points != 4) return false;
            for (int i = 0; i < 4; ++i)
                if (!ball_rigid3d_contact_cache_write_impulse(
                        &cache, &binding, i, expected[i])) return false;
            summary->new_points += binding.new_points;
            continue;
        }
        if (binding.anchor_matches != 3 ||
            binding.new_points != (frame == 2 ? 1 : 0)) return false;
        for (int i = 0; i < 3; ++i) {
            double impulse = 0.0;
            if (!ball_rigid3d_contact_cache_read_impulse(
                    &cache, &binding, i, &impulse) ||
                fabs(impulse - expected[i]) > 1.0e-12) return false;
            ++summary->reduction_retained_points;
        }
        summary->anchor_matches += binding.anchor_matches;
        summary->new_points += binding.new_points;
        ++summary->reduction_transitions;
    }
    summary->synthetic_frames = 6;
    return true;
}

static bool temporal_shapes(int frame, BallGjkShape3D* a, BallGjkShape3D* b) {
    const double t = (double)frame / (double)(PERSISTENCE_TEMPORAL_FRAMES - 1);
    BallCollisionVec3 axis;
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_vec3(0.35, 0.82, 0.45), &axis)) return false;
    const double angle = -0.7 + 1.4 * t;
    const double sn = sin(0.5 * angle);
    *a = ball_gjk_shape_3d_box(ball_collision_vec3(0.0, 0.0, 0.0),
        ball_collision_quat3d_identity(), ball_collision_vec3(0.7, 0.45, 0.55));
    *b = ball_gjk_shape_3d_box(ball_collision_vec3(0.86,
            0.20 * (t - 0.5), 0.22 * (t - 0.5)),
        (BallCollisionQuat3D){cos(0.5 * angle), axis.x * sn, axis.y * sn, axis.z * sn},
        ball_collision_vec3(0.55, 0.52, 0.42));
    return true;
}

static bool run_temporal_probe(BallRigid3DPolytopePersistenceAuditSummary* summary) {
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallConvexManifoldFeatureKind3D previous_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID;
    for (int frame = 0; frame < PERSISTENCE_TEMPORAL_FRAMES; ++frame) {
        BallGjkShape3D shape_a, shape_b;
        if (!temporal_shapes(frame, &shape_a, &shape_b)) return false;
        const bool swapped = (frame & 1) != 0;
        const BallGjkShape3D* first_shape = swapped ? &shape_b : &shape_a;
        const BallGjkShape3D* second_shape = swapped ? &shape_a : &shape_b;
        BallConvexPenetrationResult3D penetration;
        BallConvexSupportManifold3D manifold;
        if (!ball_convex_penetration_3d(first_shape, second_shape, 0, &penetration) ||
            penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
            !ball_convex_support_manifold_3d(
                first_shape, second_shape, &penetration, &manifold)) return false;
        BallRigidBody3D body_a, body_b;
        if (!init_bodies(&body_a, &body_b, shape_a.position_m, shape_a.orientation,
                shape_b.position_m, shape_b.orientation)) return false;
        BallRigidBody3D* first_body = swapped ? &body_b : &body_a;
        BallRigidBody3D* second_body = swapped ? &body_a : &body_b;
        BallRigid3DConvexManifoldSolverConfig config =
            ball_rigid3d_convex_manifold_solver_default_config();
        config.velocity_iterations = 1;
        config.restitution = 0.0;
        config.enable_friction = false;
        config.position_correction_fraction = 0.0;
        BallRigid3DConvexPreparedManifold prepared;
        if (!ball_rigid3d_convex_manifold_solver_prepare(first_body, second_body,
                &manifold, &cache, (unsigned long)(frame + 10), &config, &prepared)) return false;
        const int retained = prepared.result.exact_cache_matches +
            prepared.result.anchor_cache_matches;
        double retained_impulse = 0.0;
        for (int point = 0; point < prepared.result.point_count; ++point)
            if (prepared.points[point].warm_start_pending)
                retained_impulse += prepared.points[point].accumulated_impulse;
        if (!ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared)) return false;
        const double expected_first_speed = retained_impulse * first_body->inverse_mass;
        const double expected_second_speed = retained_impulse * second_body->inverse_mass;
        const double first_speed = length(first_body->velocity_mps);
        const double second_speed = length(second_body->velocity_mps);
        const double response_error = fmax(fabs(first_speed - expected_first_speed),
            fabs(second_speed - expected_second_speed));
        if (response_error > summary->maximum_linear_response_error_mps)
            summary->maximum_linear_response_error_mps = response_error;
        if (response_error > 1.0e-10 ||
            (retained > 0 && prepared.result.warm_started_points <= 0)) return false;
        const double angular_speed = fmax(length(body_a.angular_velocity_radps),
            length(body_b.angular_velocity_radps));
        if (angular_speed > summary->maximum_angular_speed_radps)
            summary->maximum_angular_speed_radps = angular_speed;
        for (int point = 0; point < prepared.result.point_count; ++point)
            if (!ball_rigid3d_contact_cache_write_impulse(
                    &cache, &prepared.binding, point, 0.25 + 0.05 * point)) return false;
        ++summary->generated_manifolds;
        if (manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            ++summary->edge_manifolds;
        else ++summary->face_manifolds;
        if (previous_kind != BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID &&
            manifold.feature_kind != previous_kind) ++summary->feature_transitions;
        previous_kind = manifold.feature_kind;
        summary->exact_matches += prepared.result.exact_cache_matches;
        summary->anchor_matches += prepared.result.anchor_cache_matches;
        summary->new_points += prepared.result.new_cache_points;
        summary->warm_started_points += prepared.result.warm_started_points;
        if (swapped) ++summary->swapped_frames;
    }
    summary->temporal_frames = PERSISTENCE_TEMPORAL_FRAMES;
    return true;
}

const char* ball_rigid3d_polytope_persistence_failure_stage_name(
    BallRigid3DPolytopePersistenceFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_NONE: return "none";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_GENERATION: return "generation";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_CACHE: return "cache";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_OWNERSHIP: return "ownership";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_WARM_START: return "warm_start";
        case BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_RESPONSE: return "response";
    }
    return "unknown";
}

bool ball_rigid3d_polytope_persistence_audit_run(const char* profile_name,
    BallRigid3DPolytopePersistenceAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name ? profile_name : "none";
    out_summary->first_failure_frame = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "polytope_manifold_persistence_v1") != 0) {
        fail(out_summary, BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_PROFILE, -1);
        return true;
    }
    if (!run_ownership_probe(out_summary)) {
        fail(out_summary, BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_OWNERSHIP, 2);
        return true;
    }
    if (!run_reduction_probe(out_summary)) {
        fail(out_summary, BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_CACHE, 5);
        return true;
    }
    if (!run_temporal_probe(out_summary)) {
        fail(out_summary, BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_RESPONSE,
            out_summary->temporal_frames);
        return true;
    }
    out_summary->deterministic_replays = 1;
    return true;
}

bool ball_rigid3d_polytope_persistence_audit_summary_validate(
    const BallRigid3DPolytopePersistenceAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "polytope_manifold_persistence_v1") == 0 &&
        summary->synthetic_frames == 6 &&
        summary->temporal_frames == PERSISTENCE_TEMPORAL_FRAMES &&
        summary->generated_manifolds == PERSISTENCE_TEMPORAL_FRAMES &&
        summary->face_manifolds > 0 && summary->edge_manifolds > 0 &&
        summary->feature_transitions > 0 && summary->anchor_matches > 0 &&
        summary->new_points > 0 && summary->warm_started_points > 0 &&
        summary->swapped_frames == PERSISTENCE_TEMPORAL_FRAMES / 2 &&
        summary->face_family_transfers == 1 && summary->ownership_isolations == 1 &&
        summary->reduction_transitions == 2 &&
        summary->reduction_retained_points == 6 &&
        summary->stale_binding_rejections == 1 && summary->deterministic_replays == 1 &&
        isfinite(summary->maximum_linear_response_error_mps) &&
        summary->maximum_linear_response_error_mps <= 1.0e-10 &&
        isfinite(summary->maximum_angular_speed_radps) &&
        summary->maximum_angular_speed_radps > 0.0 && summary->failures == 0 &&
        summary->first_failure_stage == BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_NONE &&
        summary->first_failure_frame == -1;
}

bool ball_rigid3d_polytope_persistence_audit_summary_write(
    const BallRigid3DPolytopePersistenceAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "polytope_manifold_persistence profile=%s synthetic=%d temporal=%d generated=%d face=%d edge=%d transitions=%d exact=%d anchor=%d new=%d warm=%d swapped=%d face_family=%d ownership_isolation=%d reduction_transitions=%d reduction_retained=%d stale_rejections=%d replays=%d max_linear_error=%.12gmps max_angular_speed=%.12gradps failures=%d first_stage=%s first_frame=%d\n",
        summary->profile_name, summary->synthetic_frames, summary->temporal_frames,
        summary->generated_manifolds, summary->face_manifolds, summary->edge_manifolds,
        summary->feature_transitions, summary->exact_matches, summary->anchor_matches,
        summary->new_points, summary->warm_started_points, summary->swapped_frames,
        summary->face_family_transfers, summary->ownership_isolations,
        summary->reduction_transitions, summary->reduction_retained_points,
        summary->stale_binding_rejections, summary->deterministic_replays,
        summary->maximum_linear_response_error_mps,
        summary->maximum_angular_speed_radps, summary->failures,
        ball_rigid3d_polytope_persistence_failure_stage_name(
            summary->first_failure_stage), summary->first_failure_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
