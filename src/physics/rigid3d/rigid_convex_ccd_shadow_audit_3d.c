#include "physics/rigid3d/rigid_convex_ccd_shadow_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_convex_motion_sample_3d.h"
#include "physics/collision3d/collision_polytope_sat_oracle_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_shadow_3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { CCD_SHADOW_FIXTURE_COUNT = 10 };

typedef struct CcdShadowFixture {
    BallRigid3DConvexCcdBodyFrame a;
    BallRigid3DConvexCcdBodyFrame b;
    BallRigid3DConvexCcdShadowKind expected_kind;
    BallRigid3DConvexCcdShadowFallback expected_fallback;
    double expected_toi;
    double toi_tolerance;
} CcdShadowFixture;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 value, double scale) {
    return ball_collision_geometry_vec3_scale(value, scale);
}

static double max_double(double a, double b) { return a > b ? a : b; }

static double vec_delta(BallCollisionVec3 a, BallCollisionVec3 b) {
    return max_double(fabs(a.x - b.x),
        max_double(fabs(a.y - b.y), fabs(a.z - b.z)));
}

static double quat_delta(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return max_double(max_double(fabs(a.w-b.w), fabs(a.x-b.x)),
        max_double(fabs(a.y-b.y), fabs(a.z-b.z)));
}

static double body_delta(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double result = 0.0;
    if (a->id != b->id || a->shape.kind != b->shape.kind ||
        a->is_static != b->is_static) return DBL_MAX;
    if (a->shape.kind == BALL_COLLISION_SHAPE_3D_SPHERE &&
        a->shape.data.sphere.radius_m != b->shape.data.sphere.radius_m)
        return DBL_MAX;
    if (a->shape.kind == BALL_COLLISION_SHAPE_3D_BOX &&
        vec_delta(a->shape.data.box.half_extents_m,
            b->shape.data.box.half_extents_m) != 0.0) return DBL_MAX;
    result = max_double(result, vec_delta(a->position_m, b->position_m));
    result = max_double(result, quat_delta(a->orientation, b->orientation));
    result = max_double(result, vec_delta(a->velocity_mps, b->velocity_mps));
    result = max_double(result,
        vec_delta(a->angular_velocity_radps, b->angular_velocity_radps));
    result = max_double(result, fabs(a->mass_kg - b->mass_kg));
    result = max_double(result, fabs(a->inverse_mass - b->inverse_mass));
    result = max_double(result,
        vec_delta(a->inertia_kg_m2, b->inertia_kg_m2));
    result = max_double(result,
        vec_delta(a->inverse_inertia, b->inverse_inertia));
    result = max_double(result,
        fabs(a->material.restitution - b->material.restitution));
    result = max_double(result, fabs(a->material.friction-b->material.friction));
    return result;
}

static double frame_delta(const BallRigid3DConvexCcdBodyFrame* a,
    const BallRigid3DConvexCcdBodyFrame* b) {
    if (a->hull != b->hull) return DBL_MAX;
    return max_double(body_delta(&a->start_body, &b->start_body),
        body_delta(&a->end_body, &b->end_body));
}

static BallCollisionVec3 frame_momentum(
    const BallRigid3DConvexCcdBodyFrame* a,
    const BallRigid3DConvexCcdBodyFrame* b) {
    return add(scale_vec(a->end_body.velocity_mps, a->end_body.mass_kg),
        scale_vec(b->end_body.velocity_mps, b->end_body.mass_kg));
}

static double body_kinetic_energy(const BallRigidBody3D* body) {
    if (body->is_static) return 0.0;
    const double linear = 0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps,
            body->velocity_mps);
    const double angular = 0.5 * (
        body->inertia_kg_m2.x * body->angular_velocity_radps.x *
            body->angular_velocity_radps.x +
        body->inertia_kg_m2.y * body->angular_velocity_radps.y *
            body->angular_velocity_radps.y +
        body->inertia_kg_m2.z * body->angular_velocity_radps.z *
            body->angular_velocity_radps.z);
    return linear + angular;
}

static double frame_energy(const BallRigid3DConvexCcdBodyFrame* a,
    const BallRigid3DConvexCcdBodyFrame* b) {
    return body_kinetic_energy(&a->end_body) +
        body_kinetic_energy(&b->end_body);
}

static bool set_end_position(BallRigid3DConvexCcdBodyFrame* frame,
    BallCollisionVec3 end_position) {
    frame->end_body.position_m = end_position;
    return ball_rigid3d_convex_ccd_body_frame_validate(frame);
}

static bool make_dynamic_sphere(int id, BallCollisionVec3 start,
    BallCollisionVec3 end, double radius,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    if (!ball_rigid_body_init_dynamic_3d(&body, id,
            ball_collision_shape_3d_sphere(radius), start,
            sub(end, start), 1.0, ball_rigid_body_material_3d_default()) ||
        !ball_rigid3d_convex_ccd_body_frame_init(
            &body, &body, NULL, out)) return false;
    return set_end_position(out, end);
}

static bool make_dynamic_box(int id, BallCollisionVec3 start,
    BallCollisionVec3 end, BallCollisionVec3 half_extents,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    if (!ball_rigid_body_init_dynamic_3d(&body, id,
            ball_collision_shape_3d_box(half_extents), start,
            sub(end, start), 1.25, ball_rigid_body_material_3d_default()) ||
        !ball_rigid3d_convex_ccd_body_frame_init(
            &body, &body, NULL, out)) return false;
    return set_end_position(out, end);
}

static bool make_static_box(int id, BallCollisionVec3 position,
    BallCollisionVec3 half_extents,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    if (!ball_rigid_body_init_static_3d(&body, id,
            ball_collision_shape_3d_box(half_extents), position,
            ball_collision_quat3d_identity(),
            ball_rigid_body_material_3d_default())) return false;
    return ball_rigid3d_convex_ccd_body_frame_init(
        &body, &body, NULL, out);
}

static bool make_dynamic_hull(int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 start, BallCollisionVec3 end,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigid3DConvexBody body;
    if (!ball_rigid3d_convex_body_init_dynamic(&body, id, hull, start,
            sub(end, start), 1.5, ball_rigid_body_material_3d_default()) ||
        !ball_rigid3d_convex_ccd_body_frame_init(
            &body.body, &body.body, hull, out)) return false;
    return set_end_position(out, end);
}

static bool make_static_hull(int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 position, BallRigid3DConvexCcdBodyFrame* out) {
    BallRigid3DConvexBody body;
    if (!ball_rigid3d_convex_body_init_static(&body, id, hull, position,
            ball_collision_quat3d_identity(),
            ball_rigid_body_material_3d_default())) return false;
    return ball_rigid3d_convex_ccd_body_frame_init(
        &body.body, &body.body, hull, out);
}

static CcdShadowFixture expected(BallRigid3DConvexCcdBodyFrame a,
    BallRigid3DConvexCcdBodyFrame b, BallRigid3DConvexCcdShadowKind kind,
    BallRigid3DConvexCcdShadowFallback fallback, double toi) {
    return (CcdShadowFixture){
        .a = a, .b = b, .expected_kind = kind,
        .expected_fallback = fallback, .expected_toi = toi,
        .toi_tolerance = 2.0e-6,
    };
}

static BallGjkShape3D interpolate_shape(
    BallGjkShape3D start, BallGjkShape3D end, double fraction) {
    const BallCollisionConvexMotion3D motion = {start, end};
    BallGjkShape3D sampled = start;
    (void)ball_collision_convex_motion_3d_sample_shape(
        &motion, fraction, &sampled);
    return sampled;
}

/* Independent polytope oracle: bracket the first separated->contact
 * transition with SAT, then refine it without calling GJK, cast, penetration,
 * or the production manifold path. */
static bool polytope_sat_first_toi(
    const BallRigid3DConvexCcdBodyFrame* a,
    const BallRigid3DConvexCcdBodyFrame* b,
    double* out_toi) {
    BallGjkShape3D a0,a1,b0,b1;
    if (out_toi==NULL ||
        !ball_rigid3d_body_gjk_shape(&a->start_body,a->hull,&a0) ||
        !ball_rigid3d_body_gjk_shape(&a->end_body,a->hull,&a1) ||
        !ball_rigid3d_body_gjk_shape(&b->start_body,b->hull,&b0) ||
        !ball_rigid3d_body_gjk_shape(&b->end_body,b->hull,&b1) ||
        a0.kind==BALL_GJK_SHAPE_3D_SPHERE ||
        b0.kind==BALL_GJK_SHAPE_3D_SPHERE) return false;
    double lower=0.0,upper=0.0;
    BallPolytopeSatOracleResult3D oracle;
    bool bracketed=false;
    for(int sample=1;sample<=1024;++sample) {
        const double fraction=(double)sample/1024.0;
        const BallGjkShape3D sa=interpolate_shape(a0,a1,fraction);
        const BallGjkShape3D sb=interpolate_shape(b0,b1,fraction);
        if(!ball_polytope_sat_oracle_3d(&sa,&sb,&oracle) ||
            !ball_polytope_sat_oracle_result_3d_validate(&oracle)) return false;
        if(oracle.kind!=BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED) {
            lower=(double)(sample-1)/1024.0;
            upper=fraction;
            bracketed=true;
            break;
        }
    }
    if(!bracketed) return false;
    for(int iteration=0;iteration<56;++iteration) {
        const double middle=0.5*(lower+upper);
        const BallGjkShape3D sa=interpolate_shape(a0,a1,middle);
        const BallGjkShape3D sb=interpolate_shape(b0,b1,middle);
        if(!ball_polytope_sat_oracle_3d(&sa,&sb,&oracle) ||
            !ball_polytope_sat_oracle_result_3d_validate(&oracle)) return false;
        if(oracle.kind==BALL_POLYTOPE_SAT_ORACLE_3D_SEPARATED) lower=middle;
        else upper=middle;
    }
    *out_toi=upper;
    return isfinite(*out_toi)&&*out_toi>=0.0&&*out_toi<=1.0;
}

static bool build_fixtures(CcdShadowFixture out[CCD_SHADOW_FIXTURE_COUNT],
    BallCollisionConvexHull3D* wedge,
    BallCollisionConvexHull3D* beveled) {
    if (out == NULL || !ball_collision_convex_hull_3d_wedge_fixture(wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(beveled)) return false;
    BallRigid3DConvexCcdBodyFrame a, b;
    int index = 0;
    if (!make_dynamic_sphere(12001, (BallCollisionVec3){-2.2,0,0},
            (BallCollisionVec3){2.2,0,0}, 0.2, &a) ||
        !make_static_box(12002, (BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.1,0.8,0.8}, &b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,1.9/4.4);
    if (!make_dynamic_box(12003, (BallCollisionVec3){-2.2,-0.4,0},
            (BallCollisionVec3){2.2,-0.4,0},
            (BallCollisionVec3){0.2,0.2,0.2}, &a) ||
        !make_static_hull(12004,wedge,(BallCollisionVec3){0,0,0},&b))
        return false;
    const double wedge_left_from_com =
        wedge->local_aabb.min_m.x - wedge->local_centroid_m.x;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        /* Independent support-projection oracle: body position is COM, so
         * translate the descriptor AABB support by its validated centroid. */
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,
        (wedge_left_from_com - 0.2 + 2.2) / 4.4);
    if (!make_dynamic_hull(12005,wedge,(BallCollisionVec3){-2.4,0,0},
            (BallCollisionVec3){2.4,0,0},&a) ||
        !make_static_hull(12006,beveled,(BallCollisionVec3){0,0,0},&b))
        return false;
    double wedge_beveled_toi=0.0;
    if(!polytope_sat_first_toi(&a,&b,&wedge_beveled_toi)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,
        wedge_beveled_toi);
    if (!make_dynamic_sphere(12007,(BallCollisionVec3){-2,0,0},
            (BallCollisionVec3){2,0,0},0.25,&a) ||
        !make_dynamic_sphere(12008,(BallCollisionVec3){1,0,0},
            (BallCollisionVec3){-1,0,0},0.25,&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,2.5/6.0);
    if (!make_dynamic_sphere(12009,(BallCollisionVec3){-2,0,0},
            (BallCollisionVec3){0,0,0},0.2,&a) ||
        !make_static_box(12010,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,0.75);
    if (!make_dynamic_sphere(12011,(BallCollisionVec3){-1.0,0,0},
            (BallCollisionVec3){-1.1,0,0},0.2,&a) ||
        !make_static_box(12012,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,1.0);
    if (!make_dynamic_sphere(12013,(BallCollisionVec3){-2,0.55,0},
            (BallCollisionVec3){2,0.55,0},0.2,&a) ||
        !make_static_box(12014,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,1.0);
    if (!make_dynamic_box(12015,(BallCollisionVec3){-2.2,-0.4,0},
            (BallCollisionVec3){2.2,-0.4,0},
            (BallCollisionVec3){0.2,0.2,0.2},&a) ||
        !make_static_hull(12016,wedge,(BallCollisionVec3){0,0,0},&b))
        return false;
    a.end_body.orientation = (BallCollisionQuat3D){
        0.9238795325112867,0,0,0.3826834323650898};
    if (!ball_rigid3d_convex_ccd_body_frame_validate(&a)) return false;
    double rotating_box_toi=0.0;
    if(!polytope_sat_first_toi(&a,&b,&rotating_box_toi)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,rotating_box_toi);
    if (!make_dynamic_sphere(12017,(BallCollisionVec3){-0.4,0,0},
            (BallCollisionVec3){-1.0,0,0},0.2,&a) ||
        !make_static_box(12018,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,0.0);
    if (!make_dynamic_sphere(12019,(BallCollisionVec3){-0.5,0,0},
            (BallCollisionVec3){-1.1,0,0},0.2,&a) ||
        !make_static_box(12020,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&b)) return false;
    out[index++] = expected(a,b,BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE,0.0);
    return index == CCD_SHADOW_FIXTURE_COUNT;
}

static void fail(BallRigid3DConvexCcdShadowAuditSummary* summary,
    BallRigid3DConvexCcdShadowAuditFailureStage stage, int fixture) {
    ++summary->failures;
    if (summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_fixture = fixture;
    }
}

static void count_result(BallRigid3DConvexCcdShadowAuditSummary* summary,
    const BallRigid3DConvexCcdShadowResult* result) {
    ++summary->shadow_queries;
    if (result->motion.ccd_required) ++summary->ccd_required;
    if (result->cast_attempted) ++summary->cast_attempts;
    if (result->cast.rotational_motion_used) ++summary->rotational_casts;
    if (result->endpoint_contact) ++summary->endpoint_contacts;
    if (result->endpoint_manifold_valid) ++summary->endpoint_manifolds;
    if (result->toi_manifold_valid) {
        ++summary->toi_manifolds;
        summary->toi_manifold_points += result->toi_manifold.point_count;
    }
    if (result->endpoint_miss_recovered)
        ++summary->endpoint_misses_recovered;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT)
        ++summary->toi_contacts;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY)
        ++summary->discrete_only;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT)
        ++summary->no_hits;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT)
        ++summary->initial_contacts;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK) {
        ++summary->fallbacks;
        if (result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_UNSUPPORTED_ROTATION)
            ++summary->rotation_fallbacks;
    }
    if (result->manifold_probe_iterations > summary->maximum_probe_iterations)
        summary->maximum_probe_iterations = result->manifold_probe_iterations;
    if (result->manifold_probe_advance_fraction >
        summary->maximum_probe_advance_fraction)
        summary->maximum_probe_advance_fraction =
            result->manifold_probe_advance_fraction;
}

static void check_immutability(BallRigid3DConvexCcdShadowAuditSummary* summary,
    const BallRigid3DConvexCcdBodyFrame* before_a,
    const BallRigid3DConvexCcdBodyFrame* before_b,
    const BallRigid3DConvexCcdBodyFrame* after_a,
    const BallRigid3DConvexCcdBodyFrame* after_b, int fixture) {
    const double state = max_double(frame_delta(before_a,after_a),
        frame_delta(before_b,after_b));
    const double momentum = vec_delta(frame_momentum(before_a,before_b),
        frame_momentum(after_a,after_b));
    const double energy = fabs(frame_energy(before_a,before_b)-
        frame_energy(after_a,after_b));
    summary->maximum_state_mutation = max_double(
        summary->maximum_state_mutation,state);
    summary->maximum_momentum_mutation_kg_mps = max_double(
        summary->maximum_momentum_mutation_kg_mps,momentum);
    summary->maximum_kinetic_energy_mutation_j = max_double(
        summary->maximum_kinetic_energy_mutation_j,energy);
    if (state == 0.0) ++summary->immutability_checks;
    else fail(summary,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_IMMUTABILITY,fixture);
    if (momentum == 0.0) ++summary->momentum_checks;
    else fail(summary,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_IMMUTABILITY,fixture);
    if (energy == 0.0) ++summary->kinetic_energy_checks;
    else fail(summary,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_IMMUTABILITY,fixture);
}

static bool invalid_diagnostics(
    BallRigid3DConvexCcdShadowAuditSummary* summary,
    const CcdShadowFixture* fixture,
    const BallRigid3DConvexCcdShadowConfig* config) {
    BallRigid3DConvexCcdShadowResult result;
    memset(&result,0x5a,sizeof(result));
    ++summary->invalid_injections;
    if (!ball_rigid3d_convex_ccd_shadow_pair(NULL,&fixture->b,config,&result) &&
        ball_rigid3d_convex_ccd_shadow_result_validate(&result) &&
        result.failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_ARGUMENT)
        ++summary->atomic_diagnostics;
    BallRigid3DConvexCcdShadowConfig invalid_config = *config;
    invalid_config.initial_manifold_probe_fraction = 0.0;
    memset(&result,0x5a,sizeof(result));
    ++summary->invalid_injections;
    if (!ball_rigid3d_convex_ccd_shadow_pair(&fixture->a,&fixture->b,
            &invalid_config,&result) &&
        ball_rigid3d_convex_ccd_shadow_result_validate(&result) &&
        result.failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_CONFIG)
        ++summary->atomic_diagnostics;
    BallRigid3DConvexCcdBodyFrame invalid_frame = fixture->a;
    ++invalid_frame.end_body.id;
    memset(&result,0x5a,sizeof(result));
    ++summary->invalid_injections;
    if (!ball_rigid3d_convex_ccd_shadow_pair(&invalid_frame,&fixture->b,
            config,&result) &&
        ball_rigid3d_convex_ccd_shadow_result_validate(&result) &&
        result.failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_BODY_FRAME)
        ++summary->atomic_diagnostics;
    BallRigid3DConvexCcdBodyFrame invalid_pair = fixture->b;
    invalid_pair.start_body.id = fixture->a.start_body.id;
    invalid_pair.end_body.id = fixture->a.end_body.id;
    memset(&result,0x5a,sizeof(result));
    ++summary->invalid_injections;
    if (!ball_rigid3d_convex_ccd_shadow_pair(&fixture->a,&invalid_pair,
            config,&result) &&
        ball_rigid3d_convex_ccd_shadow_result_validate(&result) &&
        result.failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_PAIR)
        ++summary->atomic_diagnostics;
    return summary->invalid_injections == summary->atomic_diagnostics;
}

static bool forced_fallbacks(
    BallRigid3DConvexCcdShadowAuditSummary* summary,
    const CcdShadowFixture fixtures[CCD_SHADOW_FIXTURE_COUNT],
    const BallRigid3DConvexCcdShadowConfig* base) {
    BallRigid3DConvexCcdShadowResult result;
    BallRigid3DConvexCcdShadowConfig config = *base;
    config.cast.cast_iteration_limit = 1;
    BallRigid3DConvexCcdBodyFrame a,b;
    if (!make_dynamic_sphere(12101,(BallCollisionVec3){-3,0.49,0},
            (BallCollisionVec3){3,0.49,0},0.25,&a) ||
        !make_static_box(12102,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.25,0.25,0.25},&b)) return false;
    if (ball_rigid3d_convex_ccd_shadow_pair(&a,&b,&config,&result) &&
        result.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
        result.fallback_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT)
        ++summary->forced_cast_iteration_fallbacks;
    config = *base;
    config.cast.distance_config.iteration_limit = 1;
    if (ball_rigid3d_convex_ccd_shadow_pair(&fixtures[2].a,&fixtures[2].b,
            &config,&result) &&
        result.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
        result.fallback_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_DISTANCE_ITERATION_LIMIT)
        ++summary->forced_distance_iteration_fallbacks;
    config = *base;
    config.initial_manifold_probe_fraction = 1.0e-15;
    config.maximum_manifold_probe_fraction = 1.0e-15;
    if (ball_rigid3d_convex_ccd_shadow_pair(&fixtures[0].a,&fixtures[0].b,
            &config,&result) &&
        result.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
        result.fallback_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED)
        ++summary->forced_probe_exhausted_fallbacks;
    return summary->forced_cast_iteration_fallbacks == 1 &&
        summary->forced_distance_iteration_fallbacks == 1 &&
        summary->forced_probe_exhausted_fallbacks == 1;
}

const char* ball_rigid3d_convex_ccd_shadow_audit_failure_stage_name(
    BallRigid3DConvexCcdShadowAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_PROFILE:
            return "profile";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_FIXTURE:
            return "fixture";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_QUERY:
            return "query";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_KIND: return "kind";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_ORACLE:
            return "oracle";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_MANIFOLD:
            return "manifold";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_IMMUTABILITY:
            return "immutability";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_DIAGNOSTIC:
            return "diagnostic";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_WORLD:
            return "world";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_shadow_audit_run(const char* profile_name,
    BallRigid3DConvexCcdShadowAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DConvexCcdShadowAuditSummary summary = {
        .profile_name = profile_name,
        .minimum_normal_alignment = 1.0,
        .first_failure_fixture = -1,
    };
    if (profile_name == NULL ||
        strcmp(profile_name,"convex_ccd_shadow_v1") != 0) {
        fail(&summary,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_PROFILE,-1);
        *out_summary = summary;
        return true;
    }
    CcdShadowFixture fixtures[CCD_SHADOW_FIXTURE_COUNT];
    BallCollisionConvexHull3D wedge,beveled;
    if (!build_fixtures(fixtures,&wedge,&beveled)) {
        fail(&summary,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_FIXTURE,-1);
        *out_summary = summary;
        return true;
    }
    summary.fixture_count = CCD_SHADOW_FIXTURE_COUNT;
    const BallRigid3DConvexCcdShadowConfig config =
        ball_rigid3d_convex_ccd_shadow_default_config();
    for (int i=0;i<CCD_SHADOW_FIXTURE_COUNT;++i) {
        const BallRigid3DConvexCcdBodyFrame before_a=fixtures[i].a;
        const BallRigid3DConvexCcdBodyFrame before_b=fixtures[i].b;
        BallRigid3DConvexCcdShadowResult result;
        if (!ball_rigid3d_convex_ccd_shadow_pair(&fixtures[i].a,&fixtures[i].b,
                &config,&result) ||
            !ball_rigid3d_convex_ccd_shadow_result_validate(&result)) {
            fail(&summary,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_QUERY,i);
            continue;
        }
        count_result(&summary,&result);
        check_immutability(&summary,&before_a,&before_b,
            &fixtures[i].a,&fixtures[i].b,i);
        if (result.kind != fixtures[i].expected_kind ||
            result.fallback_kind != fixtures[i].expected_fallback)
            fail(&summary,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_KIND,i);
        if (result.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT) {
            ++summary.oracle_comparisons;
            const double error=fabs(result.cast.toi_fraction-
                fixtures[i].expected_toi);
            summary.maximum_toi_error=max_double(summary.maximum_toi_error,error);
            if (error<=fixtures[i].toi_tolerance &&
                result.cast.toi_fraction<=fixtures[i].expected_toi+2.0e-7)
                ++summary.oracle_matches;
            else fail(&summary,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_ORACLE,i);
            ++summary.normal_checks;
            ++summary.witness_checks;
            summary.minimum_normal_alignment=fmin(
                summary.minimum_normal_alignment,
                result.cast_manifold_normal_alignment);
            summary.maximum_normal_witness_offset_m=max_double(
                summary.maximum_normal_witness_offset_m,
                result.normal_witness_offset_m);
            if (result.cast_manifold_normal_alignment<0.80 ||
                result.normal_witness_offset_m>0.02 ||
                result.relative_normal_motion_m<=0.0)
                fail(&summary,
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_MANIFOLD,i);
        }
    }
    if (!invalid_diagnostics(&summary,&fixtures[0],&config) ||
        !forced_fallbacks(&summary,fixtures,&config))
        fail(&summary,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_DIAGNOSTIC,-1);
    if (!ball_rigid3d_convex_ccd_shadow_world_audit_run(&summary.world) ||
        !ball_rigid3d_convex_ccd_shadow_world_audit_summary_validate(
            &summary.world))
        fail(&summary,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_WORLD,-1);
    *out_summary=summary;
    return true;
}

bool ball_rigid3d_convex_ccd_shadow_audit_summary_validate(
    const BallRigid3DConvexCcdShadowAuditSummary* summary) {
    return summary!=NULL && summary->profile_name!=NULL &&
        strcmp(summary->profile_name,"convex_ccd_shadow_v1")==0 &&
        summary->fixture_count==CCD_SHADOW_FIXTURE_COUNT &&
        summary->shadow_queries==CCD_SHADOW_FIXTURE_COUNT &&
        summary->ccd_required==9 && summary->cast_attempts==9 &&
        summary->toi_contacts==6 && summary->endpoint_misses_recovered==5 &&
        summary->endpoint_contacts==1 && summary->endpoint_manifolds==1 &&
        summary->toi_manifolds==7 && summary->toi_manifold_points>=7 &&
        summary->discrete_only==1 && summary->no_hits==1 &&
        summary->initial_contacts==2 && summary->fallbacks==0 &&
        summary->rotation_fallbacks==0 && summary->rotational_casts==1 &&
        summary->oracle_comparisons==6 &&
        summary->oracle_matches==6 && summary->normal_checks==6 &&
        summary->witness_checks==6 && summary->immutability_checks==10 &&
        summary->momentum_checks==10 && summary->kinetic_energy_checks==10 &&
        summary->invalid_injections==4 && summary->atomic_diagnostics==4 &&
        summary->forced_cast_iteration_fallbacks==1 &&
        summary->forced_distance_iteration_fallbacks==1 &&
        summary->forced_probe_exhausted_fallbacks==1 &&
        summary->maximum_probe_iterations>=1 &&
        isfinite(summary->maximum_probe_advance_fraction) &&
        summary->maximum_probe_advance_fraction<=1.0e-3 &&
        isfinite(summary->maximum_toi_error) &&
        summary->maximum_toi_error<=2.0e-6 &&
        isfinite(summary->minimum_normal_alignment) &&
        summary->minimum_normal_alignment>=0.80 &&
        isfinite(summary->maximum_normal_witness_offset_m) &&
        summary->maximum_normal_witness_offset_m<=0.02 &&
        summary->maximum_state_mutation==0.0 &&
        summary->maximum_momentum_mutation_kg_mps==0.0 &&
        summary->maximum_kinetic_energy_mutation_j==0.0 &&
        ball_rigid3d_convex_ccd_shadow_world_audit_summary_validate(
            &summary->world) &&
        summary->failures==0 && summary->first_failure_stage==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_NONE &&
        summary->first_failure_fixture==-1;
}

bool ball_rigid3d_convex_ccd_shadow_audit_summary_write(
    const BallRigid3DConvexCcdShadowAuditSummary* s,
    char* buffer,size_t buffer_size) {
    if (s==NULL||buffer==NULL||buffer_size==0) return false;
    const int written=snprintf(buffer,buffer_size,
        "rigid3d_convex_ccd_shadow profile=%s fixtures=%d queries=%d ccd_required=%d casts=%d rotational_casts=%d toi_contacts=%d endpoint_misses_recovered=%d endpoint_contacts=%d endpoint_manifolds=%d toi_manifolds=%d toi_points=%d discrete_only=%d no_hits=%d initial_contacts=%d fallbacks=%d rotation_fallbacks=%d oracle=%d/%d normal_checks=%d witness_checks=%d immutability=%d momentum=%d energy=%d invalid_injections=%d atomic_diagnostics=%d forced_cast_limit=%d forced_distance_limit=%d forced_probe_exhausted=%d max_probe_iterations=%d max_probe_advance=%.12g max_toi_error=%.12g min_normal_alignment=%.12g max_normal_witness_offset=%.12gm max_state_mutation=%.12g max_momentum_mutation=%.12gkg_mps max_energy_mutation=%.12gJ world_runs=%d world_bodies=%d world_pairs=%d/%d world_static_skips=%d world_ccd_required=%d world_casts=%d world_discrete=%d world_no_hits=%d world_initial=%d world_toi=%d world_fallbacks=%d world_endpoint_contacts=%d world_recovered=%d world_manifolds=%d world_direct=%d world_reordered=%d world_order=%d world_earliest=%d/%d world_capacity=%d/%d/%d/%d world_immutability=%d/%d/%d world_invalid=%d world_atomic=%d world_max_state_mutation=%.12g world_max_momentum_mutation=%.12gkg_mps world_max_energy_mutation=%.12gJ world_failures=%d failures=%d first_stage=%s first_fixture=%d\n",
        s->profile_name!=NULL?s->profile_name:"none",s->fixture_count,
        s->shadow_queries,s->ccd_required,s->cast_attempts,s->rotational_casts,
        s->toi_contacts,
        s->endpoint_misses_recovered,s->endpoint_contacts,
        s->endpoint_manifolds,s->toi_manifolds,s->toi_manifold_points,
        s->discrete_only,s->no_hits,s->initial_contacts,s->fallbacks,
        s->rotation_fallbacks,s->oracle_matches,s->oracle_comparisons,
        s->normal_checks,s->witness_checks,s->immutability_checks,
        s->momentum_checks,s->kinetic_energy_checks,s->invalid_injections,
        s->atomic_diagnostics,s->forced_cast_iteration_fallbacks,
        s->forced_distance_iteration_fallbacks,
        s->forced_probe_exhausted_fallbacks,s->maximum_probe_iterations,
        s->maximum_probe_advance_fraction,s->maximum_toi_error,
        s->minimum_normal_alignment,s->maximum_normal_witness_offset_m,
        s->maximum_state_mutation,s->maximum_momentum_mutation_kg_mps,
        s->maximum_kinetic_energy_mutation_j,s->world.world_runs,
        s->world.body_count,s->world.evaluated_pairs,s->world.unordered_pairs,
        s->world.static_pair_skips,s->world.ccd_required,
        s->world.cast_attempts,s->world.discrete_only,s->world.no_hits,
        s->world.initial_contacts,s->world.toi_contacts,s->world.fallbacks,
        s->world.endpoint_contacts,s->world.endpoint_misses_recovered,
        s->world.manifold_events,s->world.direct_pair_matches,
        s->world.reordered_pair_matches,s->world.stable_order_checks,
        s->world.earliest_contact_checks,s->world.earliest_manifold_checks,
        s->world.capacity_runs,s->world.capacity_body_count,
        s->world.capacity_pairs,s->world.capacity_order_checks,
        s->world.immutability_checks,s->world.momentum_checks,
        s->world.kinetic_energy_checks,s->world.invalid_injections,
        s->world.atomic_diagnostics,s->world.maximum_state_mutation,
        s->world.maximum_momentum_mutation_kg_mps,
        s->world.maximum_kinetic_energy_mutation_j,s->world.failures,
        s->failures,
        ball_rigid3d_convex_ccd_shadow_audit_failure_stage_name(
            s->first_failure_stage),s->first_failure_fixture);
    return written>=0&&(size_t)written<buffer_size;
}
