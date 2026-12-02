#include "physics/rigid3d/rigid_convex_ccd_shadow_world_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_shadow_world_3d.h"

#include <float.h>
#include <math.h>
#include <string.h>

enum { WORLD_AUDIT_BODY_COUNT = 6 };

static double maximum(double a, double b) { return a > b ? a : b; }

static double vec_delta(BallCollisionVec3 a, BallCollisionVec3 b) {
    return maximum(fabs(a.x-b.x), maximum(fabs(a.y-b.y), fabs(a.z-b.z)));
}

static double quat_delta(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return maximum(maximum(fabs(a.w-b.w), fabs(a.x-b.x)),
        maximum(fabs(a.y-b.y), fabs(a.z-b.z)));
}

static double body_delta(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    if (a->id != b->id || a->is_static != b->is_static ||
        a->shape.kind != b->shape.kind) return DBL_MAX;
    double result = maximum(vec_delta(a->position_m,b->position_m),
        quat_delta(a->orientation,b->orientation));
    result = maximum(result,vec_delta(a->velocity_mps,b->velocity_mps));
    result = maximum(result,
        vec_delta(a->angular_velocity_radps,b->angular_velocity_radps));
    result = maximum(result,fabs(a->mass_kg-b->mass_kg));
    result = maximum(result,fabs(a->inverse_mass-b->inverse_mass));
    result = maximum(result,vec_delta(a->inertia_kg_m2,b->inertia_kg_m2));
    result = maximum(result,vec_delta(a->inverse_inertia,b->inverse_inertia));
    if (a->shape.kind == BALL_COLLISION_SHAPE_3D_SPHERE)
        result = maximum(result,fabs(a->shape.data.sphere.radius_m-
            b->shape.data.sphere.radius_m));
    else result = maximum(result,vec_delta(a->shape.data.box.half_extents_m,
        b->shape.data.box.half_extents_m));
    return result;
}

static double frame_delta(const BallRigid3DConvexCcdBodyFrame* a,
    const BallRigid3DConvexCcdBodyFrame* b) {
    if (a->hull != b->hull) return DBL_MAX;
    return maximum(body_delta(&a->start_body,&b->start_body),
        body_delta(&a->end_body,&b->end_body));
}

static BallCollisionVec3 total_momentum(
    const BallRigid3DConvexCcdBodyFrame* frames) {
    BallCollisionVec3 result=ball_collision_vec3(0,0,0);
    for (int i=0;i<WORLD_AUDIT_BODY_COUNT;++i) {
        const BallRigidBody3D* body=&frames[i].end_body;
        if (!body->is_static) result=ball_collision_geometry_vec3_add(result,
            ball_collision_geometry_vec3_scale(
                body->velocity_mps,body->mass_kg));
    }
    return result;
}

static double total_energy(const BallRigid3DConvexCcdBodyFrame* frames) {
    double result=0.0;
    for (int i=0;i<WORLD_AUDIT_BODY_COUNT;++i) {
        const BallRigidBody3D* body=&frames[i].end_body;
        if (body->is_static) continue;
        result += 0.5*body->mass_kg*
            ball_collision_geometry_vec3_dot(
                body->velocity_mps,body->velocity_mps);
        result += 0.5*(
            body->inertia_kg_m2.x*body->angular_velocity_radps.x*
                body->angular_velocity_radps.x+
            body->inertia_kg_m2.y*body->angular_velocity_radps.y*
                body->angular_velocity_radps.y+
            body->inertia_kg_m2.z*body->angular_velocity_radps.z*
                body->angular_velocity_radps.z);
    }
    return result;
}

static bool body_frame(BallRigidBody3D body, BallCollisionVec3 end,
    const BallCollisionConvexHull3D* hull,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D end_body=body;
    end_body.position_m=end;
    return ball_rigid3d_convex_ccd_body_frame_init(&body,&end_body,hull,out);
}

static bool dynamic_sphere(int id, BallCollisionVec3 start,
    BallCollisionVec3 end, double radius,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    return ball_rigid_body_init_dynamic_3d(&body,id,
            ball_collision_shape_3d_sphere(radius),start,
            ball_collision_geometry_vec3_sub(end,start),1.0,
            ball_rigid_body_material_3d_default()) &&
        body_frame(body,end,NULL,out);
}

static bool dynamic_box(int id, BallCollisionVec3 start,
    BallCollisionVec3 end, BallCollisionVec3 half_extents,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    return ball_rigid_body_init_dynamic_3d(&body,id,
            ball_collision_shape_3d_box(half_extents),start,
            ball_collision_geometry_vec3_sub(end,start),1.25,
            ball_rigid_body_material_3d_default()) &&
        body_frame(body,end,NULL,out);
}

static bool static_box(int id, BallCollisionVec3 position,
    BallCollisionVec3 half_extents,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigidBody3D body;
    return ball_rigid_body_init_static_3d(&body,id,
            ball_collision_shape_3d_box(half_extents),position,
            ball_collision_quat3d_identity(),
            ball_rigid_body_material_3d_default()) &&
        body_frame(body,position,NULL,out);
}

static bool static_hull(int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 position,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigid3DConvexBody body;
    return ball_rigid3d_convex_body_init_static(&body,id,hull,position,
            ball_collision_quat3d_identity(),
            ball_rigid_body_material_3d_default()) &&
        body_frame(body.body,position,hull,out);
}

static bool dynamic_hull(int id, const BallCollisionConvexHull3D* hull,
    BallCollisionVec3 start, BallCollisionVec3 end,
    BallRigid3DConvexCcdBodyFrame* out) {
    BallRigid3DConvexBody body;
    return ball_rigid3d_convex_body_init_dynamic(&body,id,hull,start,
            ball_collision_geometry_vec3_sub(end,start),1.5,
            ball_rigid_body_material_3d_default()) &&
        body_frame(body.body,end,hull,out);
}

static bool build_world(BallRigid3DConvexCcdBodyFrame* frames,
    BallCollisionConvexHull3D* wedge,
    BallCollisionConvexHull3D* beveled) {
    if (!ball_collision_convex_hull_3d_wedge_fixture(wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(beveled) ||
        !dynamic_sphere(20001,(BallCollisionVec3){-2,0,0},
            (BallCollisionVec3){2,0,0},0.2,&frames[0]) ||
        !static_box(20002,(BallCollisionVec3){0,0,0},
            (BallCollisionVec3){0.3,0.3,0.3},&frames[1]) ||
        !dynamic_sphere(20003,(BallCollisionVec3){-1,4,0},
            (BallCollisionVec3){-1.1,4,0},0.2,&frames[2]) ||
        !static_hull(20004,wedge,(BallCollisionVec3){0,8,0},&frames[3]) ||
        !dynamic_box(20005,(BallCollisionVec3){-2.2,7.55,0},
            (BallCollisionVec3){2.2,7.55,0},
            (BallCollisionVec3){0.2,0.2,0.2},&frames[4]) ||
        !dynamic_hull(20006,beveled,(BallCollisionVec3){-2,12,0},
            (BallCollisionVec3){2,12,0},&frames[5])) return false;
    frames[4].end_body.orientation=(BallCollisionQuat3D){
        0.9238795325112867,0,0,0.3826834323650898};
    return ball_rigid3d_convex_ccd_body_frame_validate(&frames[4]);
}

static bool same_pair(const BallRigid3DConvexCcdShadowResult* a,
    const BallRigid3DConvexCcdShadowResult* b) {
    return a->body_a_id==b->body_a_id && a->body_b_id==b->body_b_id &&
        a->kind==b->kind && a->failure_kind==b->failure_kind &&
        a->fallback_kind==b->fallback_kind &&
        a->motion.ccd_required==b->motion.ccd_required &&
        a->cast_attempted==b->cast_attempted &&
        a->endpoint_contact==b->endpoint_contact &&
        a->endpoint_miss_recovered==b->endpoint_miss_recovered &&
        a->toi_manifold_valid==b->toi_manifold_valid &&
        (!a->cast_attempted || (a->cast.kind==b->cast.kind &&
         fabs(a->cast.toi_fraction-b->cast.toi_fraction)<=1.0e-12));
}

static void check_fail(BallRigid3DConvexCcdShadowWorldAuditSummary* summary,
    bool call_result, const BallRigid3DConvexCcdShadowWorldResult* result,
    BallRigid3DConvexCcdShadowWorldFailure expected) {
    ++summary->invalid_injections;
    if (!call_result &&
        ball_rigid3d_convex_ccd_shadow_world_result_validate(result) &&
        result->failure_kind==expected) ++summary->atomic_diagnostics;
    else ++summary->failures;
}

bool ball_rigid3d_convex_ccd_shadow_world_audit_run(
    BallRigid3DConvexCcdShadowWorldAuditSummary* out_summary) {
    if (out_summary==NULL) return false;
    BallRigid3DConvexCcdShadowWorldAuditSummary summary={0};
    BallCollisionConvexHull3D wedge,beveled;
    BallRigid3DConvexCcdBodyFrame frames[WORLD_AUDIT_BODY_COUNT];
    if (!build_world(frames,&wedge,&beveled)) {
        summary.failures=1;
        *out_summary=summary;
        return true;
    }
    const BallRigid3DConvexCcdBodyFrame before[WORLD_AUDIT_BODY_COUNT]={
        frames[0],frames[1],frames[2],frames[3],frames[4],frames[5]};
    const BallCollisionVec3 momentum_before=total_momentum(frames);
    const double energy_before=total_energy(frames);
    const BallRigid3DConvexCcdShadowWorldConfig config=
        ball_rigid3d_convex_ccd_shadow_world_default_config();
    BallRigid3DConvexCcdShadowWorldResult result;
    if (!ball_rigid3d_convex_ccd_shadow_world_run(
            frames,WORLD_AUDIT_BODY_COUNT,&config,&result) ||
        !ball_rigid3d_convex_ccd_shadow_world_result_validate(&result)) {
        summary.failures=1;
        *out_summary=summary;
        return true;
    }
    summary.world_runs=1;
    summary.body_count=result.body_count;
    summary.unordered_pairs=result.unordered_pair_count;
    summary.static_pair_skips=result.static_pair_skips;
    summary.evaluated_pairs=result.evaluated_pair_count;
    summary.ccd_required=result.ccd_required_count;
    summary.cast_attempts=result.cast_attempt_count;
    summary.discrete_only=result.discrete_only_count;
    summary.no_hits=result.no_hit_count;
    summary.initial_contacts=result.initial_contact_count;
    summary.toi_contacts=result.toi_contact_count;
    summary.fallbacks=result.fallback_count;
    summary.endpoint_contacts=result.endpoint_contact_count;
    summary.endpoint_misses_recovered=result.endpoint_miss_recovered_count;
    summary.manifold_events=result.manifold_event_count;
    for (int i=0;i<result.evaluated_pair_count;++i) {
        const BallRigid3DConvexCcdShadowResult* pair=&result.pairs[i];
        const BallRigid3DConvexCcdBodyFrame* a=NULL;
        const BallRigid3DConvexCcdBodyFrame* b=NULL;
        for (int j=0;j<WORLD_AUDIT_BODY_COUNT;++j) {
            if (frames[j].start_body.id==pair->body_a_id) a=&frames[j];
            if (frames[j].start_body.id==pair->body_b_id) b=&frames[j];
        }
        BallRigid3DConvexCcdShadowResult direct;
        if (a!=NULL && b!=NULL && ball_rigid3d_convex_ccd_shadow_pair(
                a,b,&config.pair,&direct) && same_pair(pair,&direct))
            ++summary.direct_pair_matches;
        else ++summary.failures;
        if (i==0 || (result.pairs[i-1].body_a_id<pair->body_a_id ||
            (result.pairs[i-1].body_a_id==pair->body_a_id &&
             result.pairs[i-1].body_b_id<pair->body_b_id)))
            ++summary.stable_order_checks;
        else ++summary.failures;
    }
    BallRigid3DConvexCcdBodyFrame reverse[WORLD_AUDIT_BODY_COUNT];
    for (int i=0;i<WORLD_AUDIT_BODY_COUNT;++i)
        reverse[i]=frames[WORLD_AUDIT_BODY_COUNT-1-i];
    BallRigid3DConvexCcdShadowWorldResult reordered;
    if (ball_rigid3d_convex_ccd_shadow_world_run(
            reverse,WORLD_AUDIT_BODY_COUNT,&config,&reordered) &&
        ball_rigid3d_convex_ccd_shadow_world_result_validate(&reordered) &&
        reordered.evaluated_pair_count==result.evaluated_pair_count) {
        for (int i=0;i<result.evaluated_pair_count;++i) {
            if (same_pair(&result.pairs[i],&reordered.pairs[i]))
                ++summary.reordered_pair_matches;
            else ++summary.failures;
        }
    } else ++summary.failures;
    if (result.earliest_contact_pair_index>=0 &&
        result.pairs[result.earliest_contact_pair_index].kind==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT)
        ++summary.earliest_contact_checks;
    else ++summary.failures;
    if (result.earliest_manifold_pair_index==
            result.earliest_contact_pair_index &&
        result.manifold_event_count>0)
        ++summary.earliest_manifold_checks;
    else ++summary.failures;
    BallRigid3DConvexCcdBodyFrame capacity_frames[
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
    bool capacity_fixture_valid=true;
    for (int i=0;i<BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES;++i) {
        const BallCollisionVec3 position={(double)i*3.0,20.0,0.0};
        if (!dynamic_sphere(20100+i,position,position,0.2,
                &capacity_frames[i])) capacity_fixture_valid=false;
    }
    BallRigid3DConvexCcdShadowWorldResult capacity_result;
    if (capacity_fixture_valid && ball_rigid3d_convex_ccd_shadow_world_run(
            capacity_frames,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES,
            &config,&capacity_result) &&
        ball_rigid3d_convex_ccd_shadow_world_result_validate(
            &capacity_result)) {
        summary.capacity_runs=1;
        summary.capacity_body_count=capacity_result.body_count;
        summary.capacity_pairs=capacity_result.evaluated_pair_count;
        for (int i=0;i<capacity_result.evaluated_pair_count;++i) {
            if (capacity_result.pairs[i].kind==
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY)
                ++summary.capacity_order_checks;
            else ++summary.failures;
        }
    } else ++summary.failures;
    double state_mutation=0.0;
    for (int i=0;i<WORLD_AUDIT_BODY_COUNT;++i)
        state_mutation=maximum(state_mutation,frame_delta(&before[i],&frames[i]));
    summary.maximum_state_mutation=state_mutation;
    summary.maximum_momentum_mutation_kg_mps=vec_delta(
        momentum_before,total_momentum(frames));
    summary.maximum_kinetic_energy_mutation_j=fabs(
        energy_before-total_energy(frames));
    if (state_mutation==0.0) ++summary.immutability_checks;
    else ++summary.failures;
    if (summary.maximum_momentum_mutation_kg_mps==0.0)
        ++summary.momentum_checks;
    else ++summary.failures;
    if (summary.maximum_kinetic_energy_mutation_j==0.0)
        ++summary.kinetic_energy_checks;
    else ++summary.failures;
    BallRigid3DConvexCcdShadowWorldResult invalid;
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        NULL,WORLD_AUDIT_BODY_COUNT,&config,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_ARGUMENT);
    BallRigid3DConvexCcdBodyFrame bad[WORLD_AUDIT_BODY_COUNT];
    memcpy(bad,frames,sizeof(bad));
    bad[1].start_body.id=bad[0].start_body.id;
    bad[1].end_body.id=bad[0].end_body.id;
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        bad,WORLD_AUDIT_BODY_COUNT,&config,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_DUPLICATE_BODY_ID);
    memcpy(bad,frames,sizeof(bad));
    ++bad[2].end_body.id;
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        bad,WORLD_AUDIT_BODY_COUNT,&config,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_FRAME);
    BallRigid3DConvexCcdShadowWorldConfig small=config;
    small.pair_capacity=result.evaluated_pair_count-1;
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        frames,WORLD_AUDIT_BODY_COUNT,&small,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_CAPACITY);
    BallRigid3DConvexCcdShadowWorldConfig invalid_config=config;
    invalid_config.pair_capacity=0;
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        frames,WORLD_AUDIT_BODY_COUNT,&invalid_config,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_CONFIG);
    check_fail(&summary,ball_rigid3d_convex_ccd_shadow_world_run(
        frames,1,&config,&invalid),&invalid,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_COUNT);
    *out_summary=summary;
    return true;
}

bool ball_rigid3d_convex_ccd_shadow_world_audit_summary_validate(
    const BallRigid3DConvexCcdShadowWorldAuditSummary* s) {
    return s!=NULL && s->world_runs==1 && s->body_count==6 &&
        s->unordered_pairs==15 && s->static_pair_skips==1 &&
        s->evaluated_pairs==14 && s->ccd_required==2 &&
        s->cast_attempts==2 && s->discrete_only==12 && s->no_hits==0 &&
        s->initial_contacts==0 && s->toi_contacts==2 && s->fallbacks==0 &&
        s->endpoint_contacts==0 && s->endpoint_misses_recovered==2 &&
        s->manifold_events==2 && s->direct_pair_matches==14 &&
        s->reordered_pair_matches==14 && s->stable_order_checks==14 &&
        s->earliest_contact_checks==1 && s->earliest_manifold_checks==1 &&
        s->capacity_runs==1 && s->capacity_body_count==8 &&
        s->capacity_pairs==28 && s->capacity_order_checks==28 &&
        s->immutability_checks==1 && s->momentum_checks==1 &&
        s->kinetic_energy_checks==1 && s->invalid_injections==6 &&
        s->atomic_diagnostics==6 && s->maximum_state_mutation==0.0 &&
        s->maximum_momentum_mutation_kg_mps==0.0 &&
        s->maximum_kinetic_energy_mutation_j==0.0 && s->failures==0;
}
