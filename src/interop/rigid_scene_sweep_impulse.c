#include "interop/rigid_scene_sweep_response.h"
#include "interop/rigid_scene_friction_support.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static bool support_solve(BallRigidBody3D *a,BallRigidBody3D *b,
    const BallConvexSupportManifold3D *patch,unsigned long tick,
    const BallRigid3DConvexManifoldSolverConfig *cfg,BallRigid3DConvexManifoldSolverResult *out) {
    BallRigid3DContactCache *caches=calloc((size_t)patch->point_count,sizeof(*caches));
    if(!caches)return false;
    BallRigid3DConvexPreparedManifold prepared[4];
    BallRigid3DConvexPreparedManifold *pointers[4];bool ok=false;
    for(int i=0;i<patch->point_count;i++) {
        BallConvexSupportManifold3D one=*patch;one.point_count=1;
        one.points[0]=patch->points[i];one.points_m[0]=patch->points[i].point_m;
        ball_rigid3d_contact_cache_init(&caches[i]);pointers[i]=&prepared[i];
        if(!ball_rigid3d_convex_manifold_solver_prepare(a,b,&one,&caches[i],tick,cfg,&prepared[i])||
           !ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared[i]))goto done;
    }
    if(!ball_rigid3d_convex_manifold_solver_solve_coupled_points(pointers,(size_t)patch->point_count))goto done;
    *out=(BallRigid3DConvexManifoldSolverResult){.point_count=patch->point_count,
        .velocity_iterations=cfg->velocity_iterations,.new_cache_points=patch->point_count,
        .contact_anchor_scale=cfg->contact_anchor_scale};
    for(int i=0;i<patch->point_count;i++) {
        BallRigid3DConvexManifoldSolverResult one;
        if(!ball_rigid3d_convex_manifold_solver_finish(&prepared[i],&one))goto done;
        out->response_applied|=one.response_applied;
        /* Report the actual nonnegative load, not absolute iterative updates. */
        out->solved_impulse_kg_mps+=prepared[i].points[0].accumulated_impulse;
        BallCollisionVec3 tangent=prepared[i].points[0].accumulated_tangent_impulse;
        out->solved_tangent_impulse_kg_mps+=hypot(hypot(tangent.x,tangent.y),tangent.z);
        out->max_closing_speed_before_mps=fmax(out->max_closing_speed_before_mps,one.max_closing_speed_before_mps);
        out->max_closing_speed_after_mps=fmax(out->max_closing_speed_after_mps,one.max_closing_speed_after_mps);
        ball_rigid3d_merge_contact_normal_release(&out->normal_release,one.normal_release);
        out->max_penetration_depth_m=fmax(out->max_penetration_depth_m,one.max_penetration_depth_m);
    }
    ok=true;
done:
    free(caches);return ok;
}
static bool cold_impulse(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,BallRigid3DConvexManifoldSolverConfig *out,
    bool precise,const char **error) {
    BallRigid3DCompoundBody *a=w->bodies[hit->body_a],*b=w->bodies[hit->body_b];
    BallCollisionVec3 n=hit->decision.response_normal_from_a_to_b;
    *error="swept_impact_patch_refused";
    BallGjkShape3D sa,sb;BallConvexSupportManifold3D patch;
    if(!ball_rigid3d_compound_body_child_shape(a,hit->decision.child_a,&sa)||
       !ball_rigid3d_compound_body_child_shape(b,hit->decision.child_b,&sb)||
       !ball_convex_face_contact_patch_3d(&sa,&sb,n,&patch))return false;
    BallRigidBody3D at_impact[2]={a->body,b->body};
    BallRigid3DConvexManifoldSolverConfig cfg=s->config.pair_solver;
    cfg.position_correction_fraction=0;cfg.max_position_correction_m=0;
    cfg.enable_angular_position_correction=false;cfg.warm_start_factor=0;
    cfg.contact_anchor_scale=s->config.contact_anchor_scale;
    if(s->config.combine_body_materials) {
        cfg.restitution=fmin(a->body.material.restitution,b->body.material.restitution);
        cfg.friction_coefficient=sqrt(a->body.material.friction*b->body.material.friction);
        cfg.enable_friction=cfg.friction_coefficient>0;
    }
    BallRigid3DContactCache *cache=malloc(sizeof(*cache));
    BallRigid3DCompoundWorldStepResult *result=calloc(1,sizeof(*result));
    if(!cache||!result){free(cache);free(result);return false;}
    ball_rigid3d_contact_cache_init(cache);
    BallRigid3DCompoundWorldConstraintResult *c=&result->constraints[0];
    c->body_a_id=a->body.id;c->body_b_id=b->body.id;c->manifold=patch;
    *error="swept_impulse_refused";
    bool planar=precise&&cfg.enable_friction&&a->body.is_static!=b->body.is_static&&
        (a->body.is_static?hypot(hypot(b->body.angular_velocity_radps.x,b->body.angular_velocity_radps.y),b->body.angular_velocity_radps.z):
            hypot(hypot(a->body.angular_velocity_radps.x,a->body.angular_velocity_radps.y),a->body.angular_velocity_radps.z))==0&&
        ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(a->body.velocity_mps,b->body.velocity_mps),n)>0;
    bool ok=planar?ball_rigid_scene_friction_impact(&a->body,&b->body,&patch,&cfg,&c->solver):
        precise?support_solve(&a->body,&b->body,&patch,tick,&cfg,&c->solver):
        ball_rigid3d_solve_convex_manifold(&a->body,&b->body,&patch,cache,tick,&cfg,&c->solver);
    free(cache);
    if(!ok)goto done;
    for(size_t i=0;i<2;i++) {
        BallRigidBody3D *body=i?&b->body:&a->body;
        if(memcmp(&body->position_m,&at_impact[i].position_m,sizeof(body->position_m)) ||
           memcmp(&body->orientation,&at_impact[i].orientation,sizeof(body->orientation))) {ok=false;goto done;}
    }
    c->normal_load_impulse_kg_mps=c->solver.solved_impulse_kg_mps;
    c->candidates.possible_pairs=a->compound->child_count*b->compound->child_count;
    c->candidates.pair_count=1;c->candidates.pairs[0]=(BallRigidCompoundChildPair3D){hit->decision.child_a,hit->decision.child_b};
    c->contacts.contact_count=(size_t)patch.point_count;
    for(int i=0;i<patch.point_count;i++) c->contacts.contacts[i]=(BallRigidCompoundContactPoint3D){
        .feature_key=patch.points[i].feature_id,.child_a=a->static_surface?0:hit->decision.child_a,.child_b=b->static_surface?0:hit->decision.child_b,
        .point_m=patch.points[i].point_m,.normal_from_a_to_b=n,.penetration_depth_m=patch.points[i].penetration_depth_m};
    result->tested_body_pairs=1;
    result->frame=tick;result->constraints_prepared=result->constraints_solved=1;
    result->solved_impulse_kg_mps=c->solver.solved_impulse_kg_mps;
    result->solved_tangent_impulse_kg_mps=c->solver.solved_tangent_impulse_kg_mps;
    result->maximum_penetration_m=c->solver.max_penetration_depth_m;
    w->last_result=*result;
    *out=cfg;
done:
    free(result);return ok;
}

bool ball_rigid_scene_sweep_cold_impulse(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,BallRigid3DConvexManifoldSolverConfig *out,const char **error) {
    return cold_impulse(s,w,tick,hit,out,false,error);
}
bool ball_rigid_scene_sweep_support_impulse(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,BallRigid3DConvexManifoldSolverConfig *out,const char **error) {
    return cold_impulse(s,w,tick,hit,out,true,error);
}
