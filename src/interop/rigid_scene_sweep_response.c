#include "interop/rigid_scene_sweep_response.h"
#include "interop/rigid_scene_contact_resistance.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_resting_certificate.h"
#include "interop/rigid_scene_gravity_sweep.h"
#include "interop/rigid_scene_gravity_contact.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k) {return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_dot(a,b);}
static double norm(BallCollisionVec3 a) {return hypot(hypot(a.x,a.y),a.z);}
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v) {
    BallCollisionVec3 u={q.x,q.y,q.z},t=mul(ball_collision_geometry_vec3_cross(u,v),2);
    return add(v,add(mul(t,q.w),ball_collision_geometry_vec3_cross(u,t)));
}
typedef struct Audit {double energy;BallCollisionVec3 momentum,angular;} Audit;
static bool finite_audit(Audit a) {
    return isfinite(a.energy)&&isfinite(a.momentum.x)&&isfinite(a.momentum.y)&&isfinite(a.momentum.z)&&
        isfinite(a.angular.x)&&isfinite(a.angular.y)&&isfinite(a.angular.z);
}
static Audit audit(const BallRigid3DCompoundConstraintWorld *w) {
    Audit a={0};
    for(size_t i=0;i<w->body_count;i++) {
        const BallRigidBody3D *b=&w->bodies[i]->body;if(b->is_static)continue;
        BallCollisionQuat3D q=b->orientation,inv={q.w,-q.x,-q.y,-q.z};
        BallCollisionVec3 local=rotate(inv,b->angular_velocity_radps);
        BallCollisionVec3 spin=rotate(q,(BallCollisionVec3){local.x*b->inertia_kg_m2.x,local.y*b->inertia_kg_m2.y,local.z*b->inertia_kg_m2.z});
        BallCollisionVec3 p=mul(b->velocity_mps,b->mass_kg);
        a.energy+=.5*(dot(p,b->velocity_mps)+dot(spin,b->angular_velocity_radps));
        a.momentum=add(a.momentum,p);
        a.angular=add(a.angular,add(spin,ball_collision_geometry_vec3_cross(b->position_m,p)));
    }
    return a;
}
double ball_rigid_scene_sweep_turn_bound(const BallRigidBody3D *b) {
    if(b->is_static)return 0;
    double lo=fmin(b->inertia_kg_m2.x,fmin(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    double hi=fmax(b->inertia_kg_m2.x,fmax(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    return norm(b->angular_velocity_radps)*sqrt(hi/lo);
}
/* Euler midpoint/Cayley free rotation preserves 2E = sum(I_i*w_i^2).
 * Thus |w(t)| <= sqrt(2E/I_min), rather than charging every spin component
 * as though it occupied the largest inertia axis. This bounds the SAME
 * surface travel; it does not change the distance or physical tolerance. */
double ball_rigid_scene_sweep_energy_turn_bound(const BallRigidBody3D *b) {
    if(b->is_static)return 0;
    double lo=fmin(b->inertia_kg_m2.x,fmin(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    BallCollisionQuat3D q=b->orientation;
    double length=hypot(hypot(q.w,q.x),hypot(q.y,q.z));
    q=(BallCollisionQuat3D){q.w/length,-q.x/length,-q.y/length,-q.z/length};
    BallCollisionVec3 w=rotate(q,b->angular_velocity_radps);
    long double energy=(long double)b->inertia_kg_m2.x*w.x*w.x+
        (long double)b->inertia_kg_m2.y*w.y*w.y+(long double)b->inertia_kg_m2.z*w.z*w.z;
    double upper=(double)sqrtl(energy/lo)*(1+128*DBL_EPSILON);
    return nextafter(upper,INFINITY);
}
/* A single separating plane must support the WHOLE compounds, not only the
 * selected children. Its gap derivative is bounded by COM recession minus
 * both bodies' energy-bounded rotational surface speeds. */
bool ball_rigid_scene_sweep_plane_gap(const BallRigid3DCompoundBody *a,const BallRigid3DCompoundBody *b,
    BallCollisionVec3 n,double *gap) {
    double high=-INFINITY,low=INFINITY;
    for(int side=0;side<2;side++) {
        const BallRigid3DCompoundBody *body=side?b:a;
        for(size_t i=0;i<body->compound->child_count;i++) {
            BallGjkShape3D shape;BallCollisionVec3 point;
            if(!ball_rigid3d_compound_body_child_shape(body,i,&shape) ||
               !ball_gjk_shape_support_3d(&shape,side?mul(n,-1):n,&point))return false;
            double p=dot(sub(point,a->body.position_m),n);
            if(side)low=fmin(low,p);else high=fmax(high,p);
        }
    }
    *gap=low-high;return isfinite(*gap);
}
static bool respond(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,double elapsed,bool ballistic,const char **error) {
    BallRigid3DCompoundBody *a=w->bodies[hit->body_a],*b=w->bodies[hit->body_b];
    BallCollisionVec3 n=hit->decision.response_normal_from_a_to_b;
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    double gap=0;
    Audit initial=audit(w);
    double remaining=dt-elapsed;
    BallRigidBody3D original[2];BallCollisionAabb3D envelope[2];double used[2],radius[2];
    for(size_t i=0;i<2;i++) {
        original[i]=w->bodies[i]->body;
        size_t owner=0;while(owner<s->body_count&&s->bodies[owner].body.id!=original[i].id)++owner;
        if(owner==s->body_count)return false;
        radius[i]=s->radius_m[owner];used[i]=original[i].is_static?0:norm(original[i].velocity_mps)*elapsed;
        if(ballistic&&!original[i].is_static)used[i]+=.5*norm(g)*elapsed*elapsed;
        if(!ball_rigid_scene_body_bounds(w->bodies[i],original[i].is_static?0:s->displacement_limit_m,&envelope[i]))return false;
        if(!original[i].is_static)w->bodies[i]->body.position_m=add(original[i].position_m,mul(original[i].velocity_mps,elapsed));
    }
    if(ballistic)for(size_t i=0;i<2;i++) {
        BallRigidBody3D *body=&w->bodies[i]->body;if(body->is_static)continue;
        body->position_m=add(body->position_m,mul(g,.5*elapsed*elapsed));
        body->velocity_mps=add(body->velocity_mps,mul(g,elapsed));
    }
    /* Actual elapsed time reaches the support planes. No body projection. */
    *error="swept_impact_patch_refused";
    if(!ball_rigid_scene_sweep_plane_gap(a,b,n,&gap)||fabs(gap)>1e-12)return false;
    BallRigidBody3D at_impact[2]={a->body,b->body};Audit before=audit(w);
    if(ballistic) {
        double work=0;
        for(size_t i=0;i<2;i++)if(!original[i].is_static)
            work+=original[i].mass_kg*dot(g,sub(at_impact[i].position_m,original[i].position_m));
        double scale=fmax(initial.energy,fmax(before.energy,fabs(work)));
        if(!isfinite(work)||fabs(before.energy-initial.energy-work)>scale*.001)return false;
    }
    BallRigid3DConvexManifoldSolverConfig cfg;
    bool friction=s->config.combine_body_materials?
        a->body.material.friction*b->body.material.friction>0:s->config.pair_solver.enable_friction;
    bool ok=ballistic&&friction?ball_rigid_scene_sweep_support_impulse(s,w,tick,hit,&cfg,error):
        ball_rigid_scene_sweep_cold_impulse(s,w,tick,hit,&cfg,error);
    if(!ok)return false;
    if(!ball_rigid_scene_apply_contact_resistance(s,w)){ok=false;goto done;}
    /* Certify the ENTIRE remaining interval. A nondecreasing separating gap
     * retains its old path. Resting residuals must fit the existing coordinate
     * allowance over the complete interval; never clamp or freeze motion. */
    double surface=ball_rigid_scene_sweep_turn_bound(&a->body)*radius[hit->body_a]+ball_rigid_scene_sweep_turn_bound(&b->body)*radius[hit->body_b];
    double recession=dot(sub(b->body.velocity_mps,a->body.velocity_mps),n);
    *error="swept_continuation_refused";
    BallRigidBody3D after_impulse[2]={a->body,b->body};
    double relative_acceleration=(b->body.is_static?0:dot(g,n))-(a->body.is_static?0:dot(g,n));
    bool certified=ballistic?ball_rigid_scene_gravity_gap_certify(gap,recession,surface,relative_acceleration,remaining):
        (recession>=surface||ball_rigid_scene_resting_continuation_certify(gap,recession,surface,remaining));
    if(!isfinite(surface)||!isfinite(recession)) {ok=false;goto done;}
    double support_work=0;
    bool contact_continued=false;
    if(!certified) {
        if(!ballistic || !ball_rigid_scene_gravity_contact_continue(s,w,tick,hit,
            &cfg,remaining,used,radius,&support_work,error)) {ok=false;goto done;}
        contact_continued=true;
    }
    for(size_t i=0;!contact_continued&&i<2;i++) {
        BallRigidBody3D *body=&w->bodies[i]->body;if(body->is_static)continue;
        used[i]+=remaining*(norm(body->velocity_mps)+ball_rigid_scene_sweep_turn_bound(body)*radius[i]);
        if(ballistic)used[i]+=.5*norm(g)*remaining*remaining;
        if(used[i]>s->displacement_limit_m){*error="discrete_displacement_budget";ok=false;goto done;}
        body->position_m=add(body->position_m,mul(body->velocity_mps,remaining));
        if(ballistic) {
            body->position_m=add(body->position_m,mul(g,.5*remaining*remaining));
            body->velocity_mps=add(body->velocity_mps,mul(g,remaining));
        }
        if(remaining>0 && !ball_rigid3d_integrate_free_rotation(body,remaining)){ok=false;goto done;}
    }
    if(!ball_rigid_scene_sweep_plane_gap(a,b,n,&gap)||gap< -1e-12){ok=false;goto done;}
    *error="swept_response_physics_refused";
    Audit after=audit(w);
    if(ballistic)for(size_t i=0;i<2;i++)if(!after_impulse[i].is_static)
        after.energy-=after_impulse[i].mass_kg*dot(g,sub(w->bodies[i]->body.position_m,after_impulse[i].position_m));
    after.energy-=support_work;
    if(!finite_audit(before)||!finite_audit(after)||after.energy>before.energy*(1+.001) ||
       (cfg.restitution==1&&!cfg.enable_friction&&fabs(after.energy-before.energy)>before.energy*.001) ||
       (!a->body.is_static&&!b->body.is_static &&
        (norm(sub(after.momentum,before.momentum))>1e-8 || norm(sub(after.angular,before.angular))>1e-8))) {ok=false;goto done;}
    for(size_t i=0;i<2;i++) {
        BallCollisionAabb3D bounds;
        if(!ball_rigid_scene_body_bounds(w->bodies[i],0,&bounds) ||
           bounds.min_m.x<envelope[i].min_m.x-1e-12||bounds.min_m.y<envelope[i].min_m.y-1e-12||bounds.min_m.z<envelope[i].min_m.z-1e-12||
           bounds.max_m.x>envelope[i].max_m.x+1e-12||bounds.max_m.y>envelope[i].max_m.y+1e-12||bounds.max_m.z>envelope[i].max_m.z+1e-12) {
            *error="contact_partition_envelope";ok=false;goto done;
        }
        if(original[i].is_static&&memcmp(&original[i],&w->bodies[i]->body,sizeof(original[i]))) {ok=false;goto done;}
    }
    w->frame_initialized=true;w->current_frame=tick;
done:
    return ok;
}

bool ball_rigid_scene_sweep_response(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,const char **error) {
    *error="swept_response_scope";
    if(w->body_count!=2 || !hit->hit || !hit->decision.response_normal_valid ||
       s->contract.gravity_mps2[0]!=0 || s->contract.gravity_mps2[1]!=0 || s->contract.gravity_mps2[2]!=0)return false;
    BallRigid3DCompoundBody *a=w->bodies[hit->body_a],*b=w->bodies[hit->body_b];
    BallCollisionVec3 n=hit->decision.response_normal_from_a_to_b;
    double closing=-dot(sub(b->body.velocity_mps,a->body.velocity_mps),n);
    double gap=hit->decision.support_gap_m;
    *error="swept_impact_time_refused";
    if(!isfinite(closing)||closing<=0 || !isfinite(gap)||gap<0)return false;
    double elapsed=dt*hit->decision.toi_fraction+gap/closing;
    if(!isfinite(elapsed)||elapsed<=0 || elapsed>dt)return false;
    return respond(s,w,dt,tick,hit,elapsed,false,error);
}
bool ball_rigid_scene_sweep_response_ballistic(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    const BallRigidSceneSweepImpact *hit,double elapsed,const char **error) {
    *error="swept_response_scope";
    if(w->body_count!=2||!hit->hit||!hit->decision.response_normal_valid||
       w->bodies[0]->body.is_static==w->bodies[1]->body.is_static)return false;
    return respond(s,w,dt,tick,hit,elapsed,true,error);
}
