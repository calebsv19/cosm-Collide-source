#include "interop/rigid_scene_gravity_contact.h"
#include "interop/rigid_scene_friction_support.h"
#include "interop/rigid_scene_gravity_sweep.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_contact_resistance.h"
#include "interop/rigid_scene_compound_query.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include <math.h>
#include <stdlib.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k) {return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_dot(a,b);}
static double norm(BallCollisionVec3 a) {return hypot(hypot(a.x,a.y),a.z);}
static double kinetic(const BallRigidBody3D *b);
/* Order-independent convex contact hull. The projected COM and its entire
 * bounded excursion must stay strictly inside every exposed hull edge.
 * A positive normal resultant through this projection has ZERO COM torque. */
bool ball_rigid_scene_gravity_pressure_certify(const BallConvexSupportManifold3D *patch,
    BallCollisionVec3 center,BallCollisionVec3 n,double excursion) {
    if(patch->point_count<3||patch->point_count>4||!isfinite(excursion)||excursion<0||
       !isfinite(center.x)||!isfinite(center.y)||!isfinite(center.z)||
       !isfinite(n.x)||!isfinite(n.y)||!isfinite(n.z)||norm(n)==0)return false;
    for(int i=0;i<patch->point_count;i++)if(!isfinite(patch->points[i].point_m.x)||
        !isfinite(patch->points[i].point_m.y)||!isfinite(patch->points[i].point_m.z))return false;
    unsigned edges=0;
    for(int i=0;i<patch->point_count;i++)for(int j=i+1;j<patch->point_count;j++) {
        BallCollisionVec3 edge=sub(patch->points[j].point_m,patch->points[i].point_m);
        BallCollisionVec3 side=ball_collision_geometry_vec3_cross(n,edge);
        double length=norm(side);if(length<=1e-12)continue;side=mul(side,1/length);
        double low=INFINITY,high=-INFINITY;
        for(int k=0;k<patch->point_count;k++)if(k!=i&&k!=j) {
            double d=dot(side,sub(patch->points[k].point_m,patch->points[i].point_m));
            low=fmin(low,d);high=fmax(high,d);
        }
        double sign;
        if(low>=-1e-12&&high>1e-12)sign=1;
        else if(high<=1e-12&&low< -1e-12)sign=-1;
        else continue;
        if(sign*dot(side,sub(center,patch->points[i].point_m))<=excursion+1e-12)return false;
        ++edges;
    }
    return edges>=3;
}
static bool advance(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,
    size_t moving,double time,BallCollisionVec3 acceleration,double used[2],const double radius[2]) {
    BallRigidBody3D *b=&w->bodies[moving]->body;
    used[moving]+=time*(norm(b->velocity_mps)+ball_rigid_scene_sweep_turn_bound(b)*radius[moving])+.5*norm(acceleration)*time*time;
    if(!isfinite(used[moving])||used[moving]>s->displacement_limit_m)return false;
    b->position_m=add(b->position_m,add(mul(b->velocity_mps,time),mul(acceleration,.5*time*time)));
    b->velocity_mps=add(b->velocity_mps,mul(acceleration,time));
    return time==0||ball_rigid3d_integrate_free_rotation(b,time);
}
bool ball_rigid_scene_gravity_contact_continue(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,unsigned long tick,const BallRigidSceneSweepImpact *hit,
    const BallRigid3DConvexManifoldSolverConfig *config,double remaining,double used[2],
    const double radius[2],double *support_work,const char **error) {
    *error="gravity_contact_profile_refused";*support_work=0;
    if(w->body_count!=2)return false;
    for(size_t i=0;i<s->contract.binding_count;i++) {
        const CoreSceneRigidBinding *b=&s->contract.bindings[i];
        if(b->rolling_resistance_length_m||b->torsional_resistance_length_m)return false;
    }
    size_t moving=w->bodies[0]->body.is_static?1:0;
    BallRigidBody3D *body=&w->bodies[moving]->body;
    BallCollisionVec3 n=hit->decision.response_normal_from_a_to_b;
    BallCollisionVec3 up=mul(n,moving==hit->body_b?1:-1);
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    double gn=dot(g,up),nn=dot(up,up);
    if(gn>=0||!isfinite(nn)||nn<=0||
       norm(ball_collision_geometry_vec3_cross(g,up))>1e-12*norm(g)*norm(up))return false;
    /* Pure normal reaction; retain any tangential gravity and all solved
     * residual velocity/attitude. No velocity or acceleration clamp. */
    BallCollisionVec3 reaction=mul(up,-gn/nn),net=add(g,reaction);
    BallRigid3DCompoundWorldStepResult *total=malloc(sizeof(*total));if(!total)return false;
    *total=w->last_result;bool ok=false;
    for(unsigned event=1;event<64;event++) {
        double gap;
        *error="gravity_contact_geometry_refused";
        if(!ball_rigid_scene_sweep_plane_gap(w->bodies[hit->body_a],w->bodies[hit->body_b],n,&gap)||fabs(gap)>1e-12)goto done;
        double recession=dot(body->velocity_mps,up);
        double surface=ball_rigid_scene_sweep_turn_bound(body)*radius[moving];
        *error="gravity_contact_residual_refused";
        if(!isfinite(recession)||!isfinite(surface)||surface*remaining>1e-12)goto done;
        if(ball_rigid_scene_gravity_gap_certify(gap,recession,surface,dot(g,up),remaining)) {
            *error="discrete_displacement_budget";
            if(!advance(s,w,moving,remaining,g,used,radius))goto done;
            remaining=0;ok=true;break;
        }
        /* Continuous support is admitted only while BOTH gap bounds remain in
         * coordinate roundoff. Preserve the solved velocity and actual attitude;
         * integrate gravity plus a nonnegative normal reaction, never freeze. */
        double drift=nextafter(fabs(gap)+nextafter((fabs(recession)+surface)*remaining,INFINITY)+
            nextafter(.5*fabs(dot(net,up))*remaining*remaining,INFINITY),INFINITY);
        double excursion=remaining*(norm(body->velocity_mps)+surface)+.5*norm(net)*remaining*remaining;
        const BallConvexSupportManifold3D *patch=&w->last_result.constraints[0].manifold;
        double segment=remaining;
        BallCollisionVec3 applied=reaction,segment_acceleration=net;
        bool pressure=config->enable_friction?
            ball_rigid_scene_friction_support(patch,body,up,g,config->friction_coefficient,
                remaining,surface,&segment,&applied,&segment_acceleration):
            ball_rigid_scene_gravity_pressure_certify(patch,body->position_m,up,excursion);
        if(drift<=1e-12 && pressure) {
            BallCollisionVec3 before=body->position_m;
            *error="discrete_displacement_budget";
            if(!advance(s,w,moving,segment,segment_acceleration,used,radius))goto done;
            double load=body->mass_kg*(-gn)/sqrt(nn)*segment;
            double tangent=body->mass_kg*norm(sub(applied,reaction))*segment;
            *support_work+=body->mass_kg*dot(applied,sub(body->position_m,before));
            if(!isfinite(load)||load<0||!isfinite(*support_work))goto done;
            total->constraints[0].normal_load_impulse_kg_mps+=load;
            total->constraints[0].solver.solved_impulse_kg_mps+=load;
            total->solved_impulse_kg_mps+=load;
            total->constraints[0].solver.solved_tangent_impulse_kg_mps+=tangent;
            total->solved_tangent_impulse_kg_mps+=tangent;
            remaining-=segment;
            if(remaining==0){ok=true;break;}
            /* Refresh the actual patch after sliding before the rest segment;
             * do not re-solve an impact at the analytic stopping time. */
            BallGjkShape3D sa,sb;
            if(!ball_rigid3d_compound_body_child_shape(w->bodies[hit->body_a],hit->decision.child_a,&sa)||
               !ball_rigid3d_compound_body_child_shape(w->bodies[hit->body_b],hit->decision.child_b,&sb)||
               !ball_convex_face_contact_patch_3d(&sa,&sb,n,&w->last_result.constraints[0].manifold))goto done;
            continue;
        }
        /* A distinct ballistic return: no zero-time extra solver iteration and
         * no invented progress. A closing residual at an existing contact must
         * satisfy the support certificate above or refuse. */
        if(recession<=0)goto done;
        /* Return to this retained contact-gap level, not a projected zero
         * plane. Preserve the measured gap in the full-interval certificate.
         * The real ballistic arc takes exactly 2*recession/(-acceleration). */
        double acceleration=dot(g,up);
        double flight=2*recession/(-acceleration);
        if(!isfinite(flight)||flight<=0||flight>remaining||
           !ball_rigid_scene_gravity_gap_certify(gap,recession,surface,acceleration,flight))goto done;
        *error="discrete_displacement_budget";
        if(!advance(s,w,moving,flight,g,used,radius))goto done;
        if(!ball_rigid_scene_sweep_plane_gap(w->bodies[hit->body_a],w->bodies[hit->body_b],n,&gap)||fabs(gap)>1e-12)goto done;
        BallRigid3DConvexManifoldSolverConfig cfg;
        if(!ball_rigid_scene_sweep_support_impulse(s,w,tick,hit,&cfg,error)||
           !ball_rigid_scene_apply_contact_resistance(s,w)||
           !ball_rigid_scene_contact_result_append(total,&w->last_result))goto done;
        total->tested_body_pairs+=w->last_result.tested_body_pairs;
        remaining-=flight;
        if(remaining==0) {ok=true;break;}
    }
    if(remaining>0&&ok)ok=false;
    if(ok)w->last_result=*total;
    else if(remaining>0)*error="gravity_recontact_budget";
done:
    free(total);return ok;
}
/* Capture runs only after the new ballistic owner accepts an impact. */
void ball_rigid_scene_gravity_contact_capture(const BallRigidSceneRuntime *s,
    const BallRigid3DCompoundConstraintWorld *w,double dt,BallRigidSceneGravityContactState *state) {
    *state=(BallRigidSceneGravityContactState){0};
    if(w->body_count!=2||w->last_result.constraints_solved!=1)return;
    const BallRigid3DCompoundWorldConstraintResult *c=&w->last_result.constraints[0];
    if(c->candidates.pair_count!=1)return;
    size_t a=0,b=0;
    while(a<2&&w->bodies[a]->body.id!=c->body_a_id)++a;
    while(b<2&&w->bodies[b]->body.id!=c->body_b_id)++b;
    if(a==2||b==2||a==b||w->bodies[a]->body.is_static==w->bodies[b]->body.is_static)return;
    size_t moving=w->bodies[a]->body.is_static?b:a;
    BallCollisionVec3 n=c->manifold.normal_from_a_to_b,up=mul(n,moving==b?1:-1);
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    double gap;
    size_t owner=ball_rigid_scene_owner_index(s,w->bodies[moving]->body.id);
    if(owner==s->body_count||dot(g,up)>=0||
       norm(ball_collision_geometry_vec3_cross(g,up))>1e-12*norm(g)*norm(up)||
       !ball_rigid_scene_sweep_plane_gap(w->bodies[a],w->bodies[b],n,&gap)||fabs(gap)>1e-12||
       ball_rigid_scene_sweep_turn_bound(&w->bodies[moving]->body)*s->radius_m[owner]*dt>1e-12)return;
    if(!ball_rigid_scene_gravity_pressure_certify(&c->manifold,w->bodies[moving]->body.position_m,up,0))return;
    *state=(BallRigidSceneGravityContactState){.active=true,.body_a_id=c->body_a_id,.body_b_id=c->body_b_id,
        .child_a=c->candidates.pairs[0].child_a,.child_b=c->candidates.pairs[0].child_b,.normal=n};
    const BallRigidBody3D *before=&s->bodies[owner].body;
    state->initial_energy_J=kinetic(&w->bodies[moving]->body);
    state->energy_reference_J=fmax(kinetic(before),fmax(state->initial_energy_J,
        fabs(before->mass_kg*dot(g,sub(w->bodies[moving]->body.position_m,before->position_m)))));
}
static double kinetic(const BallRigidBody3D *b) {
    BallCollisionQuat3D inv={b->orientation.w,-b->orientation.x,-b->orientation.y,-b->orientation.z};
    BallCollisionVec3 u={inv.x,inv.y,inv.z};
    BallCollisionVec3 t=mul(ball_collision_geometry_vec3_cross(u,b->angular_velocity_radps),2);
    BallCollisionVec3 local=add(b->angular_velocity_radps,add(mul(t,inv.w),ball_collision_geometry_vec3_cross(u,t)));
    return .5*(b->mass_kg*dot(b->velocity_mps,b->velocity_mps)+
        b->inertia_kg_m2.x*local.x*local.x+b->inertia_kg_m2.y*local.y*local.y+b->inertia_kg_m2.z*local.z*local.z);
}
bool ball_rigid_scene_gravity_contact_resume(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *state,const char **error) {
    *error="gravity_contact_state_refused";
    if(!state->active||w->body_count!=2)return false;
    BallRigidSceneSweepImpact hit={.hit=true};
    while(hit.body_a<2&&w->bodies[hit.body_a]->body.id!=state->body_a_id)++hit.body_a;
    while(hit.body_b<2&&w->bodies[hit.body_b]->body.id!=state->body_b_id)++hit.body_b;
    if(hit.body_a==2||hit.body_b==2||hit.body_a==hit.body_b)return false;
    hit.decision.child_a=state->child_a;hit.decision.child_b=state->child_b;
    hit.decision.response_normal_valid=true;hit.decision.response_normal_from_a_to_b=state->normal;
    size_t moving=w->bodies[hit.body_a]->body.is_static?hit.body_b:hit.body_a;
    BallRigidBody3D original[2]={w->bodies[0]->body,w->bodies[1]->body};
    double used[2]={0},radius[2];BallCollisionAabb3D envelope[2];
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    for(size_t i=0;i<2;i++) {
        size_t owner=ball_rigid_scene_owner_index(s,original[i].id);if(owner==s->body_count)return false;
        radius[i]=s->radius_m[owner];
        if(!ball_rigid_scene_body_bounds(w->bodies[i],original[i].is_static?0:s->displacement_limit_m,&envelope[i]))return false;
        if(!original[i].is_static&&norm(add(original[i].velocity_mps,mul(g,dt)))*dt>s->displacement_limit_m) {
            *error="discrete_displacement_budget";return false;
        }
    }
    double gap;
    if(!ball_rigid_scene_sweep_plane_gap(w->bodies[hit.body_a],w->bodies[hit.body_b],state->normal,&gap)||fabs(gap)>1e-12)return false;
    /* One resting-contact solve at the retained pose, using actual point
     * velocities. Do not fabricate a gravity-kick impact or pose correction. */
    BallRigid3DConvexManifoldSolverConfig config;
    if(!ball_rigid_scene_sweep_support_impulse(s,w,tick,&hit,&config,error))return false;
    double work=0;
    if(!ball_rigid_scene_gravity_contact_continue(s,w,tick,&hit,&config,dt,used,radius,&work,error))return false;
    double gravity_work=original[moving].mass_kg*dot(g,sub(w->bodies[moving]->body.position_m,original[moving].position_m));
    double after=kinetic(&w->bodies[moving]->body)-(gravity_work+work);
    double cumulative_work=state->cumulative_work_J+gravity_work+work;
    double balance=kinetic(&w->bodies[moving]->body)-cumulative_work;
    *error="gravity_contact_physics_refused";
    if(!isfinite(after)||!isfinite(balance)||!isfinite(state->energy_reference_J)||
       balance>state->initial_energy_J+state->energy_reference_J*.001 ||
       (config.restitution==1&&!config.enable_friction&&
        fabs(balance-state->initial_energy_J)>state->energy_reference_J*.001))return false;
    if(!ball_rigid_scene_sweep_plane_gap(w->bodies[hit.body_a],w->bodies[hit.body_b],state->normal,&gap)||fabs(gap)>1e-12)return false;
    for(size_t i=0;i<2;i++) {
        BallCollisionAabb3D bounds;
        if(!ball_rigid_scene_body_bounds(w->bodies[i],0,&bounds)||
           bounds.min_m.x<envelope[i].min_m.x-1e-12||bounds.min_m.y<envelope[i].min_m.y-1e-12||bounds.min_m.z<envelope[i].min_m.z-1e-12||
           bounds.max_m.x>envelope[i].max_m.x+1e-12||bounds.max_m.y>envelope[i].max_m.y+1e-12||bounds.max_m.z>envelope[i].max_m.z+1e-12)return false;
    }
    state->cumulative_work_J=cumulative_work;
    w->last_result.frame=tick;w->current_frame=tick;w->frame_initialized=true;
    return true;
}
