#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_contact_recovery.h"
#include "interop/rigid_scene_contact_resistance.h"
#include "physics/rigid3d/rigid_gravity_frame_3d.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include <math.h>
#include <string.h>

static double norm(BallCollisionVec3 v) { return sqrt(v.x*v.x+v.y*v.y+v.z*v.z); }
size_t ball_rigid_scene_owner_index(const BallRigidSceneRuntime *s,int id) {
    for(size_t i=0;i<s->body_count;i++) if(s->bodies[i].body.id==id) return i;
    return s->body_count;
}
/* Retained static-support policy. External supports absorb momentum; this
 * positional stabilization must not operate on an unanchored collision group. */
bool ball_rigid_scene_support_advance(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,const char **error) {
    BallRigidBody3D before[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallCollisionVec3 predicted[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallCollisionVec3 gravity={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    *error="native_tick_refused";
    if(w->body_count==1 && w->bodies[0]->body.is_static) {
        memset(&w->last_result,0,sizeof(w->last_result));w->last_result.frame=tick;
        for(size_t i=0;i<BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR;i++)
            if(!ball_rigid3d_contact_cache_advance(&w->manifold_caches[i],tick)) return false;
        w->frame_initialized=true;w->current_frame=tick;return true;
    }
    for(size_t i=0;i<w->body_count;i++) {
        BallRigidBody3D *b=&w->bodies[i]->body;before[i]=*b;
        if(b->is_static) continue;
        size_t index=ball_rigid_scene_owner_index(s,b->id);
        if(index==s->body_count) return false;
        if(norm(gravity)>0 && !ball_rigid_gravity_integrate_velocity_3d(b,gravity,dt)) return false;
        if((norm(b->velocity_mps)+norm(b->angular_velocity_radps)*s->radius_m[index])*dt>s->displacement_limit_m) {
            *error="discrete_displacement_budget";return false;
        }
        predicted[i]=b->velocity_mps;
        b->position_m.x+=b->velocity_mps.x*dt;
        b->position_m.y+=b->velocity_mps.y*dt;
        b->position_m.z+=b->velocity_mps.z*dt;
        if(!ball_rigid3d_integrate_free_rotation(b,dt)) return false;
    }
    BallRigid3DCompoundWorldConfig config=s->config;
    config.enable_elastic_patch_pair=s->decomposition_energy_gate;
    if(!ball_rigid3d_compound_constraint_world_step(w,tick,&config,&w->last_result) ||
       w->last_result.capacity_pressure || w->last_result.dropped_contacts ||
       !ball_rigid_scene_apply_contact_resistance(s,w)) return false;
    for(size_t i=0;i<w->body_count;i++) {
        BallRigidBody3D *b=&w->bodies[i]->body;
        if(!b->is_static) b->position_m=ball_collision_geometry_vec3_add(b->position_m,
            ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_sub(b->velocity_mps,predicted[i]),dt));
    }
    for(size_t i=0;i<w->body_count;i++) {
        BallRigidBody3D *b=&w->bodies[i]->body;
        BallCollisionVec3 previous=before[i].angular_velocity_radps;
        if(!b->is_static && ball_rigid3d_rotation_is_isotropic(b) &&
           (b->angular_velocity_radps.x!=previous.x || b->angular_velocity_radps.y!=previous.y || b->angular_velocity_radps.z!=previous.z)) {
            b->orientation=before[i].orientation;
            if(!ball_rigid_body_integrate_orientation_3d(b,dt)) return false;
        }
    }
    return ball_rigid_scene_recover_contacts(w,&s->config);
}
