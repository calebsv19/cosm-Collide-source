#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_many_sweep.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_sweep_admission.h"
#include "interop/rigid_scene_sweep_response.h"
#include "interop/rigid_scene_gravity_sweep.h"
#include "interop/rigid_scene_gravity_contact.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "interop/rigid_scene_angular_support.h"
#include "interop/rigid_scene_sliding_edge.h"
#include "interop/rigid_scene_landing.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

static size_t root(size_t *parents,size_t i) {
    while(parents[i]!=i) i=parents[i];
    return i;
}
/* Conservative contact groups use the existing per-tick travel envelope.
 * A group with a static member is externally anchored. Free groups must never
 * inherit that group's post-impulse positional stabilization. */
bool ball_rigid_scene_partitioned_advance(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *contact,const char **error) {
    bool surface=false;for(size_t i=0;i<w->body_count;i++)surface|=w->bodies[i]->static_surface!=NULL;
    if(w->body_count>2||surface)return ball_rigid_scene_many_sweep_advance(s,w,dt,tick,error);
    /* Conservative full-tick point-travel envelope before branch queries.
     * Actual posed batches are checked again by their numerical owners. */
    if(!ball_rigid_scene_candidate_work_admit(w,s->displacement_limit_m,
        fmax(s->config.child_aabb_padding_m,1e-6),error))return false;
    bool landing_handled;
    if(!ball_rigid_scene_landing_route(s,w,dt,tick,contact,&landing_handled,error))return false;
    if(landing_handled)return true;
    *error="contact_partition_refused";
    bool edge_handled;
    if(!ball_rigid_scene_sliding_edge(s,w,dt,tick,contact,&edge_handled,error))return false;
    if(edge_handled)return true;
    bool angular_handled;
    if(!ball_rigid_scene_angular_support(s,w,dt,tick,contact,&angular_handled,error))return false;
    if(angular_handled)return true;
    if(contact->active)return ball_rigid_scene_gravity_contact_resume(s,w,dt,tick,contact,error);
    BallCollisionVec3 increment={s->contract.gravity_mps2[0]*dt,
        s->contract.gravity_mps2[1]*dt,s->contract.gravity_mps2[2]*dt};
    bool handled;
    if(!ball_rigid_scene_gravity_sweep_advance(s,w,dt,tick,&handled,error))return false;
    if(handled) {ball_rigid_scene_gravity_contact_capture(s,w,dt,contact);return true;}
    BallRigidSceneSweepImpact impact;
    if(!ball_rigid_scene_sweep_find(s,w,dt,increment,&impact,error)) return false;
    if(impact.hit)return ball_rigid_scene_sweep_response(s,w,dt,tick,&impact,error);
    size_t parents[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallCollisionAabb3D bounds[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    bool anchored[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES]={false};
    for(size_t i=0;i<w->body_count;i++) {
        parents[i]=i;
        if(!ball_rigid_scene_body_bounds(w->bodies[i],
               w->bodies[i]->body.is_static?0:s->displacement_limit_m,&bounds[i])) return false;
    }
    for(size_t i=0;i<w->body_count;i++) for(size_t j=i+1;j<w->body_count;j++)
        if(ball_collision_convex_broadphase_3d_aabb_overlap(&bounds[i],&bounds[j])) parents[root(parents,j)]=root(parents,i);
    for(size_t i=0;i<w->body_count;i++) if(w->bodies[i]->body.is_static) anchored[root(parents,i)]=true;
    BallRigid3DCompoundConstraintWorld *support=malloc(sizeof(*support)),*free_group=malloc(sizeof(*free_group));
    BallRigid3DCompoundWorldStepResult *total=calloc(1,sizeof(*total));
    bool ok=support && free_group && total;
    if(!ok) goto done;
    *support=*w;support->body_count=0;
    ball_rigid3d_compound_constraint_world_init(free_group);
    for(size_t i=0;i<w->body_count;i++) {
        BallRigid3DCompoundConstraintWorld *group=anchored[root(parents,i)]?support:free_group;
        group->bodies[group->body_count++]=w->bodies[i];
    }
    if(support->body_count) {
        /* Curated source-certified imported solids need impulses at the
         * retained pose. Support projection changes orbital angular momentum
         * after an oblique impact, even when its energy happens to balance.
         * Keep the legacy support route for the existing nonimported lanes. */
        bool source_certified=false;
        for(size_t i=0;i<s->body_count;i++)
            for(size_t j=0;j<s->asset_count;j++)
                if(s->bodies[i].compound==&s->assets[j].compound)
                    source_certified|=s->assets[j].source_region_count>0;
        ok=source_certified
            ?ball_rigid_scene_contact_advance(s,support,dt,tick,error)
            :ball_rigid_scene_support_advance(s,support,dt,tick,error);
        if(!ok) goto done;
        memcpy(w->manifold_caches,support->manifold_caches,sizeof(w->manifold_caches));
        ok=ball_rigid_scene_contact_result_append(total,&support->last_result);
        if(!ok) goto done;
    }
    if(free_group->body_count) {
        ok=ball_rigid_scene_contact_advance(s,free_group,dt,tick,error);
        if(!ok) goto done;
        ok=ball_rigid_scene_contact_result_append(total,&free_group->last_result);
        if(!ok) goto done;
    }
    /* A stabilization displacement must not escape the envelope used for
     * grouping. Refuse atomically rather than silently miss an interaction
     * with a free group. The tolerance here is coordinate roundoff only. */
    for(size_t i=0;i<w->body_count;i++) {
        BallCollisionAabb3D after;
        if(!ball_rigid_scene_body_bounds(w->bodies[i],0,&after)) {ok=false;goto done;}
        if(after.min_m.x<bounds[i].min_m.x-1e-12 || after.min_m.y<bounds[i].min_m.y-1e-12 || after.min_m.z<bounds[i].min_m.z-1e-12 ||
           after.max_m.x>bounds[i].max_m.x+1e-12 || after.max_m.y>bounds[i].max_m.y+1e-12 || after.max_m.z>bounds[i].max_m.z+1e-12) {
            *error="contact_partition_envelope";ok=false;goto done;
        }
    }
    /* Only persistent support caches cross output ticks. Free-contact cache
     * history is local to the event loop; its internal epochs are not clock
     * ticks and must not age or suppress another group's warm start. */
    total->frame=tick;w->last_result=*total;
    w->current_frame=tick;w->frame_initialized=true;
done:
    free(total);free(free_group);free(support);return ok;
}
