#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_sweep_admission.h"
#include "interop/rigid_scene_sweep_response.h"
#include "interop/rigid_scene_contact_resistance.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_gjk_distance_3d.h"
#include "interop/rigid_scene_compound_query_validated.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static double length(BallCollisionVec3 v) { return hypot(hypot(v.x,v.y),v.z); }

static double separation_at(BallRigidSceneContactEvents *trace,
    BallRigid3DCompoundBody a, BallRigid3DCompoundBody b, double elapsed) {
    if (a.static_surface || b.static_surface) return 0;
    BallRigid3DCompoundBody *pair[] = {&a, &b};
    for (size_t i = 0; i < 2; ++i) {
        BallRigidBody3D *body = &pair[i]->body;
        if (body->is_static || elapsed == 0) continue;
        body->position_m = ball_collision_geometry_vec3_add(body->position_m,
            ball_collision_geometry_vec3_scale(body->velocity_mps, elapsed));
        if (!ball_rigid3d_integrate_free_rotation(body, elapsed)) return 0;
    }
    const BallGjkDistanceConfig3D config = ball_gjk_distance_3d_default_config();
    double minimum = INFINITY;
    for (size_t i = 0; i < a.compound->child_count; ++i) {
        BallGjkShape3D first;
        if (!ball_rigid3d_compound_body_child_shape(&a, i, &first)) return 0;
        for (size_t j = 0; j < b.compound->child_count; ++j) {
            if (trace->distance_queries >= 4096) {
                trace->truncated = true;
                return 0;
            }
            ++trace->distance_queries;
            BallGjkShape3D second;
            BallGjkDistanceResult3D distance;
            if (!ball_rigid3d_compound_body_child_shape(&b, j, &second) ||
                !ball_gjk_distance_3d(&first, &second, &config, &distance) ||
                distance.kind != BALL_GJK_DISTANCE_3D_SEPARATED) return 0;
            minimum = fmin(minimum, distance.distance_m);
        }
    }
    return isfinite(minimum) ? minimum : 0;
}

static bool same_pair(const BallRigidSceneContactEvent *a, const BallRigidSceneContactEvent *b) {
    return (a->body_a_id == b->body_a_id && a->body_b_id == b->body_b_id) ||
           (a->body_a_id == b->body_b_id && a->body_b_id == b->body_a_id);
}

void ball_rigid_scene_observe_contact_separation(BallRigidSceneContactEvents *trace,
    const BallRigid3DCompoundConstraintWorld *w, double offset) {
    if (!trace) return;
    for (size_t i = 0; i < trace->count; ++i) {
        BallRigidSceneContactEvent *event = &trace->events[i];
        if (event->following_gap_m > 0 || event->offset_s >= offset) continue;
        size_t j = i + 1;
        while (j < trace->count && !same_pair(event, &trace->events[j])) ++j;
        if (j < trace->count) continue;
        size_t a = 0, b = 0;
        while (a < w->body_count && w->bodies[a]->body.id != event->body_a_id) ++a;
        while (b < w->body_count && w->bodies[b]->body.id != event->body_b_id) ++b;
        if (a == w->body_count || b == w->body_count) continue;
        double gap = separation_at(trace, *w->bodies[a], *w->bodies[b], 0);
        if (gap > 0) {
            event->following_gap_m = gap;
            event->following_separation_offset_s = offset;
        }
    }
}

void ball_rigid_scene_record_contact_events(const BallRigidSceneRuntime *s,
    const BallRigid3DCompoundConstraintWorld *w, const BallRigidBody3D *before,
    double offset, double elapsed) {
    BallRigidSceneContactEvents *trace = s->contact_events;
    if (!trace) return;
    double start = trace->segment_offset_s + offset;
    for (size_t i = 0; i < w->last_result.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult *c = &w->last_result.constraints[i];
        BallRigid3DContactNormalRelease release = c->solver.normal_release;
        if (!release.samples || release.before_mps >= 0 || c->solver.solved_impulse_kg_mps <= 0) continue;
        if (trace->count == BALL_RIGID_SCENE_CONTACT_EVENT_CAPACITY) {
            trace->truncated = true;
            return;
        }
        BallRigidSceneContactEvent next = {
            .body_a_id = c->body_a_id, .body_b_id = c->body_b_id,
            .offset_s = start + elapsed, .normal = c->manifold.normal_from_a_to_b,
            .manifold_point_m = c->manifold.points[0].point_m,
            .release = release
        };
        for (size_t j = trace->count; j > 0; --j) {
            const BallRigidSceneContactEvent *prior = &trace->events[j-1];
            if (!same_pair(prior, &next)) continue;
            if (prior->following_gap_m > 0 && prior->following_separation_offset_s < next.offset_s) {
                next.gap_m = prior->following_gap_m;
                next.separation_offset_s = prior->following_separation_offset_s;
                break;
            }
            if (!before || elapsed <= 0) break;
            double midpoint = start + elapsed*.5;
            if (midpoint <= prior->offset_s || midpoint >= next.offset_s) break;
            size_t a = 0, b = 0;
            while (a < w->body_count && before[a].id != c->body_a_id) ++a;
            while (b < w->body_count && before[b].id != c->body_b_id) ++b;
            if (a == w->body_count || b == w->body_count) break;
            BallRigid3DCompoundBody first = *w->bodies[a], second = *w->bodies[b];
            first.body = before[a];
            second.body = before[b];
            next.gap_m = separation_at(trace, first, second, elapsed*.5);
            if (next.gap_m > 0) next.separation_offset_s = midpoint;
            break;
        }
        trace->events[trace->count++] = next;
    }
}
static void source_backed_bodies(const BallRigidSceneRuntime *s,
                                 const BallRigid3DCompoundConstraintWorld *w,
                                 bool *result) {
    for(size_t i=0;i<w->body_count;i++) {
        const BallRigid3DCompoundBody *body=w->bodies[i];
        result[i]=body->static_surface!=NULL;
        for(size_t j=0;!result[i] && j<s->asset_count;j++)
            result[i]=s->assets[j].proxy_mesh_cells && body->compound==&s->assets[j].compound;
    }
}

static bool depth(BallRigid3DCompoundConstraintWorld *w, double *maximum,
                  const bool *source_backed, double *source_polytope_depth) {
    if(!ball_rigid_scene_candidate_work_admit(w,0,0,NULL))return false;
    *maximum=0;
    if(source_polytope_depth) *source_polytope_depth=0;
    for(size_t i=0;i<w->body_count;i++) for(size_t j=i+1;j<w->body_count;j++) {
        BallRigid3DCompoundBody *a=w->bodies[i],*b=w->bodies[j];
        if(a->body.is_static && b->body.is_static) continue;
        BallConvexPenetrationResult3D p;
        /* candidate_work_admit above validated every body at this pose.
         * This complete depth batch is read-only. */
        if(!ball_rigid_scene_pair_penetration_after_validation(a,b,&p))return false;
        if(p.kind!=BALL_CONVEX_PENETRATION_3D_OVERLAP) continue;
        *maximum=fmax(*maximum,p.penetration_depth_m);
        if(source_polytope_depth && (source_backed[i] || source_backed[j]) &&
           a->analytic_sphere_radius_m==0 && b->analytic_sphere_radius_m==0)
            *source_polytope_depth=fmax(*source_polytope_depth,p.penetration_depth_m);
    }
    return true;
}
static bool drift(BallRigid3DCompoundConstraintWorld *w,
    const BallRigidBody3D *before,double dt) {
    for(size_t i=0;i<w->body_count;i++) {
        BallRigidBody3D *b=&w->bodies[i]->body;*b=before[i];
        if(b->is_static) continue;
        b->position_m=ball_collision_geometry_vec3_add(b->position_m,
            ball_collision_geometry_vec3_scale(b->velocity_mps,dt));
        if(!ball_rigid3d_integrate_free_rotation(b,dt)) return false;
    }
    return true;
}
static bool kick(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,const BallRigid3DCompoundWorldConfig *config,
    BallRigid3DCompoundWorldStepResult *total, const BallRigidBody3D *drift_start,
    double offset, double elapsed) {
    BallRigidBody3D before[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    for(size_t i=0;i<w->body_count;i++) before[i]=w->bodies[i]->body;
    unsigned long frame=w->frame_initialized?w->current_frame+1:1;
    if(!ball_rigid3d_compound_constraint_world_step(w,frame,config,&w->last_result) ||
       w->last_result.capacity_pressure || w->last_result.dropped_contacts) return false;
    /* Do not hide any COM or attitude relocation inside the impulse solver. */
    for(size_t i=0;i<w->body_count;i++)
        if(memcmp(&before[i].position_m,&w->bodies[i]->body.position_m,sizeof(before[i].position_m)) ||
           memcmp(&before[i].orientation,&w->bodies[i]->body.orientation,sizeof(before[i].orientation))) return false;
    if (!ball_rigid_scene_apply_contact_resistance(s,w)) return false;
    ball_rigid_scene_record_contact_events(s,w,drift_start,offset,elapsed);
    return s->bounded_subsegments ? ball_rigid_scene_contact_result_append_connected(total,&w->last_result)
                                 : ball_rigid_scene_contact_result_append(total,&w->last_result);
}
static bool contact_advance(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,const char **error,bool apply_gravity,double *travel,unsigned *events_used,bool warm_start,double offset) {
    bool ok=false;*error="contact_advance_refused";
    unsigned events=events_used?*events_used:0;
    BallRigid3DCompoundWorldStepResult *total=calloc(1,sizeof(*total));
    if(!total) return false;
    BallRigid3DCompoundWorldConfig config=s->config;
    config.enable_elastic_patch_pair=s->decomposition_energy_gate;
    config.preserve_dynamic_contact_normals=true;
    config.pair_solver.position_correction_fraction=0;
    config.pair_solver.max_position_correction_m=0;
    config.split_refresh_passes=0;
    /* Persistent support gets its ordinary warm start once per output tick.
     * Subsequent event solves consume only new impulses at their own pose. */
    config.pair_solver.warm_start_factor=warm_start?s->config.pair_solver.warm_start_factor:0;
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    if(!apply_gravity)g=(BallCollisionVec3){0,0,0};
    for(size_t i=0;i<w->body_count;i++) {
        BallRigidBody3D *b=&w->bodies[i]->body;
        if(b->is_static) continue;
        b->velocity_mps=ball_collision_geometry_vec3_add(b->velocity_mps,
            ball_collision_geometry_vec3_scale(g,dt));
        size_t index=ball_rigid_scene_owner_index(s,b->id);
        if(index==s->body_count) goto done;
        if((length(b->velocity_mps)+length(b->angular_velocity_radps)*s->radius_m[index])*dt>s->displacement_limit_m) {
            *error="discrete_displacement_budget";goto done;
        }
    }
    bool source_backed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES]={0};
    if(s->bounded_subsegments) source_backed_bodies(s,w,source_backed);
    double maximum;
    if(!depth(w,&maximum,NULL,NULL) || maximum>config.pair_solver.position_slop_m+1e-6) goto done;
    if(w->body_count>1 && (maximum>0 || length(g)>0) && !kick(s,w,&config,total,NULL,offset,0)) goto done;
    config.pair_solver.warm_start_factor=0;
    double used[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES]={0};
    if(travel)memcpy(used,travel,w->body_count*sizeof(*used));
    double remaining=dt;
    for(;remaining>dt*1e-12 && events<64;) {
        ++events;
        BallRigidBody3D before[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
        for(size_t i=0;i<w->body_count;i++) before[i]=w->bodies[i]->body;
        for(size_t i=0;i<w->body_count;i++) {
            if(before[i].is_static) continue;
            size_t index=ball_rigid_scene_owner_index(s,before[i].id);
            if(index==s->body_count) goto done;
            if((length(before[i].velocity_mps)+length(before[i].angular_velocity_radps)*s->radius_m[index])*remaining>s->displacement_limit_m) {
                *error="discrete_displacement_budget";goto done;
            }
        }
        if(!ball_rigid_scene_sweep_admit(s,w,remaining,(BallCollisionVec3){0,0,0},error)) goto done;
        if(!depth(w,&maximum,NULL,NULL)) goto done;
        const bool started_clear=maximum==0;
        double target=fmax(config.pair_solver.position_slop_m*.75,
            (maximum+config.pair_solver.position_slop_m)*.5);
        double source_depth=0;
        double *source_witness=s->bounded_subsegments && started_clear ? &source_depth : NULL;
        if(!drift(w,before,remaining) || !depth(w,&maximum,source_backed,source_witness)) goto done;
        const bool within_slop=maximum<=config.pair_solver.position_slop_m;
        /* A polytope can enter a rim and already be separating when the next
         * tick begins even though this endpoint is inside slop. Bracket that
         * shallow contact for both source triangles and fitted surface cells. */
        const bool source_landing=within_slop && source_depth>0;
        if(source_landing) target=fmin(target,source_depth*.5);
        if(within_slop && !source_landing) {
            for(size_t i=0;i<w->body_count;i++) {
                size_t index=ball_rigid_scene_owner_index(s,before[i].id);
                double step=length(ball_collision_geometry_vec3_sub(w->bodies[i]->body.position_m,before[i].position_m));
                double omega=s->bounded_subsegments?ball_rigid_scene_sweep_energy_turn_bound(&before[i]):ball_rigid_scene_sweep_turn_bound(&before[i]);
                double turn=before[i].is_static?0:remaining*omega*s->radius_m[index];
                used[i]+=step+turn;
                if(used[i]>s->displacement_limit_m) {*error="discrete_displacement_budget";goto done;}
            }
            remaining=0;break;
        }
        double low=0,high=remaining;
        /* Find a retained shallow-contact pose, before any positional recovery
         * is needed. This finite local bracket is not a general CCD claim. */
        for(unsigned iteration=0;iteration<40;iteration++) {
            double mid=(low+high)*.5;
            if(!drift(w,before,mid) || !depth(w,&maximum,NULL,NULL)) goto done;
            if(maximum<=target) low=mid;
            else high=mid;
        }
        if(low<=dt*1e-12) {
            /* A coupled support solve can leave a closing residual while the
             * geometry is already at the contact margin. Re-solve velocities
             * at this SAME retained pose; never manufacture elapsed time or
             * translate centers to make the next step fit. The event budget
             * includes these zero-advance solves. */
            if(!drift(w,before,0) || !kick(s,w,&config,total,NULL,offset+(dt-remaining),0)) goto done;
            continue;
        }
        if(!drift(w,before,low)) goto done;
        for(size_t i=0;i<w->body_count;i++) {
            size_t index=ball_rigid_scene_owner_index(s,before[i].id);
            double omega=s->bounded_subsegments?ball_rigid_scene_sweep_energy_turn_bound(&before[i]):ball_rigid_scene_sweep_turn_bound(&before[i]);
            used[i]+=low*(length(before[i].velocity_mps)+omega*s->radius_m[index]);
            if(used[i]>s->displacement_limit_m) {*error="discrete_displacement_budget";goto done;}
        }
        if(!kick(s,w,&config,total,before,offset+(dt-remaining),low)) goto done;
        remaining-=low;
    }
    if(remaining>dt*1e-12) {*error="contact_advance_budget";goto done;}
    if(travel)memcpy(travel,used,w->body_count*sizeof(*used));
    total->frame=tick;w->last_result=*total;ok=true;
done:
    if(events_used)*events_used=events;
    free(total);return ok;
}

bool ball_rigid_scene_contact_advance(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,const char **error){return contact_advance(s,w,dt,tick,error,true,NULL,NULL,true,0);}
bool ball_rigid_scene_contact_drift(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,double *travel,unsigned *events,bool warm_start,double offset,const char **error){return contact_advance(s,w,dt,tick,error,false,travel,events,warm_start,offset);}
