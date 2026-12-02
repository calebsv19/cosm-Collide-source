#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { P41_S2_BODY_COUNT = BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D };
static const double P41_S2_ENERGY_GAIN_RELATIVE = 0.10;
static const double P41_S2_MOMENTUM_ERROR_RELATIVE = 1.0e-8;
static const double P41_S2_RESPONSE_EPSILON = 1.0e-7;

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x-b.x, a.y-b.y, a.z-b.z};
}
static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x*b.x+a.y*b.y+a.z*b.z;
}
static double length(BallCollisionVec3 v) { return sqrt(dot(v, v)); }

static double body_energy(const BallRigidBody3D* b) {
    const BallCollisionVec3 w = b->angular_velocity_radps;
    return .5*b->mass_kg*dot(b->velocity_mps, b->velocity_mps) +
        .5*(b->inertia_kg_m2.x*w.x*w.x+b->inertia_kg_m2.y*w.y*w.y+
            b->inertia_kg_m2.z*w.z*w.z);
}
static double pair_energy(const BallRigid3DCompoundBody b[P41_S2_BODY_COUNT]) {
    return body_energy(&b[0].body)+body_energy(&b[1].body);
}
static BallCollisionVec3 pair_momentum(
    const BallRigid3DCompoundBody b[P41_S2_BODY_COUNT]) {
    return (BallCollisionVec3){
        b[0].body.mass_kg*b[0].body.velocity_mps.x+
            b[1].body.mass_kg*b[1].body.velocity_mps.x,
        b[0].body.mass_kg*b[0].body.velocity_mps.y+
            b[1].body.mass_kg*b[1].body.velocity_mps.y,
        b[0].body.mass_kg*b[0].body.velocity_mps.z+
            b[1].body.mass_kg*b[1].body.velocity_mps.z};
}

static const BallCollisionRepresentationArtifact3D* find_artifact(
    const BallRigidGeneratedSceneShape3D* shape,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D]) {
    const char* role = shape
        ? ball_rigid_generated_scene_role_3d_name(shape->representation_role)
        : NULL;
    if (!shape || !artifacts || !role) return NULL;
    for (size_t i=0;i<BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D;++i) {
        const BallCollisionRepresentationArtifact3D* a=artifacts[i];
        if (!a || strcmp(a->metadata.calibration_id,shape->calibration_id))
            continue;
        if (strcmp(a->metadata.role_id,role) ||
            strcmp(a->metadata.manifest_sha256,shape->manifest_sha256) ||
            strcmp(a->metadata.source_asset_id,shape->source_asset_id) ||
            strcmp(a->metadata.source_sha256,shape->source_sha256) ||
            a->metadata.geometry_hash!=shape->geometry_hash ||
            a->metadata.body_hash!=shape->body_hash ||
            !ball_collision_compound_asset_3d_validate(&a->owned.compound))
            return NULL;
        return a;
    }
    return NULL;
}

static bool pair_overlaps(const BallRigid3DCompoundBody* a,
                          const BallRigid3DCompoundBody* b,bool* overlap) {
    if(!a||!b||!overlap)return false;
    *overlap=false;
    for(size_t i=0;i<a->compound->child_count;++i){
        BallGjkShape3D sa;
        if(!ball_rigid3d_compound_body_child_shape(a,i,&sa))return false;
        for(size_t j=0;j<b->compound->child_count;++j){
            BallGjkShape3D sb; BallConvexPenetrationResult3D q;
            if(!ball_rigid3d_compound_body_child_shape(b,j,&sb)||
               !ball_convex_penetration_3d(&sa,&sb,64,&q))return false;
            if(q.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP){
                *overlap=true;return true;
            }
        }
    }
    return true;
}

static double step_correction(const BallRigid3DCompoundWorldStepResult* step){
    double v=step->maximum_split_correction_m;
    for(size_t i=0;i<step->constraints_solved;++i)
        v=fmax(v,step->constraints[i].solver.position_correction_m);
    return v;
}
static void collect_children(
    const BallRigid3DCompoundWorldStepResult* step,
    const BallRigid3DCompoundBody b[P41_S2_BODY_COUNT],uint64_t masks[2]){
    for(size_t i=0;i<step->constraints_solved;++i){
        const BallRigid3DCompoundWorldConstraintResult* c=&step->constraints[i];
        const bool direct=c->body_a_id==b[0].body.id;
        for(size_t j=0;j<c->contacts.contact_count;++j){
            const BallRigidCompoundContactPoint3D* p=&c->contacts.contacts[j];
            const size_t a=direct?p->child_a:p->child_b;
            const size_t d=direct?p->child_b:p->child_a;
            if(a<64)masks[0]|=UINT64_C(1)<<a;
            if(d<64)masks[1]|=UINT64_C(1)<<d;
        }
    }
}

static uint64_t hash_bytes(uint64_t h,const void* data,size_t size){
    const unsigned char* p=data;
    for(size_t i=0;i<size;++i){h^=p[i];h*=UINT64_C(1099511628211);}
    return h;
}
static uint64_t hash_u64(uint64_t h,uint64_t value){
    return hash_bytes(h,&value,sizeof(value));
}
static uint64_t hash_double(uint64_t h,double value){
    return hash_bytes(h,&value,sizeof(value));
}
static uint64_t hash_vec3(uint64_t h,BallCollisionVec3 value){
    h=hash_double(h,value.x);
    h=hash_double(h,value.y);
    return hash_double(h,value.z);
}
static uint64_t hash_quat(uint64_t h,BallCollisionQuat3D value){
    h=hash_double(h,value.w);
    h=hash_double(h,value.x);
    h=hash_double(h,value.y);
    return hash_double(h,value.z);
}
static uint64_t result_digest(
    const BallRigidGeneratedSceneExecutionResult3D* r){
    uint64_t h=UINT64_C(1469598103934665603);
    h=hash_u64(h,r->descriptor_digest);
    h=hash_u64(h,(uint64_t)r->behavior);
    h=hash_u64(h,r->evidence.ticks_executed);
    h=hash_u64(h,r->evidence.terminal_separation_frames);
    h=hash_u64(h,(uint64_t)r->evidence.maximum_retained_contacts);
    h=hash_u64(h,r->evidence.capacity_pressure);
    h=hash_u64(h,r->evidence.finite_state);
    h=hash_u64(h,r->evidence.exact_initial_separation);
    h=hash_u64(h,r->evidence.response_velocity_change);
    h=hash_u64(h,r->evidence.response_angular_change);
    h=hash_u64(h,r->evidence.provenance_complete);
    h=hash_double(h,r->evidence.maximum_penetration_m);
    h=hash_double(h,r->evidence.maximum_position_correction_m);
    h=hash_double(h,r->evidence.maximum_normal_impulse_kg_mps);
    h=hash_double(h,r->evidence.initial_kinetic_energy_j);
    h=hash_double(h,r->evidence.maximum_kinetic_energy_j);
    h=hash_double(h,r->evidence.final_kinetic_energy_j);
    h=hash_double(h,r->evidence.maximum_momentum_error_kg_mps);
    h=hash_double(h,r->evidence.maximum_linear_velocity_change_mps);
    h=hash_double(h,r->evidence.maximum_angular_velocity_change_radps);
    for(size_t i=0;i<P41_S2_BODY_COUNT;++i)
        h=hash_u64(h,r->evidence.body_child_masks[i]);
    h=hash_u64(h,(uint64_t)r->episodes.episode_count);
    h=hash_u64(h,r->episodes.total_contact_frames);
    h=hash_u64(h,r->episodes.minimum_inter_episode_gap_frames);
    h=hash_u64(h,r->episodes.terminal_separation_frames);
    h=hash_u64(h,r->episodes.capacity_pressure);
    for(size_t i=0;i<r->episodes.episode_count;++i){
        const BallRigidCollisionContactEpisode3D* e=&r->episodes.episodes[i];
        h=hash_u64(h,e->begin_tick);
        h=hash_u64(h,e->last_active_tick);
        h=hash_u64(h,e->first_separated_tick);
        h=hash_u64(h,e->active_frames);
        h=hash_u64(h,e->response_frames);
        h=hash_double(h,e->maximum_penetration_m);
        h=hash_double(h,e->maximum_normal_impulse_kg_mps);
        h=hash_double(h,e->maximum_position_correction_m);
        h=hash_u64(h,e->target_children_mask);
    }
    h=hash_u64(h,r->stream.schema_version);
    h=hash_u64(h,r->stream.scenario_version);
    h=hash_bytes(h,r->stream.scenario_id,strlen(r->stream.scenario_id)+1);
    h=hash_double(h,r->stream.fixed_dt_s);
    h=hash_u64(h,(uint64_t)r->stream.frame_count);
    for(size_t i=0;i<r->stream.frame_count;++i){
        const BallRigidCollisionVisualFrame3D* f=&r->stream.frames[i];
        h=hash_u64(h,f->tick);
        h=hash_u64(h,(uint64_t)f->body_count);
        for(size_t j=0;j<f->body_count;++j){
            const BallRigidCollisionVisualBody3D* b=&f->bodies[j];
            h=hash_u64(h,(uint64_t)b->body_id);
            h=hash_u64(h,(uint64_t)b->kind);
            h=hash_u64(h,(uint64_t)b->motion);
            h=hash_u64(h,(uint64_t)b->representation_slot);
            h=hash_vec3(h,b->half_extent_m);
            h=hash_vec3(h,b->position_m);
            h=hash_quat(h,b->orientation);
            h=hash_vec3(h,b->linear_velocity_mps);
            h=hash_vec3(h,b->angular_velocity_radps);
            h=hash_u64(h,b->sleeping);
            h=hash_u64(h,b->supported);
        }
        h=hash_u64(h,(uint64_t)f->query_kind);
        h=hash_u64(h,f->contact_active);
        h=hash_u64(h,f->floor_visible);
        h=hash_u64(h,f->query_only);
        h=hash_double(h,f->penetration_depth_m);
        h=hash_double(h,f->normal_impulse_kg_mps);
        h=hash_double(h,f->position_correction_m);
        h=hash_u64(h,f->target_children_mask);
        h=hash_u64(h,(uint64_t)f->primary_target_child);
        h=hash_u64(h,(uint64_t)f->semantic_phase);
    }
    return h;
}

void ball_rigid_generated_scene_execution_result_3d_init(
    BallRigidGeneratedSceneExecutionResult3D* r){
    if(!r)return;memset(r,0,sizeof(*r));
    ball_rigid_collision_visual_stream_3d_init(&r->stream);
}
void ball_rigid_generated_scene_execution_result_3d_free(
    BallRigidGeneratedSceneExecutionResult3D* r){
    if(!r)return;ball_rigid_collision_visual_stream_3d_free(&r->stream);
    memset(r,0,sizeof(*r));
}
static void reject(BallRigidGeneratedSceneExecutionResult3D* r,
                   BallRigidGeneratedSceneExecutionFailure3D f,
                   BallRigidGeneratedSceneBehaviorClass3D b){
    r->failure=f;r->behavior=b;r->accepted=false;
}

bool ball_rigid_generated_scene_execute_3d(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    bool reverse_registration,
    BallRigidGeneratedSceneExecutionResult3D* output){
    if(!output)return false;
    BallRigidGeneratedSceneExecutionResult3D r;
    ball_rigid_generated_scene_execution_result_3d_init(&r);
    r.evidence.finite_state=true;
    if(!descriptor||!artifacts){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_INPUT,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
        *output=r;return true;
    }
    r.descriptor_digest=descriptor->descriptor_digest;
    if(!ball_rigid_generated_scene_descriptor_3d_validate(descriptor)){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_DESCRIPTOR,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
        *output=r;return true;
    }
    const BallCollisionRepresentationArtifact3D* a[2]={
        find_artifact(&descriptor->bodies[0].shape,artifacts),
        find_artifact(&descriptor->bodies[1].shape,artifacts)};
    if(!a[0]||!a[1]){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_ARTIFACT,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
        *output=r;return true;
    }
    BallRigid3DCompoundBody b[2];
    for(size_t i=0;i<2;++i){
        const BallRigidGeneratedSceneBodyDescriptor3D* d=&descriptor->bodies[i];
        if(!ball_rigid3d_compound_body_init_dynamic(
               &b[i],d->body_id,&a[i]->owned.compound,d->position_m,
               d->linear_velocity_mps,d->mass_kg,
               ball_rigid_body_material_3d(d->restitution,d->friction))){
            reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_BODY,
                   BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
            *output=r;return true;
        }
        b[i].body.orientation=d->orientation;
        b[i].body.angular_velocity_radps=d->angular_velocity_radps;
        if(!ball_rigid3d_compound_body_validate(&b[i])){
            reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_BODY,
                   BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
            *output=r;return true;
        }
    }
    bool overlap=false;
    if(!pair_overlaps(&b[0],&b[1],&overlap)||overlap){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_INITIAL_STATE,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
        *output=r;return true;
    }
    r.evidence.exact_initial_separation=true;

    BallRigid3DCompoundConstraintWorld* world=malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step=malloc(sizeof(*step));
    if(!world||!step){free(world);free(step);
        ball_rigid_generated_scene_execution_result_3d_free(&r);return false;}
    ball_rigid3d_compound_constraint_world_init(world);
    const bool added=reverse_registration
        ?ball_rigid3d_compound_constraint_world_add_body(world,&b[1])&&
         ball_rigid3d_compound_constraint_world_add_body(world,&b[0])
        :ball_rigid3d_compound_constraint_world_add_body(world,&b[0])&&
         ball_rigid3d_compound_constraint_world_add_body(world,&b[1]);
    if(!added){free(step);free(world);
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_WORLD,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE);
        *output=r;return true;}

    BallRigidCollisionScenarioDescriptor3D sd={.scenario_version=1};
    snprintf(sd.scenario_id,sizeof(sd.scenario_id),"p41_s2_%016llx",
             (unsigned long long)descriptor->descriptor_digest);
    BallRigidCollisionVisualRecorder3D recorder;
    if(!ball_rigid_collision_visual_recorder_3d_begin(
           &recorder,&r.stream,&sd,descriptor->fixed_dt_s,
           (size_t)descriptor->maximum_ticks+1)){
        free(step);free(world);
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_RECORDER,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_CAPACITY_FAILURE);
        *output=r;return true;}
    recorder.primary_kind=recorder.secondary_kind=
        BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
    recorder.primary_motion=recorder.secondary_motion=
        BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
    recorder.secondary_representation_slot=1;
    if(!ball_rigid_collision_visual_recorder_3d_capture(
           &recorder,0,&b[0],&b[1],BALL_CONVEX_PENETRATION_3D_SEPARATED,
           0,0,0,0,SIZE_MAX,BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE)){
        free(step);free(world);return false;}

    const BallCollisionVec3 p0=pair_momentum(b);
    const BallCollisionVec3 v0[2]={b[0].body.velocity_mps,b[1].body.velocity_mps};
    const BallCollisionVec3 w0[2]={b[0].body.angular_velocity_radps,
                                    b[1].body.angular_velocity_radps};
    r.evidence.initial_kinetic_energy_j=pair_energy(b);
    r.evidence.maximum_kinetic_energy_j=r.evidence.initial_kinetic_energy_j;
    const double characteristic=fmax(.01,fmin(
        descriptor->bodies[0].shape.bounding_radius_m,
        descriptor->bodies[1].shape.bounding_radius_m));
    BallRigid3DCompoundWorldConfig config=
        ball_rigid3d_compound_world_legacy_y_up_config();
    config.contact_anchor_scale=config.pair_solver.contact_anchor_scale=
        characteristic;
    config.child_aabb_padding_m=fmax(1e-10,characteristic*1e-8);
    config.pair_solver.position_slop_m=characteristic*.0005;
    config.pair_solver.max_position_correction_m=characteristic*.05;
    config.deep_overlap_threshold_m=characteristic*.05;
    config.split_max_correction_m=characteristic*.025;
    config.finalize_static_overlap_velocity=false;
    uint32_t separated=0;bool contact_seen=false;
    for(uint32_t tick=1;tick<=descriptor->maximum_ticks;++tick){
        for(size_t i=0;i<2;++i){
            b[i].body.position_m=(BallCollisionVec3){
                b[i].body.position_m.x+b[i].body.velocity_mps.x*descriptor->fixed_dt_s,
                b[i].body.position_m.y+b[i].body.velocity_mps.y*descriptor->fixed_dt_s,
                b[i].body.position_m.z+b[i].body.velocity_mps.z*descriptor->fixed_dt_s};
            if(!ball_rigid_body_integrate_orientation_3d(
                   &b[i].body,descriptor->fixed_dt_s))
                r.evidence.finite_state=false;
        }
        if(!r.evidence.finite_state||
           !ball_rigid3d_compound_constraint_world_step(world,tick,&config,step)){
            free(step);free(world);
            reject(&r,r.evidence.finite_state
                ?BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_WORLD
                :BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONFINITE_STATE,
                BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE);
            *output=r;return true;
        }
        const double energy=pair_energy(b);
        const double momentum_error=length(sub(pair_momentum(b),p0));
        if(!isfinite(energy)||!isfinite(momentum_error)||
           !ball_rigid3d_compound_body_validate(&b[0])||
           !ball_rigid3d_compound_body_validate(&b[1])){
            free(step);free(world);r.evidence.finite_state=false;
            reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONFINITE_STATE,
                   BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE);
            *output=r;return true;
        }
        r.evidence.ticks_executed=tick;
        r.evidence.maximum_penetration_m=fmax(
            r.evidence.maximum_penetration_m,step->maximum_penetration_m);
        const double correction=step_correction(step);
        r.evidence.maximum_position_correction_m=fmax(
            r.evidence.maximum_position_correction_m,correction);
        r.evidence.maximum_normal_impulse_kg_mps=fmax(
            r.evidence.maximum_normal_impulse_kg_mps,step->solved_impulse_kg_mps);
        r.evidence.maximum_kinetic_energy_j=fmax(
            r.evidence.maximum_kinetic_energy_j,energy);
        r.evidence.maximum_momentum_error_kg_mps=fmax(
            r.evidence.maximum_momentum_error_kg_mps,momentum_error);
        r.evidence.maximum_retained_contacts=
            step->retained_contacts>r.evidence.maximum_retained_contacts
                ?step->retained_contacts:r.evidence.maximum_retained_contacts;
        r.evidence.capacity_pressure|=
            step->capacity_pressure||step->dropped_contacts>0;
        collect_children(step,b,r.evidence.body_child_masks);
        for(size_t i=0;i<2;++i){
            r.evidence.maximum_linear_velocity_change_mps=fmax(
                r.evidence.maximum_linear_velocity_change_mps,
                length(sub(b[i].body.velocity_mps,v0[i])));
            r.evidence.maximum_angular_velocity_change_radps=fmax(
                r.evidence.maximum_angular_velocity_change_radps,
                length(sub(b[i].body.angular_velocity_radps,w0[i])));
        }
        const bool contact=step->constraints_solved>0;
        if(contact){contact_seen=true;separated=0;}
        else if(contact_seen)++separated;
        if(!ball_rigid_collision_visual_recorder_3d_capture(
               &recorder,tick,&b[0],&b[1],
               contact?BALL_CONVEX_PENETRATION_3D_OVERLAP:
                       BALL_CONVEX_PENETRATION_3D_SEPARATED,
               step->maximum_penetration_m,step->solved_impulse_kg_mps,
               correction,r.evidence.body_child_masks[1],SIZE_MAX,
               BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE)){
            free(step);free(world);return false;}
        if(contact_seen&&separated>=descriptor->separation_hold_ticks)break;
    }
    free(step);free(world);
    r.evidence.terminal_separation_frames=separated;
    r.evidence.final_kinetic_energy_j=pair_energy(b);
    if(!ball_rigid_collision_contact_episode_summary_3d(&r.stream,&r.episodes)){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_EPISODE,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE);
        *output=r;return true;}
    r.evidence.capacity_pressure|=r.episodes.capacity_pressure;
    r.evidence.response_velocity_change=
        r.evidence.maximum_linear_velocity_change_mps>P41_S2_RESPONSE_EPSILON;
    r.evidence.response_angular_change=
        r.evidence.maximum_angular_velocity_change_radps>P41_S2_RESPONSE_EPSILON;
    r.evidence.provenance_complete=r.episodes.episode_count==0||
        (r.evidence.body_child_masks[0]&&r.evidence.body_child_masks[1]);
    if(r.evidence.capacity_pressure){
        reject(&r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_CAPACITY,
               BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_CAPACITY_FAILURE);
    }else if(!r.episodes.episode_count){
        r.behavior=BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SEPARATED_MISS;
        r.accepted=r.evidence.ticks_executed==descriptor->maximum_ticks;
    }else{
        bool response=true;
        for(size_t i=0;i<r.episodes.episode_count;++i)
            response&=r.episodes.episodes[i].response_frames>0;
        const bool continuing=r.stream.frames[r.stream.frame_count-1].contact_active;
        r.behavior=continuing
            ?BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_CONTINUING_CONTACT_AT_HORIZON
            :r.episodes.episode_count==1
                ?BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE
                :BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_MULTI_EPISODE_RESPONSE;
        const double bound=characteristic*.05;
        const bool terminal=continuing
            ?r.evidence.ticks_executed==descriptor->maximum_ticks
            :r.evidence.terminal_separation_frames>=descriptor->separation_hold_ticks;
        r.accepted=response&&terminal&&r.evidence.response_velocity_change&&
            r.evidence.response_angular_change&&r.evidence.provenance_complete&&
            r.evidence.maximum_penetration_m<=bound&&
            r.evidence.maximum_position_correction_m<=bound&&
            r.evidence.maximum_kinetic_energy_j<=
                r.evidence.initial_kinetic_energy_j*
                    (1.0+P41_S2_ENERGY_GAIN_RELATIVE)&&
            r.evidence.maximum_momentum_error_kg_mps<=
                P41_S2_MOMENTUM_ERROR_RELATIVE*fmax(1.0,length(p0));
        if(!r.accepted)reject(
            &r,BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_PHYSICAL_INVARIANT,
            BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE);
    }
    if(r.accepted)r.failure=BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONE;
    r.execution_digest=result_digest(&r);
    *output=r;return true;
}

const char* ball_rigid_generated_scene_execution_failure_3d_name(
    BallRigidGeneratedSceneExecutionFailure3D f){
    static const char* names[]={"none","input","descriptor","artifact",
        "initial_state","body","world","recorder","nonfinite_state","capacity",
        "episode","physical_invariant"};
    return f>=BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONE&&
           f<=BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_PHYSICAL_INVARIANT
        ?names[f]:NULL;
}
