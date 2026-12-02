#include "interop/collision_json_build.h"
#include "interop/collision_family_owner.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

typedef union FamilyState {
    BallRigid3DMultiSphereRuntimeState spheres;
    BallRigid3DBoxBoxDynamicRuntimeState boxes;
} FamilyState;
struct BallCollisionFamilyOwner {
    BallCollisionFamilyKind kind;
    const char* profile;
    FamilyState state;
    CoreSimLoopState loop;
    uint64_t revision;
    bool faulted;
    const char* error;
    BallCollisionFamilyFrame* frames;
#ifdef BALL_FAMILY_TESTING
    unsigned fail_tick;
    bool fail_replay;
#endif
};
static bool refuse(BallCollisionFamilyOwner* o,const char* why) {
    if(o)o->error=why;
    return false;
}
static bool initial(BallCollisionFamilyOwner* o,FamilyState* s) {
    memset(s,0,sizeof(*s));
    return o->kind==BALL_FAMILY_MULTI_SPHERE
        ? ball_rigid3d_multi_sphere_runtime_state_init(o->profile,&s->spheres)
        : ball_rigid3d_box_box_dynamic_runtime_state_init(o->profile,&s->boxes);
}
static BallCollisionFamilyFrame frame_of(const BallCollisionFamilyOwner* o,const FamilyState* s,unsigned tick) {
    BallCollisionFamilyFrame f={0}; f.tick=tick;
    if(o->kind==BALL_FAMILY_MULTI_SPHERE) {
        f.body_count=(unsigned)s->spheres.body_count;
        memcpy(f.bodies,s->spheres.bodies,sizeof(f.bodies));
        f.pair_contacts=s->spheres.sphere_contacts;
        f.wall_contacts=s->spheres.wall_contacts;
        f.containment_violations=s->spheres.containment_violations;
        f.total_pair_impulse_kg_mps=s->spheres.total_sphere_normal_impulse_kg_mps;
        if(s->spheres.sphere_contacts>0){
            const BallRigid3DMultiSphereContactSummary* c=&s->spheres.last_sphere_contact;
            f.has_pair_contact=true;f.pair_contact_tick=c->frame;
            f.contact_body_a_id=c->body_a_id;f.contact_body_b_id=c->body_b_id;
            f.contact_point_m=c->contact_point_m;f.normal_for_a=c->normal;
            f.penetration_m=c->penetration_m;f.normal_impulse_kg_mps=c->normal_impulse_kg_mps;
        }
    } else {
        f.body_count=2; f.bodies[0]=s->boxes.box_a_runtime.body;
        f.bodies[1]=s->boxes.box_b_runtime.body;
        f.pair_contacts=s->boxes.box_box_contacts;
        f.wall_contacts=s->boxes.box_a_runtime.wall_contacts+s->boxes.box_b_runtime.wall_contacts;
        f.angular_responses=s->boxes.angular_response_events;
        f.containment_violations=s->boxes.containment_violations;
        f.total_pair_impulse_kg_mps=s->boxes.total_box_box_normal_impulse_kg_mps;
        if(s->boxes.box_box_contacts>0){
            const BallRigid3DBoxBoxDynamicContactSummary* c=&s->boxes.last_box_box_contact;
            f.has_pair_contact=true;f.pair_contact_tick=c->frame;
            f.contact_body_a_id=c->body_a_id;f.contact_body_b_id=c->body_b_id;
            f.contact_point_m=c->contact_point_m;f.normal_for_a=c->normal_from_b_to_a;
            f.penetration_m=c->penetration_m;f.normal_impulse_kg_mps=c->normal_impulse_kg_mps;
        }
    }
    return f;
}
static bool next(BallCollisionFamilyOwner* o,FamilyState* s,unsigned tick) {
#ifdef BALL_FAMILY_TESTING
    if(o->fail_tick==tick)return false;
#endif
    bool ok=o->kind==BALL_FAMILY_MULTI_SPHERE
        ? ball_rigid3d_multi_sphere_runtime_state_step(&s->spheres)
        : ball_rigid3d_box_box_dynamic_runtime_state_step(&s->boxes);
    if(!ok)return false;
    BallCollisionFamilyFrame f=frame_of(o,s,tick);
    if(f.body_count>4)return false;
    for(unsigned i=0;i<f.body_count;++i)
        if(!ball_rigid_body_validate_3d(&f.bodies[i]))return false;
    return true;
}
BallCollisionFamilyOwner* ball_collision_family_create(const char* profile) {
    if(!profile)return NULL;
    BallCollisionFamilyKind kind;
    const char* stable;
    if(!strcmp(profile,"multi_sphere_gravity_box_z_up_v2")) {
        kind=BALL_FAMILY_MULTI_SPHERE; stable="multi_sphere_gravity_box_z_up_v2";
    } else if(!strcmp(profile,"box_box_dynamic_bounded_z_up_v2")) {
        kind=BALL_FAMILY_DYNAMIC_BOX_PAIR; stable="box_box_dynamic_bounded_z_up_v2";
    } else return NULL;
    BallCollisionFamilyOwner* o=calloc(1,sizeof(*o));
    if(!o)return NULL;
    o->kind=kind; o->profile=stable; o->error="none";
    o->frames=calloc(BALL_FAMILY_LIMIT+1,sizeof(*o->frames));
    if(!o->frames||!initial(o,&o->state)){ball_collision_family_destroy(o);return NULL;}
    double dt=kind==BALL_FAMILY_MULTI_SPHERE?o->state.spheres.dt_s:o->state.boxes.dt_s;
    CoreSimStepPolicy policy={dt,8,true};
    if(!core_sim_loop_init(&o->loop,&policy)){ball_collision_family_destroy(o);return NULL;}
    core_sim_loop_set_paused(&o->loop,true);
    o->frames[0]=frame_of(o,&o->state,0);
    return o;
}
void ball_collision_family_destroy(BallCollisionFamilyOwner* o) {
    if(o){free(o->frames);free(o);}
}
unsigned ball_collision_family_tick(const BallCollisionFamilyOwner* o){return o?(unsigned)o->loop.tick_index:0;}
uint64_t ball_collision_family_revision(const BallCollisionFamilyOwner* o){return o?o->revision:0;}
const char* ball_collision_family_error(const BallCollisionFamilyOwner* o){return o?o->error:"owner_unavailable";}
bool ball_collision_family_step(BallCollisionFamilyOwner* o,unsigned ticks) {
    if(!o)return false;
    if(o->faulted)return refuse(o,"owner_faulted");
    if(!o->loop.paused)return refuse(o,"step_requires_pause");
    unsigned base=ball_collision_family_tick(o);
    if(!ticks||ticks>BALL_FAMILY_STEP_LIMIT||ticks>BALL_FAMILY_LIMIT-base)return refuse(o,"tick_budget");
    FamilyState staged=o->state;
    BallCollisionFamilyFrame frames[BALL_FAMILY_STEP_LIMIT];
    for(unsigned i=0;i<ticks;++i) {
        if(!next(o,&staged,base+i+1)){o->faulted=true;return refuse(o,"solver_fault");}
        frames[i]=frame_of(o,&staged,base+i+1);
    }
    o->state=staged;
    memcpy(o->frames+base+1,frames,ticks*sizeof(*frames));
    o->loop.tick_index+=ticks;
    o->loop.simulation_time_seconds=o->loop.tick_index*o->loop.policy.fixed_dt_seconds;
    o->loop.accumulator_seconds=0;
    ++o->revision; o->error="none";
    return true;
}
static bool tick_pass(void* context,const CoreSimTickContext* tick,CoreSimPassOutcome* result) {
    BallCollisionFamilyOwner* o=context;
    unsigned index=ball_collision_family_tick(o)+1;
    (void)tick;
    if(index>BALL_FAMILY_LIMIT)return false;
    FamilyState staged=o->state;
    if(!next(o,&staged,index)) {
        o->faulted=true; o->error="solver_fault";
        result->status=CORE_SIM_STATUS_PASS_FAILED; result->message=o->error; return false;
    }
    o->state=staged; o->frames[index]=frame_of(o,&staged,index); ++o->revision;
    return true;
}
bool ball_collision_family_advance(BallCollisionFamilyOwner* o,double dt) {
    if(!o)return false;
    if(!isfinite(dt)||dt<0)return refuse(o,"invalid_frame_dt");
    if(o->faulted)return refuse(o,"owner_faulted");
    if(ball_collision_family_tick(o)==BALL_FAMILY_LIMIT){core_sim_loop_set_paused(&o->loop,true);return true;}
    CoreSimPassDescriptor pass={1,"native_family",tick_pass};
    CoreSimPassOrder order={&pass,1};
    CoreSimFrameRequest request={dt,o,&order};
    unsigned remaining=BALL_FAMILY_LIMIT-ball_collision_family_tick(o);
    unsigned previous=o->loop.policy.max_ticks_per_frame;
    if(remaining<previous)o->loop.policy.max_ticks_per_frame=remaining;
    CoreSimFrameOutcome out=core_sim_loop_advance(&o->loop,&request);
    o->loop.policy.max_ticks_per_frame=previous;
    if(o->faulted)core_sim_loop_set_paused(&o->loop,true);
    if(ball_collision_family_tick(o)==BALL_FAMILY_LIMIT)core_sim_loop_set_paused(&o->loop,true);
    return out.status==CORE_SIM_STATUS_OK;
}
bool ball_collision_family_pause(BallCollisionFamilyOwner* o,bool paused) {
    if(!o)return false;
    if(o->faulted)return refuse(o,"owner_faulted");
    if(!paused&&ball_collision_family_tick(o)==BALL_FAMILY_LIMIT)return refuse(o,"tick_budget");
    if(o->loop.paused!=paused){core_sim_loop_set_paused(&o->loop,paused);o->loop.accumulator_seconds=0;++o->revision;}
    o->error="none";return true;
}
bool ball_collision_family_replay(BallCollisionFamilyOwner* o) {
    if(!o)return false;
#ifdef BALL_FAMILY_TESTING
    if(o->fail_replay)return refuse(o,"reset_staging_fault");
#endif
    FamilyState staged;
    if(!initial(o,&staged))return refuse(o,"reset_staging_fault");
    o->state=staged;core_sim_loop_reset(&o->loop);core_sim_loop_set_paused(&o->loop,true);
    memset(o->frames,0,(BALL_FAMILY_LIMIT+1)*sizeof(*o->frames));
    o->frames[0]=frame_of(o,&staged,0);o->faulted=false;o->error="none";++o->revision;return true;
}
bool ball_collision_family_frame(const BallCollisionFamilyOwner* o,unsigned tick,BallCollisionFamilyFrame* out) {
    if(!o||!out||tick>ball_collision_family_tick(o))return false;
    *out=o->frames[tick];return true;
}
bool ball_collision_family_spheres_copy(const BallCollisionFamilyOwner* o,BallRigid3DMultiSphereRuntimeState* out) {
    if(!o||!out||o->kind!=BALL_FAMILY_MULTI_SPHERE)return false;*out=o->state.spheres;return true;
}
bool ball_collision_family_boxes_copy(const BallCollisionFamilyOwner* o,BallRigid3DBoxBoxDynamicRuntimeState* out) {
    if(!o||!out||o->kind!=BALL_FAMILY_DYNAMIC_BOX_PAIR)return false;*out=o->state.boxes;return true;
}
#ifdef BALL_FAMILY_TESTING
void ball_collision_family_inject_step_fault(BallCollisionFamilyOwner* o,unsigned tick){if(o)o->fail_tick=tick;}
void ball_collision_family_inject_replay_fault(BallCollisionFamilyOwner* o,bool fail){if(o)o->fail_replay=fail;}
#endif

static cJSON* vec_json(BallCollisionVec3 v) {
    double values[3]={v.x,v.y,v.z};return cJSON_CreateDoubleArray(values,3);
}
cJSON* ball_collision_family_status(const BallCollisionFamilyOwner* o) {
    if(!o)return NULL;
    cJSON* j=cJSON_CreateObject();
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"ok",true));
    BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"schema",BALL_FAMILY_SCHEMA));
    BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"profile",o->profile));
    BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"coordinate_system","right_handed_z_up_meters"));
#ifdef BALL_SCENE_ENGINE_SHA256
    BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"engine_sha256",BALL_SCENE_ENGINE_SHA256));
#else
#error "Family diagnostics require a bound engine identity"
#endif
    BALL_JSON_REQUIRE(ball_json_build_u64(j,"tick",o->loop.tick_index));BALL_JSON_REQUIRE(ball_json_build_u64(j,"revision",o->revision));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"paused",o->loop.paused));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"faulted",o->faulted));
    BALL_JSON_REQUIRE(cJSON_AddStringToObject(j,"error",o->error));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"dt_s",o->loop.policy.fixed_dt_seconds));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"body_count",o->kind==BALL_FAMILY_MULTI_SPHERE?4:2));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"maximum_ticks",BALL_FAMILY_LIMIT));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"maximum_step_ticks",BALL_FAMILY_STEP_LIMIT));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"maximum_ticks_per_frame",o->loop.policy.max_ticks_per_frame));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"drop_excess_time_on_clamp",o->loop.policy.drop_excess_accumulator_on_clamp));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"maximum_retained_frames",BALL_FAMILY_LIMIT+1));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"allocated_body_slots_per_frame",4));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"retained_frames",o->loop.tick_index+1));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"allocated_frame_bytes",(BALL_FAMILY_LIMIT+1)*sizeof(*o->frames)));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"checkpoint_resume",false));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"editing",false));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"scene_renderer_bridge",false));
    return j;
json_failed:cJSON_Delete(j);return NULL;
}
cJSON* ball_collision_family_snapshot(const BallCollisionFamilyOwner* o,unsigned tick) {
    BallCollisionFamilyFrame f;
    if(!ball_collision_family_frame(o,tick,&f))return NULL;
    cJSON* j=cJSON_CreateObject();
    BALL_JSON_REQUIRE(ball_json_build_u64(j,"tick",tick));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"time_s",tick*o->loop.policy.fixed_dt_seconds));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"pair_contacts",f.pair_contacts));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"wall_contacts",f.wall_contacts));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"angular_responses",f.angular_responses));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"containment_violations",f.containment_violations));
    BALL_JSON_REQUIRE(cJSON_AddNumberToObject(j,"total_pair_impulse_kg_mps",f.total_pair_impulse_kg_mps));
    BALL_JSON_REQUIRE(cJSON_AddBoolToObject(j,"wall_contact_details_retained",false));
    if(f.has_pair_contact){
        cJSON* contact=cJSON_AddObjectToObject(j,"most_recent_pair_contact");BALL_JSON_REQUIRE(contact);
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(contact,"tick",f.pair_contact_tick));
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(contact,"body_a_id",f.contact_body_a_id));
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(contact,"body_b_id",f.contact_body_b_id));
        BALL_JSON_REQUIRE(ball_json_build_item(contact,"point_m",vec_json(f.contact_point_m)));
        BALL_JSON_REQUIRE(ball_json_build_item(contact,"normal_for_a",vec_json(f.normal_for_a)));
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(contact,"penetration_m",f.penetration_m));
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(contact,"normal_impulse_kg_mps",f.normal_impulse_kg_mps));
    }
    cJSON* bodies=cJSON_AddArrayToObject(j,"bodies");BALL_JSON_REQUIRE(bodies);
    for(unsigned i=0;i<f.body_count;++i) {
        const BallRigidBody3D* b=&f.bodies[i];
        cJSON* body=cJSON_CreateObject();
        BALL_JSON_REQUIRE(ball_json_build_item(bodies,NULL,body));
        BALL_JSON_REQUIRE(cJSON_AddNumberToObject(body,"body_id",b->id));
        BALL_JSON_REQUIRE(ball_json_build_item(body,"position_m",vec_json(b->position_m)));
        BALL_JSON_REQUIRE(ball_json_build_item(body,"linear_velocity_mps",vec_json(b->velocity_mps)));
        BALL_JSON_REQUIRE(ball_json_build_item(body,"angular_velocity_radps",vec_json(b->angular_velocity_radps)));
        double q[4]={b->orientation.w,b->orientation.x,b->orientation.y,b->orientation.z};
        BALL_JSON_REQUIRE(ball_json_build_item(body,"orientation_wxyz",cJSON_CreateDoubleArray(q,4)));
        BALL_JSON_REQUIRE(cJSON_AddStringToObject(body,"shape",ball_collision_shape_kind_3d_name(b->shape.kind)));
        if(b->shape.kind==BALL_COLLISION_SHAPE_3D_SPHERE)BALL_JSON_REQUIRE(cJSON_AddNumberToObject(body,"radius_m",b->shape.data.sphere.radius_m));
        else BALL_JSON_REQUIRE(ball_json_build_item(body,"half_extents_m",vec_json(b->shape.data.box.half_extents_m)));

    }
    return j;
json_failed:cJSON_Delete(j);return NULL;
}
