#include "control/collision_control_internal.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool ball_control_refresh(BallControl *c) {
    if(!c||!pthread_equal(c->thread,pthread_self())||ball_collision_session_readback(c->session,c->snapshot)||ball_collision_session_status(c->session,&c->status))return false;
    if(strcmp(c->input,c->snapshot->input_sha256)){snprintf(c->input,sizeof(c->input),"%s",c->snapshot->input_sha256);++c->experiment;}
    if(c->observed_revision!=c->snapshot->revision||c->observed_paused!=c->status.paused||c->observed_modal!=c->modal) {
        if(c->revision==UINT64_MAX)return false;
        ++c->revision;c->observed_revision=c->snapshot->revision;c->observed_paused=c->status.paused;c->observed_modal=c->modal;
    }
    return true;
}
BallControl *ball_control_create(BallCollisionSession *s,bool desktop,bool writable) {
    if(!s)return NULL;
    BallControl *c=calloc(1,sizeof(*c));if(!c)return NULL;
    c->snapshot=calloc(1,sizeof(*c->snapshot));if(!c->snapshot){free(c);return NULL;}
    unsigned char random[16];FILE *f=fopen("/dev/urandom","rb");
    bool entropy=f&&fread(random,1,sizeof(random),f)==sizeof(random);if(f)fclose(f);
    if(!entropy){free(c->snapshot);free(c);return NULL;}
    for(size_t i=0;i<sizeof(random);++i)snprintf(c->instance+2*i,3,"%02x",random[i]);
    c->session=s;c->thread=pthread_self();c->desktop=desktop;c->writable=writable;
    const char *root=getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");ball_control_set_resource_root(c,root&&root[0]?root:"assets");
    if(!ball_control_jobs_init(c)||!ball_control_refresh(c)){ball_control_destroy(c);return NULL;}
    return c;
}
void ball_control_destroy(BallControl *c){if(!c)return;ball_control_jobs_destroy(c);for(size_t i=0;i<c->receipt_count;++i)free(c->receipts[i].request);free(c->snapshot);free(c);}
void ball_control_set_resource_root(BallControl *c,const char *root){if(c&&root&&strlen(root)<sizeof(c->resource_root))snprintf(c->resource_root,sizeof(c->resource_root),"%s",root);}
void ball_control_set_modal(BallControl *c,bool modal){if(c)c->modal=modal;}
const char *ball_control_instance(const BallControl *c){return c?c->instance:NULL;}
bool ball_control_active_job(const BallControl *c){if(!c)return false;for(size_t i=0;i<c->job_count;++i)if(c->jobs[i].active)return true;return false;}
void ball_control_service(BallControl *c){ball_control_jobs_service(c);}
static cJSON *vec(BallCollisionVec3 v){cJSON *a=cJSON_CreateArray();cJSON_AddItemToArray(a,cJSON_CreateNumber(v.x));cJSON_AddItemToArray(a,cJSON_CreateNumber(v.y));cJSON_AddItemToArray(a,cJSON_CreateNumber(v.z));return a;}
cJSON *ball_control_state(BallControl *c) {
    if(!ball_control_refresh(c))return ball_control_error("owner_unavailable");
    const BallSessionSnapshot *s=c->snapshot;cJSON *o=cJSON_CreateObject();
    if(!cJSON_AddBoolToObject(o,"ok",true))goto failed;if(!cJSON_AddStringToObject(o,"instance_id",c->instance))goto failed;
    if(!cJSON_AddStringToObject(o,"session_id","1"))goto failed;if(!ball_control_u64(o,"experiment_id",c->experiment))goto failed;
    if(!ball_control_u64(o,"revision",c->revision))goto failed;if(!ball_control_u64(o,"session_revision",s->revision))goto failed;if(!ball_control_u64(o,"tick",s->tick))goto failed;if(!ball_control_u64(o,"seed",s->seed))goto failed;
    if(!cJSON_AddStringToObject(o,"ownership",c->desktop?"desktop_runtime":"headless_runtime"))goto failed;
    if(!cJSON_AddStringToObject(o,"profile",s->profile))goto failed;if(!cJSON_AddStringToObject(o,"input_sha256",s->input_sha256))goto failed;if(!cJSON_AddStringToObject(o,"engine_sha256",s->engine_sha256))goto failed;
    char digest[17];snprintf(digest,sizeof(digest),"%016" PRIx64,s->state_digest);if(!cJSON_AddStringToObject(o,"state_digest",digest))goto failed;
    if(!cJSON_AddBoolToObject(o,"paused",c->status.paused))goto failed;if(!cJSON_AddBoolToObject(o,"faulted",c->status.faulted))goto failed;if(!cJSON_AddBoolToObject(o,"dirty",s->document_dirty))goto failed;
    if(!cJSON_AddBoolToObject(o,"modal_busy",c->modal))goto failed;if(!cJSON_AddBoolToObject(o,"job_busy",ball_control_active_job(c)))goto failed;if(!cJSON_AddNumberToObject(o,"time_s",s->simulation_time_s))goto failed;
    if(!cJSON_AddNumberToObject(o,"fixed_dt_s",s->fixed_dt_s))goto failed;if(!cJSON_AddStringToObject(o,"fault",ball_collision_session_error_name(c->status.fault)))goto failed;
    if(!ball_control_u64(o,"attempted_tick",c->status.attempted_tick))goto failed;if(!cJSON_AddNumberToObject(o,"failed_pass",c->status.failed_pass_id))goto failed;
    return o;
failed:cJSON_Delete(o);return NULL;
}
static cJSON *capabilities(BallControl *c) {
    cJSON *o=cJSON_CreateObject();cJSON_AddBoolToObject(o,"ok",true);cJSON_AddStringToObject(o,"profile",BALL_COLLISION_SESSION_PROFILE);
    cJSON_AddBoolToObject(o,"writable",c->writable);cJSON_AddBoolToObject(o,"copied_readback",true);cJSON_AddBoolToObject(o,"live_simulation",true);
    cJSON_AddBoolToObject(o,"recorded_playback",false);cJSON_AddNumberToObject(o,"body_count",BALL_SESSION_BODIES);
    cJSON_AddNumberToObject(o,"direct_step_limit",32);cJSON_AddNumberToObject(o,"checkpoint_total_ticks",BALL_CHECKPOINT_MAX_TICKS);
    cJSON_AddNumberToObject(o,"request_bytes",BALL_CONTROL_REQUEST_BYTES);cJSON_AddNumberToObject(o,"reply_bytes",BALL_CONTROL_REPLY_BYTES);cJSON_AddNumberToObject(o,"receipt_count",BALL_CONTROL_RECEIPTS);
    cJSON_AddBoolToObject(o,"jobs_enabled",c->job_root[0]!=0&&c->job_root_fd>=0&&c->writable);cJSON_AddNumberToObject(o,"job_capacity",BALL_CONTROL_JOB_COUNT);cJSON_AddNumberToObject(o,"tick_quantum",1);cJSON_AddNumberToObject(o,"wall_ms_max",60000);cJSON_AddNumberToObject(o,"output_bytes_min",524288);cJSON_AddNumberToObject(o,"output_bytes_max",BALL_CONTROL_JOB_OUTPUT_MAX);cJSON_AddNumberToObject(o,"sample_limit_max",BALL_CONTROL_JOB_SAMPLES);cJSON_AddNumberToObject(o,"root_bytes_max",BALL_CONTROL_ROOT_OUTPUT_MAX);cJSON_AddNumberToObject(o,"root_writer_limit",1);
    cJSON_AddStringToObject(o,"revision_policy","control guard epoch observes native publication, pause and modal; session_revision is the copied native publication revision");
    cJSON_AddStringToObject(o,"receipt_lifetime","native_instance; no eviction; restart invalidates");
    cJSON_AddStringToObject(o,"headless_play_policy","intent_only; exact step or run required");return o;
}
static cJSON *descriptors(BallControl *c) {
    BallCollisionExperiment e;if(ball_collision_session_experiment(c->session,&e))return ball_control_error("owner_unavailable");
    cJSON *o=ball_control_state(c),*a=cJSON_CreateArray();cJSON_AddItemToObject(o,"fields",a);
    const char *names[]={"position","orientation","velocity","angular_velocity","friction","restitution","title"};
    const char *units[]={"m","unit quaternion","m/s","rad/s","dimensionless","dimensionless","UTF-8"};
    for(size_t i=0;i<7;++i){cJSON *d=cJSON_CreateObject();cJSON_AddStringToObject(d,"name",names[i]);cJSON_AddStringToObject(d,"unit",units[i]);cJSON_AddBoolToObject(d,"paused_only",true);cJSON_AddItemToArray(a,d);}
    cJSON_AddNumberToObject(o,"velocity_abs_max",10);cJSON_AddNumberToObject(o,"angular_abs_max",10);cJSON_AddNumberToObject(o,"friction_max",2);cJSON_AddNumberToObject(o,"restitution_max",1);
    cJSON *values=cJSON_CreateObject();cJSON_AddItemToObject(o,"initial_values",values);cJSON_AddStringToObject(values,"title",e.title);cJSON_AddItemToObject(values,"position",vec(e.bodies[0].initial.position_m));cJSON_AddItemToObject(values,"velocity",vec(e.bodies[0].initial.velocity_mps));cJSON_AddItemToObject(values,"angular_velocity",vec(e.bodies[0].initial.angular_velocity_radps));cJSON_AddNumberToObject(values,"friction",e.bodies[0].initial.material.friction);cJSON_AddNumberToObject(values,"restitution",e.bodies[0].initial.material.restitution);cJSON *quat=cJSON_CreateArray();double qv[]={e.bodies[0].initial.orientation.w,e.bodies[0].initial.orientation.x,e.bodies[0].initial.orientation.y,e.bodies[0].initial.orientation.z};for(size_t i=0;i<4;++i)cJSON_AddItemToArray(quat,cJSON_CreateNumber(qv[i]));cJSON_AddItemToObject(values,"orientation",quat);
    cJSON_AddStringToObject(o,"title",e.title);cJSON_AddStringToObject(o,"edit_policy","body.4201 only; fixed geometry/mass/gravity/walls; finite input; normalized quaternion; room fit");return o;
}
static cJSON *summary(BallControl *c) {
    cJSON *o=ball_control_state(c),*b=cJSON_CreateArray();cJSON_AddItemToObject(o,"bodies",b);
    for(size_t i=0;i<c->snapshot->body_count;++i){const BallRigidBody3D *v=&c->snapshot->bodies[i];cJSON *n=cJSON_CreateObject();cJSON_AddNumberToObject(n,"body_id",v->id);cJSON_AddBoolToObject(n,"static",v->is_static);cJSON_AddItemToObject(n,"position_m",vec(v->position_m));cJSON_AddItemToObject(n,"velocity_mps",vec(v->velocity_mps));cJSON_AddItemToObject(n,"angular_radps",vec(v->angular_velocity_radps));cJSON_AddItemToArray(b,n);}
    cJSON *contacts=cJSON_CreateArray();cJSON_AddItemToObject(o,"contacts",contacts);size_t limit=c->snapshot->contact_count<16?c->snapshot->contact_count:16;
    for(size_t i=0;i<limit;++i){const BallSessionContact *v=&c->snapshot->contacts[i];cJSON *n=cJSON_CreateObject();cJSON_AddNumberToObject(n,"body_a",v->body_a_id);cJSON_AddNumberToObject(n,"body_b",v->body_b_id);cJSON_AddItemToObject(n,"point_m",vec(v->point_m));cJSON_AddItemToObject(n,"normal",vec(v->normal_from_a_to_b));cJSON_AddNumberToObject(n,"penetration_m",v->penetration_m);cJSON_AddItemToArray(contacts,n);}
    cJSON_AddBoolToObject(o,"contacts_truncated",limit<c->snapshot->contact_count);ball_control_u64(o,"contact_age_ticks",c->snapshot->tick>=c->snapshot->contact_sample_tick?c->snapshot->tick-c->snapshot->contact_sample_tick:0);
    ball_control_u64(o,"contact_sample_tick",c->snapshot->contact_sample_tick);cJSON_AddNumberToObject(o,"contact_count",c->snapshot->contact_count);cJSON_AddNumberToObject(o,"max_penetration_m",c->snapshot->maximum_penetration_m);cJSON_AddBoolToObject(o,"sleeping",c->snapshot->sleeping);return o;
}
static bool vector(const cJSON *a,double *out,size_t n) {
    if(!cJSON_IsArray(a)||(size_t)cJSON_GetArraySize(a)!=n)return false;
    for(size_t i=0;i<n;++i){const cJSON *v=cJSON_GetArrayItem(a,(int)i);if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble))return false;out[i]=v->valuedouble;}
    return true;
}
static BallSessionError edit(BallControl *c,const cJSON *args,uint64_t rev) {
    if(!cJSON_IsObject(args)||!args->child)return BALL_SESSION_INVALID_ARGUMENT;
    BallCollisionExperiment e;BallSessionError error=ball_collision_session_experiment(c->session,&e);if(error)return error;
    BallRigidBody3D *b=&e.bodies[0].initial;
    for(const cJSON *v=args->child;v;v=v->next) {
        double x[4];
        if(!strcmp(v->string,"title")){if(!cJSON_IsString(v)||!v->valuestring[0]||strlen(v->valuestring)>=sizeof(e.title))return BALL_SESSION_INVALID_ARGUMENT;snprintf(e.title,sizeof(e.title),"%s",v->valuestring);}
        else if(!strcmp(v->string,"position")||!strcmp(v->string,"velocity")||!strcmp(v->string,"angular_velocity")) {
            if(!vector(v,x,3))return BALL_SESSION_INVALID_ARGUMENT;
            bool pos=!strcmp(v->string,"position"),vel=!strcmp(v->string,"velocity");
            if(!pos&&(fabs(x[0])>10||fabs(x[1])>10||fabs(x[2])>10))return BALL_SESSION_INVALID_ARGUMENT;
            BallCollisionVec3 value={x[0],x[1],x[2]};if(pos)b->position_m=value;else if(vel)b->velocity_mps=value;else b->angular_velocity_radps=value;
        }else if(!strcmp(v->string,"orientation")){if(!vector(v,x,4)||fabs(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]+x[3]*x[3]-1)>1e-12)return BALL_SESSION_INVALID_ARGUMENT;b->orientation=(BallCollisionQuat3D){x[0],x[1],x[2],x[3]};}
        else if(!strcmp(v->string,"friction")||!strcmp(v->string,"restitution")){bool f=!strcmp(v->string,"friction");if(!cJSON_IsNumber(v)||v->valuedouble<0||v->valuedouble>(f?2:1))return BALL_SESSION_INVALID_ARGUMENT;if(f)b->material.friction=v->valuedouble;else b->material.restitution=v->valuedouble;}
        else return BALL_SESSION_INVALID_ARGUMENT;
    }
    return ball_collision_session_edit(c->session,rev,&e);
}
static cJSON *execute(BallControl *c,const char *op,const cJSON *args,uint64_t rev) {
    static const char *const empty[]={NULL};static const char *const playing[]={"running"},*const tickkeys[]={"ticks"},*const seedkeys[]={"seed"};
    (void)rev;BallSessionError e=BALL_SESSION_OK;uint64_t value=0;
    if(!strcmp(op,"job_cancel"))return ball_control_jobs_cancel(c,args);
    if(ball_control_active_job(c))return ball_control_error("job_busy");
    if(c->modal)return ball_control_error("modal_busy");
    if(!strcmp(op,"set_running")) {const cJSON *v=cJSON_GetObjectItemCaseSensitive(args,"running");if(!ball_control_keys(args,playing,1)||!cJSON_IsBool(v))return ball_control_error("invalid_arguments");e=ball_collision_session_set_paused(c->session,!cJSON_IsTrue(v));}
    else {
        if(!c->status.paused)return ball_control_error("requires_pause");
        if(!strcmp(op,"job_start"))return ball_control_jobs_start(c,args);
        if(!strcmp(op,"step")){if(!ball_control_keys(args,tickkeys,1)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"ticks"),&value)||value<1||value>32||c->snapshot->tick>BALL_CHECKPOINT_MAX_TICKS-value)return ball_control_error("tick_limit");for(uint64_t i=0;i<value&&!e;++i)e=ball_collision_session_step(c->session);}
        else if(!strcmp(op,"replay")){if(!ball_control_keys(args,empty,0))return ball_control_error("invalid_arguments");e=ball_collision_session_reset(c->session,c->snapshot->seed);}
        else if(!strcmp(op,"reset")){if(!ball_control_keys(args,seedkeys,1)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"seed"),&value))return ball_control_error("invalid_arguments");e=ball_collision_session_reset(c->session,value);}
        else if(!strcmp(op,"edit"))e=edit(c,args,c->snapshot->revision);
        else return ball_control_error("unknown_operation");
    }
    return e?ball_control_error(ball_collision_session_error_name(e)):ball_control_state(c);
}
char *ball_control_exchange(BallControl *c,const char *request) {
    if(!c||!request||!ball_control_refresh(c))return ball_control_encode(ball_control_error("owner_unavailable"));
    if(strlen(request)>=BALL_CONTROL_REQUEST_BYTES||strstr(request,"\\u0000")||!ball_control_json_depth(request))return ball_control_encode(ball_control_error("request_limit_or_null"));
    cJSON *q=cJSON_ParseWithOpts(request,NULL,true);
    if(!q||!ball_control_valid_json(q,0)){cJSON_Delete(q);return ball_control_encode(ball_control_error("invalid_json"));}
    const char *op=ball_control_text(q,"op");const cJSON *args=cJSON_GetObjectItemCaseSensitive(q,"args");cJSON *reply=NULL;
    static const char *const readkeys[]={"op","args"};
    if(op&&(!strcmp(op,"session")||!strcmp(op,"capabilities")||!strcmp(op,"descriptors")||!strcmp(op,"summary")||!strcmp(op,"receipt")||!strcmp(op,"job_status")||!strcmp(op,"jobs")||!strcmp(op,"job_verify"))) {
        if(!ball_control_keys(q,readkeys,2)||!cJSON_IsObject(args))reply=ball_control_error("invalid_arguments");
        else if(!strcmp(op,"receipt")) {
            static const char *const keys[]={"instance_id","request_id"};const char *instance=ball_control_text(args,"instance_id"),*id=ball_control_text(args,"request_id");
            if(!ball_control_keys(args,keys,2)||!instance||strcmp(instance,c->instance)||!ball_control_id(id))reply=ball_control_error("wrong_instance_or_request");
            else {for(size_t i=0;i<c->receipt_count;++i)if(!strcmp(c->receipts[i].id,id)){char *copy=malloc(strlen(c->receipts[i].reply)+1);if(copy)strcpy(copy,c->receipts[i].reply);cJSON_Delete(q);return copy;}reply=ball_control_error("receipt_unknown");}
        }else if(!strcmp(op,"job_status")||!strcmp(op,"jobs"))reply=ball_control_jobs_read(c,op,args);
        else if(!strcmp(op,"job_verify"))reply=ball_control_job_verify(c,args);
        else if(args->child)reply=ball_control_error("invalid_arguments");
        else if(!strcmp(op,"session"))reply=ball_control_state(c);else if(!strcmp(op,"capabilities"))reply=capabilities(c);else if(!strcmp(op,"descriptors"))reply=descriptors(c);else reply=summary(c);
    }else {
        static const char *const keys[]={"op","args","request_id","instance_id","session_id","experiment_id","expected_revision"};
        const char *id=ball_control_text(q,"request_id");uint64_t rev=0,experiment=0;const char *instance=ball_control_text(q,"instance_id"),*session=ball_control_text(q,"session_id");
        if(!op||!ball_control_keys(q,keys,7)||!cJSON_IsObject(args)||!ball_control_id(id)||!instance||!session||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(q,"expected_revision"),&rev)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(q,"experiment_id"),&experiment))reply=ball_control_error("invalid_envelope");
        else {
            char *canonical=cJSON_PrintBuffered(q,256,false);if(!canonical){cJSON_Delete(q);return NULL;}
            for(size_t i=0;i<c->receipt_count;++i)if(!strcmp(c->receipts[i].id,id)) {
                bool same=!strcmp(c->receipts[i].request,canonical);free(canonical);cJSON_Delete(q);
                if(!same)return ball_control_encode(ball_control_error("request_conflict"));
                char *copy=malloc(strlen(c->receipts[i].reply)+1);if(copy)strcpy(copy,c->receipts[i].reply);return copy;
            }
            if(c->receipt_count==BALL_CONTROL_RECEIPTS){free(canonical);reply=ball_control_error("receipt_capacity");}
            else {
                BallControlReceipt *r=&c->receipts[c->receipt_count++];snprintf(r->id,sizeof(r->id),"%s",id);r->request=canonical;
                /* Storage is reserved before any effect; all mutation results
                 * are bounded owner summaries, never arbitrary output arrays. */
                if(!c->writable)reply=ball_control_error("read_only");
                else if(strcmp(instance,c->instance)||strcmp(session,"1")||(!strcmp(op,"job_cancel")?false:experiment!=c->experiment))reply=ball_control_error("wrong_target");
                else if(strcmp(op,"job_cancel")&&rev!=c->revision)reply=ball_control_error("stale_revision");
                else reply=execute(c,op,args,rev);
                if(!reply||!cJSON_AddStringToObject(reply,"request_id",id)){cJSON_Delete(reply);reply=NULL;}
                char *encoded=ball_control_encode(reply);
                if(encoded&&strlen(encoded)<sizeof(r->reply))snprintf(r->reply,sizeof(r->reply),"%s",encoded);
                else {
                    /* Reservation predates effects. Retain an allocation-free,
                     * replayable uncertainty receipt with accepted owner progress. */
                    snprintf(r->reply,sizeof(r->reply),
                        "{\"ok\":false,\"error\":\"reply_allocation_failure; effect may have occurred; reconcile required\",\"request_id\":\"%s\",\"instance_id\":\"%s\",\"tick\":\"%llu\",\"revision\":\"%llu\"}",
                        id,c->instance,(unsigned long long)c->snapshot->tick,(unsigned long long)c->revision);
                }
                free(encoded);cJSON_Delete(q);
                char *copy=malloc(strlen(r->reply)+1);if(copy)strcpy(copy,r->reply);return copy;
            }
        }
    }
    cJSON_Delete(q);return ball_control_encode(reply);
}
