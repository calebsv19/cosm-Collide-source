#include "control/collision_control_internal.h"
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

bool ball_control_jobs_init(BallControl *c) {
    c->job_root_fd=-1;
    if(!core_jobs_init(&c->queue,c->queue_slot,1))return false;
    const char *root=getenv("BALL_BOUNCE_SIM_JOB_ROOT");
    if(!root||!root[0])return true;
    struct stat st;char resolved[256];
    if(strlen(root)>150||root[0]!='/'||!realpath(root,resolved)||strcmp(root,resolved)||lstat(root,&st)||!S_ISDIR(st.st_mode)||st.st_uid!=getuid()||(st.st_mode&077))return false;
    int fd=open(root,O_RDONLY|O_DIRECTORY|O_NOFOLLOW|O_CLOEXEC);struct stat actual;
    if(fd<0)return false;
    if(fstat(fd,&actual)||actual.st_dev!=st.st_dev||actual.st_ino!=st.st_ino){close(fd);return false;}
    c->job_root_fd=fd;snprintf(c->job_root,sizeof(c->job_root),"%s",root);return true;
}
/* One writer holds the directory inode through admission and finalization.
 * Idle owners may inspect/resume independently. The kernel releases the lease
 * on hard owner loss; no sidecar can become a stale lock or consume root quota. */
static const char *acquire_root(BallControl *c) {
    struct stat opened,current;
    if(c->job_root_fd<0)return "job_root_unavailable";
    if(fstat(c->job_root_fd,&opened)||lstat(c->job_root,&current)||!S_ISDIR(current.st_mode)||current.st_uid!=getuid()||(current.st_mode&077)||opened.st_dev!=current.st_dev||opened.st_ino!=current.st_ino)return "job_root_changed";
    if(flock(c->job_root_fd,LOCK_EX|LOCK_NB))return errno==EWOULDBLOCK?"job_root_busy":"job_root_unavailable";
    c->job_root_locked=true;return NULL;
}
static void release_root(BallControl *c) {
    if(!c->job_root_locked)return;
    int result;do result=flock(c->job_root_fd,LOCK_UN);while(result&&errno==EINTR);
    if(result){close(c->job_root_fd);c->job_root_fd=-1;}
    c->job_root_locked=false;
}
cJSON *ball_control_job_state(const BallControlJob *j) {
    cJSON *o=cJSON_CreateObject();if(!cJSON_AddBoolToObject(o,"ok",true))goto failed;if(!cJSON_AddStringToObject(o,"job_id",j->id))goto failed;if(!cJSON_AddStringToObject(o,"cancel_token",j->token))goto failed;
    if(!cJSON_AddStringToObject(o,"state",j->active?"running":"terminal"))goto failed;if(!cJSON_AddStringToObject(o,"reason",j->reason))goto failed;if(!cJSON_AddBoolToObject(o,"outputs_valid",j->outputs_valid))goto failed;
    if(!ball_control_u64(o,"baseline_tick",j->baseline))goto failed;if(!ball_control_u64(o,"requested_ticks",j->requested))goto failed;if(!ball_control_u64(o,"completed_ticks",j->completed))goto failed;if(!ball_control_u64(o,"endpoint_tick",j->baseline+j->completed))goto failed;
    CoreTimeNs elapsed_end=j->active?core_time_now_ns():j->end;bool elapsed_valid=j->start&&elapsed_end>=j->start;
    if(!ball_control_u64(o,"wall_limit_ms",j->wall_ms))goto failed;if(!ball_control_u64(o,"elapsed_ms",elapsed_valid?(elapsed_end-j->start)/1000000:0))goto failed;if(!cJSON_AddBoolToObject(o,"elapsed_valid",elapsed_valid))goto failed;
    if(!ball_control_u64(o,"output_limit_bytes",j->output_limit))goto failed;if(!ball_control_u64(o,"output_bytes",j->bytes))goto failed;if(!ball_control_u64(o,"sample_limit",j->sample_limit))goto failed;if(!ball_control_u64(o,"sample_count",j->sample_count))goto failed;
    if(!cJSON_AddStringToObject(o,"input_sha256",j->input))goto failed;if(!cJSON_AddStringToObject(o,"engine_sha256",j->engine))goto failed;if(!cJSON_AddStringToObject(o,"binary_sha256",j->binary))goto failed;if(!cJSON_AddStringToObject(o,"bundle",j->directory))goto failed;return o;
failed:cJSON_Delete(o);return NULL;
}
static BallControlJob *lookup(BallControl *c,const char *id) {if(!id)return NULL;for(size_t i=0;i<c->job_count;++i)if(!strcmp(c->jobs[i].id,id))return &c->jobs[i];return NULL;}
cJSON *ball_control_jobs_read(BallControl *c,const char *op,const cJSON *args) {
    if(!strcmp(op,"jobs")){if(!cJSON_IsObject(args)||args->child)return ball_control_error("invalid_arguments");cJSON *o=cJSON_CreateObject(),*a=cJSON_CreateArray();cJSON_AddBoolToObject(o,"ok",true);cJSON_AddItemToObject(o,"jobs",a);for(size_t i=0;i<c->job_count;++i)cJSON_AddItemToArray(a,ball_control_job_state(&c->jobs[i]));return o;}
    static const char *const keys[]={"job_id"};if(!ball_control_keys(args,keys,1))return ball_control_error("invalid_arguments");
    BallControlJob *j=lookup(c,ball_control_text(args,"job_id"));return j?ball_control_job_state(j):ball_control_error("job_unknown");
}
cJSON *ball_control_jobs_cancel(BallControl *c,const cJSON *args) {
    static const char *const keys[]={"job_id","cancel_token"};const char *token=ball_control_text(args,"cancel_token");
    if(!ball_control_keys(args,keys,2)||!token)return ball_control_error("invalid_arguments");BallControlJob *j=lookup(c,ball_control_text(args,"job_id"));
    if(!j||strcmp(j->token,token))return ball_control_error("wrong_job_token");if(j->active)j->cancel=true;return ball_control_job_state(j);
}
cJSON *ball_control_jobs_start(BallControl *c,const cJSON *args) {
    static const char *const keys[]={"job_id","ticks","wall_ms","output_bytes","sample_limit"};
    const char *id=ball_control_text(args,"job_id");uint64_t ticks,wall,output,samples;
    if(!ball_control_keys(args,keys,5)||!ball_control_id(id)||strlen(id)>32||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"ticks"),&ticks)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"wall_ms"),&wall)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"output_bytes"),&output)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(args,"sample_limit"),&samples))return ball_control_error("invalid_arguments");
    if(!c->job_root[0])return ball_control_error("job_root_not_configured");if(c->job_count==BALL_CONTROL_JOB_COUNT)return ball_control_error("job_capacity");if(lookup(c,id))return ball_control_error("job_id_conflict");
    if(!ticks||ticks>BALL_CHECKPOINT_MAX_TICKS||c->snapshot->tick>BALL_CHECKPOINT_MAX_TICKS-ticks||!wall||wall>60000||output<524288||output>BALL_CONTROL_JOB_OUTPUT_MAX||!samples||samples>BALL_CONTROL_JOB_SAMPLES)return ball_control_error("job_budget_limit");
    if(c->status.faulted)return ball_control_error("faulted");
    const char *root_error=acquire_root(c);if(root_error)return ball_control_error(root_error);
    BallControlJob *j=&c->jobs[c->job_count++];snprintf(j->id,sizeof(j->id),"%s",id);snprintf(j->token,sizeof(j->token),"%.24s%08x",c->instance,(unsigned)c->job_count);
    snprintf(j->directory,sizeof(j->directory),"%s_%s",c->instance,id);snprintf(j->input,sizeof(j->input),"%s",c->snapshot->input_sha256);snprintf(j->engine,sizeof(j->engine),"%s",c->snapshot->engine_sha256);
    j->run_revision=ball_collision_session_run_revision(c->session);
    j->baseline=c->snapshot->tick;j->requested=ticks;j->wall_ms=wall;j->output_limit=output;j->sample_limit=samples;j->samples=cJSON_CreateArray();j->start=core_time_now_ns();j->deadline=core_time_add_ns(j->start,wall*1000000);j->active=true;if(!j->start){j->active=false;snprintf(j->reason,sizeof(j->reason),"clock_failed");release_root(c);return ball_control_job_state(j);}snprintf(j->reason,sizeof(j->reason),"running");
    if(!j->samples||!ball_control_job_prepare(c,j)){snprintf(j->reason,sizeof(j->reason),"output_admission_failed");j->active=false;ball_control_job_finish(c,j);release_root(c);}
    return ball_control_job_state(j);
}
static void finish(BallControl *c,BallControlJob *j,const char *reason) {j->active=false;snprintf(j->reason,sizeof(j->reason),"%s",reason);if(!ball_control_job_finish(c,j)){snprintf(j->reason,sizeof(j->reason),"output_validation_failed");j->outputs_valid=false;}release_root(c);}
static void quantum(void *context) {
    BallControl *c=context;BallControlJob *j=NULL;for(size_t i=0;i<c->job_count;++i)if(c->jobs[i].active){j=&c->jobs[i];break;}if(!j)return;
    if(j->cancel){finish(c,j,"cancelled");return;}CoreTimeNs now=core_time_now_ns();if(!now||now<j->start){finish(c,j,"clock_failed");return;}if(now>=j->deadline){finish(c,j,"deadline");return;}
    if(!ball_control_refresh(c)||c->snapshot->tick!=j->baseline+j->completed||strcmp(c->snapshot->input_sha256,j->input)){finish(c,j,"owner_changed");return;}
    BallSessionError e=ball_collision_session_step(c->session);ball_control_refresh(c);if(e){finish(c,j,"solver_fault");return;}++j->completed;
    uint64_t interval=(j->requested+j->sample_limit-1)/j->sample_limit;
    if(j->sample_count<j->sample_limit&&(j->completed%interval==0||j->completed==j->requested)){/* Publish a complete sample or stop at the already accepted tick. */
        cJSON *s=cJSON_CreateObject();char tick[32];
        snprintf(tick,sizeof(tick),"%llu",(unsigned long long)c->snapshot->tick);
        if(!s||!cJSON_AddStringToObject(s,"tick",tick)||
           !cJSON_AddNumberToObject(s,"time_s",c->snapshot->simulation_time_s)||
           !cJSON_AddNumberToObject(s,"maximum_penetration_m",c->snapshot->maximum_penetration_m)||
           !cJSON_AddBoolToObject(s,"finite_state",c->snapshot->finite_state)||
           !cJSON_AddItemToArray(j->samples,s)) {
            cJSON_Delete(s);finish(c,j,"output_validation_failed");return;
        }
        ++j->sample_count;}
    if(j->completed==j->requested)finish(c,j,"completed");
}
void ball_control_jobs_service(BallControl *c) {
    if(!c||!pthread_equal(c->thread,pthread_self())||!ball_control_active_job(c))return;
    if(!core_jobs_enqueue(&c->queue,quantum,c))return;core_jobs_run_n(&c->queue,1);
}
void ball_control_jobs_destroy(BallControl *c) {
    for(size_t i=0;i<c->job_count;++i){if(c->jobs[i].active)finish(c,&c->jobs[i],"owner_shutdown");cJSON_Delete(c->jobs[i].samples);}
    release_root(c);if(c->job_root_fd>=0)close(c->job_root_fd);c->job_root_fd=-1;
}

/* Local UI intent is admitted on the same owner thread; no transport envelope
 * or borrowed solver state crosses into the workbench. */
bool ball_control_cancel_active(void *context) {
    BallControl *c=context;if(!c||!pthread_equal(c->thread,pthread_self()))return false;
    for(size_t i=0;i<c->job_count;++i)if(c->jobs[i].active){c->jobs[i].cancel=true;return true;}return false;
}
void ball_control_job_message(const BallControl *c,char *out,size_t size) {
    if(!size)return;out[0]='\0';if(!c||!c->job_count)return;
    const BallControlJob *j=&c->jobs[c->job_count-1];
    if(j->run_revision!=ball_collision_session_run_revision(c->session))return;
    snprintf(out,size,"Collision job %s: %llu/%llu ticks; %s%s",j->id,(unsigned long long)j->completed,(unsigned long long)j->requested,j->active?(j->cancel?"cancellation requested":"running; Cancel job [C] stops after the current tick"):j->reason,j->active?"":(j->outputs_valid?"; outputs verified":"; outputs unavailable"));
}
