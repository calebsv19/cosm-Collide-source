#include "control/collision_control_internal.h"
#include "physics/collision3d/collision_representation_digest_3d.h"
#include "core_headless_job.h"
#include "core_io.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#ifndef __VERSION__
#define __VERSION__ "fisiCs; exact compiler SHA-256 bound by engine_sha256"
#endif
#ifndef BALL_CONTROL_SUPPORT_SHA256
#define BALL_CONTROL_SUPPORT_SHA256 "unqualified"
#endif
static const char *const names[]={"input.json","baseline.json","run_config.json","job.json","samples.json","result.json","checkpoint.json","report.json"};
static const char *const types[]={"collision_experiment","collision_baseline_checkpoint","collision_run_config","headless_job_envelope","collision_samples","collision_result","collision_checkpoint","headless_job_report"};
static bool private_job(BallControl *c,BallControlJob *j) {
    char directory[512],resolved[512];struct stat st;
    return snprintf(directory,sizeof(directory),"%s/%s",c->job_root,j->directory)<(int)sizeof(directory)&&!lstat(directory,&st)&&S_ISDIR(st.st_mode)&&st.st_uid==getuid()&&!(st.st_mode&077)&&realpath(directory,resolved)&&!strcmp(directory,resolved);
}
static bool path(BallControl *c,BallControlJob *j,const char *name,char p[512]) {return private_job(c,j)&&snprintf(p,512,"%s/%s/%s",c->job_root,j->directory,name)<512;}
static bool regular(const char *p,uint64_t *size) {struct stat st;if(lstat(p,&st)||!S_ISREG(st.st_mode)||st.st_uid!=getuid()||st.st_size<0||st.st_size>BALL_DOCUMENT_LIMIT)return false;*size=(uint64_t)st.st_size;return true;}
static bool binary_hash(char sha[65]) {
    char name[4096],resolved[4096];
#ifdef __APPLE__
    uint32_t size=sizeof(name);if(_NSGetExecutablePath(name,&size))return false;
#else
    ssize_t n=readlink("/proc/self/exe",name,sizeof(name)-1);if(n<=0)return false;name[n]='\0';
#endif
    return realpath(name,resolved)&&ball_collision_representation_sha256_file_3d(resolved,sha);
}
static bool capacity(BallControl *c) {
    DIR *dir=opendir(c->job_root);if(!dir)return false;struct dirent *e;uint64_t size=0;size_t count=0;bool ok=true;
    while((e=readdir(dir))){if(!strcmp(e->d_name,".")||!strcmp(e->d_name,".."))continue;if(++count>128){ok=false;break;}
        char p[512];struct stat st;if(snprintf(p,sizeof(p),"%s/%s",c->job_root,e->d_name)>=(int)sizeof(p)||lstat(p,&st)||!S_ISDIR(st.st_mode)||st.st_uid!=getuid()||(st.st_mode&077)){ok=false;break;}
        DIR *sub=opendir(p);if(!sub){ok=false;break;}struct dirent *f;size_t files=0;
        while((f=readdir(sub))){if(!strcmp(f->d_name,".")||!strcmp(f->d_name,".."))continue;char q[768];if(++files>16||snprintf(q,sizeof(q),"%s/%s",p,f->d_name)>=(int)sizeof(q)||lstat(q,&st)||!S_ISREG(st.st_mode)||st.st_size<0){ok=false;break;}if((uint64_t)st.st_size>BALL_CONTROL_ROOT_OUTPUT_MAX-size){ok=false;break;}size+=(uint64_t)st.st_size;}
        closedir(sub);if(!ok)break;
    }
    closedir(dir);return ok&&count<128&&size<=BALL_CONTROL_ROOT_OUTPUT_MAX-BALL_CONTROL_JOB_OUTPUT_MAX-32768;
}
static cJSON *read_json(const char *p) {uint64_t size;if(!regular(p,&size)||!size)return NULL;FILE *f=fopen(p,"rb");if(!f)return NULL;char *text=malloc((size_t)size+1);if(!text){fclose(f);return NULL;}bool ok=fread(text,1,(size_t)size,f)==size;fclose(f);text[size]='\0';cJSON *o=ok&&ball_control_json_depth(text)?cJSON_ParseWithOpts(text,NULL,true):NULL;free(text);if(o&&!ball_control_valid_json(o,0)){cJSON_Delete(o);o=NULL;}return o;}
static bool write_json(const char *p,cJSON *o) {
    char *text=cJSON_PrintBuffered(o,256,false);cJSON_Delete(o);if(!text)return false;size_t size=strlen(text);if(size>BALL_DOCUMENT_LIMIT||((strstr(p,"/report.json")||strstr(p,"/manifest.json"))&&size>16384)){free(text);return false;}
    bool ok=core_io_write_all_atomic(p,text,size).code==CORE_OK;free(text);return ok;
}
static void timestamp(char t[48]) {time_t now=time(NULL);struct tm tm;gmtime_r(&now,&tm);strftime(t,48,"%Y-%m-%dT%H:%M:%SZ",&tm);}
static cJSON *payload(const CoreHeadlessJobPayloadRef *r) {cJSON *o=cJSON_CreateObject();cJSON_AddStringToObject(o,"schema_family",r->schema_family);cJSON_AddStringToObject(o,"schema_variant",r->schema_variant);cJSON_AddStringToObject(o,"path",r->path);return o;}
static cJSON *envelope(BallControl *c,BallControlJob *j) {
    CoreHeadlessJobEnvelope e;core_headless_job_envelope_init(&e);snprintf(e.job_id,sizeof(e.job_id),"%s",j->directory);strcpy(e.program,"ball_bounce_sim");strcpy(e.tool.name,"ball_collision_control");strcpy(e.tool.version,"0.1.0");
#ifdef __APPLE__
    strcpy(e.tool.target_os,"macos");
#else
    strcpy(e.tool.target_os,"linux");
#endif
#if defined(__aarch64__) || defined(__arm64__)
    strcpy(e.tool.target_arch,"arm64");
#else
    strcpy(e.tool.target_arch,"x86_64");
#endif
    strcpy(e.scene_payload.schema_family,"ball_collision");strcpy(e.scene_payload.schema_variant,"experiment_v1");strcpy(e.scene_payload.path,"input.json");strcpy(e.run_config.schema_family,"ball_collision");strcpy(e.run_config.schema_variant,"run_config_v1");strcpy(e.run_config.path,"run_config.json");
    snprintf(e.outputs.root,sizeof(e.outputs.root),"%s/%s",c->job_root,j->directory);strcpy(e.outputs.report_path,"report.json");strcpy(e.outputs.logs_dir,".");strcpy(e.outputs.artifacts_dir,".");strcpy(e.metadata.created_by,"native_owner");timestamp(e.metadata.created_at);
    if(!core_headless_job_envelope_validate(&e))return NULL;
    cJSON *o=cJSON_CreateObject(),*tool=cJSON_CreateObject(),*outputs=cJSON_CreateObject(),*metadata=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"schema_family",e.schema_family);cJSON_AddStringToObject(o,"schema_variant",e.schema_variant);cJSON_AddStringToObject(o,"job_id",e.job_id);cJSON_AddStringToObject(o,"program",e.program);
    cJSON_AddItemToObject(o,"tool",tool);cJSON_AddStringToObject(tool,"name",e.tool.name);cJSON_AddStringToObject(tool,"version",e.tool.version);cJSON_AddStringToObject(tool,"target_os",e.tool.target_os);cJSON_AddStringToObject(tool,"target_arch",e.tool.target_arch);
    cJSON_AddItemToObject(o,"scene_payload",payload(&e.scene_payload));cJSON_AddItemToObject(o,"run_config",payload(&e.run_config));cJSON_AddItemToObject(o,"outputs",outputs);cJSON_AddStringToObject(outputs,"root",e.outputs.root);cJSON_AddStringToObject(outputs,"report_path",e.outputs.report_path);cJSON_AddStringToObject(outputs,"logs_dir",e.outputs.logs_dir);cJSON_AddStringToObject(outputs,"artifacts_dir",e.outputs.artifacts_dir);
    cJSON_AddItemToObject(o,"metadata",metadata);cJSON_AddStringToObject(metadata,"created_by",e.metadata.created_by);cJSON_AddStringToObject(metadata,"created_at",e.metadata.created_at);return o;
}
static bool report(BallControl *c,BallControlJob *j) {
    CoreHeadlessJobReport r;core_headless_job_report_init(&r);snprintf(r.job_id,sizeof(r.job_id),"%s",j->directory);strcpy(r.program,"ball_bounce_sim");snprintf(r.state,sizeof(r.state),"%s",j->active?"running":(!strcmp(j->reason,"completed")&&j->outputs_valid?"completed":"failed"));strcpy(r.stage,j->active?"simulation":"terminal");snprintf(r.created_at,sizeof(r.created_at),"%s",j->created_at);timestamp(r.updated_at);strcpy(r.started_at,r.created_at);if(!j->active)strcpy(r.finished_at,r.updated_at);
    CoreHeadlessJobArtifact artifacts[3];for(size_t i=0;i<3;++i){core_headless_job_artifact_init(&artifacts[i]);snprintf(artifacts[i].type,sizeof(artifacts[i].type),"%s",types[4+i]);snprintf(artifacts[i].path,sizeof(artifacts[i].path),"%s",names[4+i]);}if(j->outputs_valid){r.artifacts=artifacts;r.artifact_count=3;}
    if(!core_headless_job_report_validate(&r))return false;cJSON *o=cJSON_CreateObject(),*a=cJSON_CreateArray();
    cJSON_AddStringToObject(o,"schema_family",r.schema_family);cJSON_AddStringToObject(o,"schema_variant",r.schema_variant);cJSON_AddStringToObject(o,"job_id",r.job_id);cJSON_AddStringToObject(o,"program",r.program);cJSON_AddStringToObject(o,"state",r.state);cJSON_AddStringToObject(o,"stage",r.stage);cJSON_AddStringToObject(o,"created_at",r.created_at);cJSON_AddStringToObject(o,"started_at",r.started_at);cJSON_AddStringToObject(o,"updated_at",r.updated_at);cJSON_AddStringToObject(o,"finished_at",r.finished_at);cJSON_AddItemToObject(o,"artifacts",a);
    for(size_t i=0;i<r.artifact_count;++i){cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"type",artifacts[i].type);cJSON_AddStringToObject(v,"path",artifacts[i].path);cJSON_AddItemToArray(a,v);}
    cJSON *detail=ball_control_job_state(j);cJSON_AddStringToObject(detail,"owner_fault",ball_collision_session_error_name(c->status.fault));ball_control_u64(detail,"attempted_tick",c->status.attempted_tick);cJSON_AddNumberToObject(detail,"failed_pass",c->status.failed_pass_id);cJSON_AddItemToObject(o,"ball_collision",detail);char p[512];if(!path(c,j,"report.json",p)){cJSON_Delete(o);return false;}return write_json(p,o);
}
bool ball_control_job_prepare(BallControl *c,BallControlJob *j) {
    char directory[512],p[512];if(!capacity(c)||snprintf(directory,sizeof(directory),"%s/%s",c->job_root,j->directory)>=(int)sizeof(directory)||mkdir(directory,0700))return false;
    timestamp(j->created_at);if(!binary_hash(j->binary))return false;snprintf(j->baseline_digest,sizeof(j->baseline_digest),"%016" PRIx64,c->snapshot->state_digest);
    BallCollisionExperiment e;if(ball_collision_session_experiment(c->session,&e)||!path(c,j,"input.json",p)||ball_collision_experiment_write(p,&e)||!path(c,j,"baseline.json",p)||ball_collision_session_save_checkpoint(c->session,p)||ball_collision_checkpoint_validate_current(c->session,p))return false;
    cJSON *config=ball_control_job_state(j);cJSON_AddStringToObject(config,"schema","ball_collision_run_config_v1");cJSON_AddStringToObject(config,"instance_id",c->instance);cJSON_AddStringToObject(config,"baseline_state_digest",j->baseline_digest);cJSON_AddStringToObject(config,"support_sha256",BALL_CONTROL_SUPPORT_SHA256);cJSON_AddStringToObject(config,"compiler",__VERSION__);cJSON_AddStringToObject(config,"solver_policy",BALL_EXPERIMENT_SOLVER);cJSON_AddNumberToObject(config,"fixed_dt_s",BALL_SESSION_FIXED_DT);
    if(!path(c,j,"run_config.json",p)){cJSON_Delete(config);return false;}
    if(!write_json(p,config)||!path(c,j,"job.json",p)||!write_json(p,envelope(c,j))||!report(c,j))return false;
    for(size_t i=0;i<4;++i){uint64_t n;if(!path(c,j,names[i],p)||!regular(p,&n))return false;j->bytes+=n;}
    return j->bytes<=j->output_limit;
}
static bool semantic(BallControl *c,BallControlJob *j) {
    char p[512];BallCollisionExperiment input;char sha[65];BallCollisionSession *baseline=NULL,*endpoint=NULL;BallSessionSnapshot *snapshot=calloc(1,sizeof(*snapshot));bool ok=false;if(!snapshot)return false;
    if(!path(c,j,"input.json",p)||ball_collision_experiment_read(p,&input)||ball_collision_experiment_identity(&input,sha)||strcmp(sha,j->input)||!path(c,j,"baseline.json",p)||ball_collision_document_load(c->resource_root,p,&baseline)||ball_collision_session_readback(baseline,snapshot)||snapshot->tick!=j->baseline||strcmp(snapshot->input_sha256,j->input))goto done;
    char digest[17];snprintf(digest,sizeof(digest),"%016" PRIx64,snapshot->state_digest);if(strcmp(digest,j->baseline_digest))goto done;
    if(!path(c,j,"checkpoint.json",p)||ball_collision_document_load(c->resource_root,p,&endpoint)||ball_collision_session_readback(endpoint,snapshot)||snapshot->tick!=j->baseline+j->completed||strcmp(snapshot->input_sha256,j->input)||strcmp(snapshot->engine_sha256,j->engine))goto done;
    snprintf(digest,sizeof(digest),"%016" PRIx64,snapshot->state_digest);if(strcmp(digest,j->digest)||!path(c,j,"result.json",p)||ball_collision_result_validate_current(endpoint,p))goto done;
    ok=true;
done:ball_collision_session_destroy(baseline);ball_collision_session_destroy(endpoint);free(snapshot);return ok;
}
bool ball_control_job_finish(BallControl *c,BallControlJob *j) {
    if(!ball_control_refresh(c))return false;j->end=core_time_now_ns();snprintf(j->digest,sizeof(j->digest),"%016" PRIx64,c->snapshot->state_digest);char p[512];if(!private_job(c,j))return false;
    if(!strcmp(j->reason,"output_admission_failed"))return report(c,j);
    /* A missing sample cannot be repaired by successfully writing the endpoint. */
    bool valid=strcmp(j->reason,"output_validation_failed")!=0;
    cJSON *samples=cJSON_CreateObject();cJSON_AddStringToObject(samples,"schema","ball_collision_samples_v1");cJSON_AddStringToObject(samples,"input_sha256",j->input);cJSON_AddItemToObject(samples,"samples",cJSON_Duplicate(j->samples,true));
    BallCollisionSession *published=c->session,*reconstructed=NULL;
    if(c->status.faulted) {
        if(!path(c,j,"baseline.json",p)||ball_collision_document_load(c->resource_root,p,&reconstructed))valid=false;
        for(uint64_t i=0;valid&&i<j->completed;++i)if(ball_collision_session_step(reconstructed))valid=false;
        if(valid)published=reconstructed;
    }
    if(!path(c,j,"samples.json",p)){cJSON_Delete(samples);ball_collision_session_destroy(reconstructed);return false;}
    if(!write_json(p,samples)||!path(c,j,"result.json",p)||ball_collision_session_write_result(published,p)||!path(c,j,"checkpoint.json",p)||ball_collision_session_save_checkpoint(published,p)||ball_collision_checkpoint_validate_current(published,p))valid=false;
    if(valid&&(!path(c,j,"result.json",p)||ball_collision_result_validate_current(published,p)))valid=false;
    ball_collision_session_destroy(reconstructed);
    j->bytes=0;for(size_t i=0;i<7;++i){uint64_t n;if(!path(c,j,names[i],p)||!regular(p,&n)){valid=false;continue;}j->bytes+=n;}if(j->bytes>j->output_limit)valid=false;
    /* Existing owner validates exact serialization; explicit retained-bundle
     * verification additionally reconstructs both checkpoints on demand. */j->outputs_valid=valid;if(!valid&&strcmp(j->reason,"output_admission_failed"))snprintf(j->reason,sizeof(j->reason),"output_validation_failed");
    if(!report(c,j))return false;
    cJSON *manifest=cJSON_CreateObject(),*a=cJSON_CreateArray();cJSON_AddStringToObject(manifest,"schema","ball_collision_bundle_manifest_v1");cJSON_AddStringToObject(manifest,"job_id",j->directory);cJSON_AddStringToObject(manifest,"input_sha256",j->input);cJSON_AddStringToObject(manifest,"engine_sha256",j->engine);cJSON_AddStringToObject(manifest,"binary_sha256",j->binary);cJSON_AddStringToObject(manifest,"support_sha256",BALL_CONTROL_SUPPORT_SHA256);cJSON_AddStringToObject(manifest,"baseline_state_digest",j->baseline_digest);cJSON_AddStringToObject(manifest,"endpoint_state_digest",j->digest);ball_control_u64(manifest,"baseline_tick",j->baseline);ball_control_u64(manifest,"completed_ticks",j->completed);ball_control_u64(manifest,"endpoint_tick",j->baseline+j->completed);cJSON_AddItemToObject(manifest,"artifacts",a);
    for(size_t i=0;i<8;++i){uint64_t n;char sha[65];if(!path(c,j,names[i],p)||!regular(p,&n)||!ball_collision_representation_sha256_file_3d(p,sha)){valid=false;continue;}cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"type",types[i]);cJSON_AddStringToObject(v,"path",names[i]);ball_control_u64(v,"size_bytes",n);cJSON_AddStringToObject(v,"sha256",sha);cJSON_AddItemToArray(a,v);}
    if(!valid&&j->outputs_valid) {
        j->outputs_valid=false;snprintf(j->reason,sizeof(j->reason),"output_validation_failed");report(c,j);
        /* A failed registration is retained as non-success; verification refuses
         * a missing artifact or inconsistent report hash. */
    }
    cJSON_AddBoolToObject(manifest,"required_outputs_valid",j->outputs_valid);bool written=false;if(path(c,j,"manifest.json",p))written=write_json(p,manifest);else cJSON_Delete(manifest);return written&&(valid||!j->outputs_valid);
}
static bool bundle_name(const char *s) {if(!s||strlen(s)<34||strlen(s)>65||s[32]!='_'||!ball_control_id(s+33)||strlen(s+33)>32)return false;for(size_t i=0;i<32;++i)if(!((s[i]>='0'&&s[i]<='9')||(s[i]>='a'&&s[i]<='f')))return false;return true;}
cJSON *ball_control_job_verify(BallControl *c,const cJSON *args) {
    static const char *const keys[]={"bundle"};const char *bundle=ball_control_text(args,"bundle");if(!ball_control_keys(args,keys,1)||!bundle_name(bundle)||!c->job_root[0])return ball_control_error("invalid_bundle");
    for(size_t i=0;i<c->job_count;++i)if(c->jobs[i].active&&!strcmp(c->jobs[i].directory,bundle))return ball_control_error("job_in_progress");
    BallControlJob j={0};snprintf(j.directory,sizeof(j.directory),"%s",bundle);if(!private_job(c,&j))return ball_control_error("invalid_bundle_directory");char p[512];path(c,&j,"manifest.json",p);cJSON *m=read_json(p);
    if(!m){path(c,&j,"report.json",p);cJSON *r=read_json(p);const char *state=ball_control_text(r,"state");bool lost=state&&!strcmp(state,"running");cJSON_Delete(r);return ball_control_error(lost?"owner_loss_unknown_completion":"missing_or_invalid_manifest");}
    bool ok=true;const char *schema=ball_control_text(m,"schema"),*job=ball_control_text(m,"job_id"),*input=ball_control_text(m,"input_sha256"),*engine=ball_control_text(m,"engine_sha256"),*binary=ball_control_text(m,"binary_sha256"),*support=ball_control_text(m,"support_sha256"),*bd=ball_control_text(m,"baseline_state_digest"),*ed=ball_control_text(m,"endpoint_state_digest");
    if(!schema||strcmp(schema,"ball_collision_bundle_manifest_v1")||!job||strcmp(job,bundle)||!input||strlen(input)!=64||!engine||strcmp(engine,ball_collision_session_engine_identity())||!binary||strlen(binary)!=64||!support||strcmp(support,BALL_CONTROL_SUPPORT_SHA256)||!bd||strlen(bd)!=16||!ed||strlen(ed)!=16)ok=false;
    if(ok){snprintf(j.input,sizeof(j.input),"%s",input);snprintf(j.engine,sizeof(j.engine),"%s",engine);snprintf(j.binary,sizeof(j.binary),"%s",binary);snprintf(j.baseline_digest,sizeof(j.baseline_digest),"%s",bd);snprintf(j.digest,sizeof(j.digest),"%s",ed);char actual[65];if(!binary_hash(actual)||strcmp(actual,binary))ok=false;}
    uint64_t endpoint;if(!ball_control_uint(cJSON_GetObjectItemCaseSensitive(m,"baseline_tick"),&j.baseline)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(m,"completed_ticks"),&j.completed)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(m,"endpoint_tick"),&endpoint)||j.baseline>BALL_CHECKPOINT_MAX_TICKS||j.completed>BALL_CHECKPOINT_MAX_TICKS-j.baseline||endpoint!=j.baseline+j.completed)ok=false;
    cJSON *artifacts=cJSON_GetObjectItemCaseSensitive(m,"artifacts");if(!cJSON_IsArray(artifacts)||cJSON_GetArraySize(artifacts)!=8)ok=false;
    uint64_t total=0;
    for(size_t i=0;ok&&i<8;++i){const cJSON *v=cJSON_GetArrayItem(artifacts,(int)i);const char *name=ball_control_text(v,"path"),*type=ball_control_text(v,"type"),*sha=ball_control_text(v,"sha256");uint64_t n,actual;char digest[65];if(!name||strcmp(name,names[i])||!type||strcmp(type,types[i])||!sha||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(v,"size_bytes"),&n)||!path(c,&j,name,p)||!regular(p,&actual)||n!=actual||!ball_collision_representation_sha256_file_3d(p,digest)||strcmp(sha,digest))ok=false;else if(i<7)total+=n;}
    if(ok&&!semantic(c,&j))ok=false;
    path(c,&j,"report.json",p);cJSON *r=read_json(p);const char *state=ball_control_text(r,"state"),*rid=ball_control_text(r,"job_id");cJSON *detail=cJSON_GetObjectItemCaseSensitive(r,"ball_collision");const char *reason=ball_control_text(detail,"reason");uint64_t completed,requested,baseline,report_endpoint;
    if(!r||!rid||strcmp(rid,bundle)||!state||!reason||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"completed_ticks"),&completed)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"requested_ticks"),&requested)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"baseline_tick"),&baseline)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"endpoint_tick"),&report_endpoint)||completed!=j.completed||baseline!=j.baseline||report_endpoint!=endpoint||!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(m,"required_outputs_valid"))||!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(detail,"outputs_valid")))ok=false;
    if(state&&!strcmp(state,"completed")&&(!reason||strcmp(reason,"completed")||requested!=completed))ok=false;
    path(c,&j,"run_config.json",p);cJSON *config=read_json(p);path(c,&j,"job.json",p);cJSON *job_record=read_json(p);path(c,&j,"samples.json",p);cJSON *sample_record=read_json(p);
    if(ok&&!ball_control_artifact_records(c,&j,m,r,config,job_record,sample_record,total))ok=false;
    cJSON_Delete(config);cJSON_Delete(job_record);cJSON_Delete(sample_record);
    cJSON *reply=ok?cJSON_Duplicate(detail,true):ball_control_error("artifact_validation_failed");cJSON_Delete(r);cJSON_Delete(m);return reply;
}
