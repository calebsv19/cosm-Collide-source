#include "control/collision_control_internal.h"
#include "core_headless_job.h"
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>
static bool text(const cJSON *o,const char *key,const char *expected){const char *s=ball_control_text(o,key);return s&&!strcmp(s,expected);}
static bool copy(const cJSON *o,const char *key,char *out,size_t size){const char *s=ball_control_text(o,key);if(!s||!s[0]||strlen(s)>=size)return false;snprintf(out,size,"%s",s);return true;}
#define COPY(o,k,d) copy(o,k,d,sizeof(d))
static bool number(const cJSON *o,const char *key,uint64_t expected){uint64_t n;return ball_control_uint(cJSON_GetObjectItemCaseSensitive(o,key),&n)&&n==expected;}
bool ball_control_artifact_records(BallControl *c,BallControlJob *j,const cJSON *m,const cJSON *report,const cJSON *config,const cJSON *job,const cJSON *samples,uint64_t total) {
    const cJSON *detail=cJSON_GetObjectItemCaseSensitive(report,"ball_collision"),*rows=cJSON_GetObjectItemCaseSensitive(samples,"samples");uint64_t requested,sample_limit,sample_count,wall,output;
    if(!text(detail,"input_sha256",j->input)||!text(detail,"engine_sha256",j->engine)||!text(detail,"binary_sha256",j->binary)||!text(detail,"bundle",j->directory)||!text(detail,"state","terminal")||!number(detail,"output_bytes",total)||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"requested_ticks"),&requested)||!requested||requested>BALL_CHECKPOINT_MAX_TICKS-j->baseline||j->completed>requested||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"sample_limit"),&sample_limit)||!sample_limit||sample_limit>64||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"sample_count"),&sample_count)||sample_count>sample_limit||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"wall_limit_ms"),&wall)||!wall||wall>60000||!ball_control_uint(cJSON_GetObjectItemCaseSensitive(detail,"output_limit_bytes"),&output)||output<524288||output>BALL_CONTROL_JOB_OUTPUT_MAX||total>output)return false;
    const char *reason=ball_control_text(detail,"reason"),*state=ball_control_text(report,"state");
    const char *const reasons[]={"completed","cancelled","deadline","solver_fault","owner_shutdown","clock_failed"};bool known=false;for(size_t i=0;i<sizeof(reasons)/sizeof(reasons[0]);++i)if(reason&&!strcmp(reason,reasons[i]))known=true;if(!known||!state||strcmp(state,reason&&!strcmp(reason,"completed")?"completed":"failed"))return false;
    if(!text(config,"schema","ball_collision_run_config_v1")||!text(config,"input_sha256",j->input)||!text(config,"engine_sha256",j->engine)||!text(config,"binary_sha256",j->binary)||!text(config,"support_sha256",ball_control_text(m,"support_sha256"))||!text(config,"baseline_state_digest",j->baseline_digest)||!text(config,"bundle",j->directory)||!number(config,"baseline_tick",j->baseline)||!number(config,"completed_ticks",0)||!number(config,"requested_ticks",requested)||!number(config,"wall_limit_ms",wall)||!number(config,"output_limit_bytes",output)||!number(config,"sample_limit",sample_limit)||!text(config,"solver_policy",BALL_EXPERIMENT_SOLVER))return false;
    const cJSON *dt=cJSON_GetObjectItemCaseSensitive(config,"fixed_dt_s");if(!cJSON_IsNumber(dt)||dt->valuedouble!=BALL_SESSION_FIXED_DT)return false;
    if(!text(samples,"schema","ball_collision_samples_v1")||!text(samples,"input_sha256",j->input)||!cJSON_IsArray(rows)||(uint64_t)cJSON_GetArraySize(rows)!=sample_count)return false;uint64_t previous=j->baseline;
    /* The producer samples each interval and the final requested tick. Partial
     * outcomes retain only interval samples already published. */
    const uint64_t interval=(requested+sample_limit-1)/sample_limit;
    const uint64_t expected_count=j->completed/interval+
        (j->completed==requested && j->completed%interval ? 1u : 0u);
    if(sample_count!=expected_count)return false;
    for(int i=0;i<cJSON_GetArraySize(rows);++i) {
        const cJSON *v=cJSON_GetArrayItem(rows,i);uint64_t tick;
        uint64_t offset=((uint64_t)i+1)*interval;
        if(offset>requested)offset=requested;
        if(!ball_control_uint(cJSON_GetObjectItemCaseSensitive(v,"tick"),&tick)||
           tick!=j->baseline+offset||tick<=previous||tick>j->baseline+j->completed)return false;
        previous=tick;
        const cJSON *t=cJSON_GetObjectItemCaseSensitive(v,"time_s");
        const cJSON *p=cJSON_GetObjectItemCaseSensitive(v,"maximum_penetration_m");
        const double expected_time=(double)tick*BALL_SESSION_FIXED_DT;
        /* core_sim adds dt once per tick. Bound accumulated rounding plus
         * JSON roundtrip; all supported ticks are <=14400. */
        const double tolerance=4*DBL_EPSILON*((double)tick+1)*fmax(1,expected_time);
        if(!cJSON_IsNumber(t)||!isfinite(t->valuedouble)||
           fabs(t->valuedouble-expected_time)>tolerance||
           !cJSON_IsNumber(p)||!isfinite(p->valuedouble)||p->valuedouble<0||
           !cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(v,"finite_state")))return false;
    }
    CoreHeadlessJobEnvelope e;core_headless_job_envelope_init(&e);const cJSON *tool=cJSON_GetObjectItemCaseSensitive(job,"tool"),*scene=cJSON_GetObjectItemCaseSensitive(job,"scene_payload"),*run=cJSON_GetObjectItemCaseSensitive(job,"run_config"),*out=cJSON_GetObjectItemCaseSensitive(job,"outputs"),*meta=cJSON_GetObjectItemCaseSensitive(job,"metadata");
    if(!COPY(job,"schema_family",e.schema_family)||!COPY(job,"schema_variant",e.schema_variant)||!COPY(job,"job_id",e.job_id)||!COPY(job,"program",e.program)||!COPY(tool,"name",e.tool.name)||!COPY(tool,"version",e.tool.version)||!COPY(tool,"target_os",e.tool.target_os)||!COPY(tool,"target_arch",e.tool.target_arch)||!COPY(scene,"schema_family",e.scene_payload.schema_family)||!COPY(scene,"schema_variant",e.scene_payload.schema_variant)||!COPY(scene,"path",e.scene_payload.path)||!COPY(run,"schema_family",e.run_config.schema_family)||!COPY(run,"schema_variant",e.run_config.schema_variant)||!COPY(run,"path",e.run_config.path)||!COPY(out,"root",e.outputs.root)||!COPY(out,"report_path",e.outputs.report_path)||!COPY(out,"logs_dir",e.outputs.logs_dir)||!COPY(out,"artifacts_dir",e.outputs.artifacts_dir)||!COPY(meta,"created_by",e.metadata.created_by)||!COPY(meta,"created_at",e.metadata.created_at)||!core_headless_job_envelope_validate(&e))return false;
    char root[256];snprintf(root,sizeof(root),"%s/%s",c->job_root,j->directory);
    if(strcmp(e.schema_family,"codework_job")||strcmp(e.schema_variant,"headless_bundle_v1")||strcmp(e.job_id,j->directory)||strcmp(e.program,"ball_bounce_sim")||strcmp(e.tool.name,"ball_collision_control")||strcmp(e.tool.version,"0.1.0")||strcmp(e.scene_payload.schema_family,"ball_collision")||strcmp(e.scene_payload.schema_variant,"experiment_v1")||strcmp(e.scene_payload.path,"input.json")||strcmp(e.run_config.schema_family,"ball_collision")||strcmp(e.run_config.schema_variant,"run_config_v1")||strcmp(e.run_config.path,"run_config.json")||strcmp(e.outputs.root,root)||strcmp(e.outputs.report_path,"report.json")||strcmp(e.outputs.logs_dir,".")||strcmp(e.outputs.artifacts_dir,"."))return false;
    CoreHeadlessJobReport r;core_headless_job_report_init(&r);if(!COPY(report,"schema_family",r.schema_family)||!COPY(report,"schema_variant",r.schema_variant)||!COPY(report,"job_id",r.job_id)||!COPY(report,"program",r.program)||!COPY(report,"state",r.state)||!COPY(report,"stage",r.stage)||!COPY(report,"created_at",r.created_at)||!COPY(report,"started_at",r.started_at)||!COPY(report,"updated_at",r.updated_at)||!COPY(report,"finished_at",r.finished_at))return false;
    const cJSON *arts=cJSON_GetObjectItemCaseSensitive(report,"artifacts");CoreHeadlessJobArtifact refs[3];if(!cJSON_IsArray(arts)||cJSON_GetArraySize(arts)!=3)return false;const char *const paths[]={"samples.json","result.json","checkpoint.json"},*const types[]={"collision_samples","collision_result","collision_checkpoint"};
    for(int i=0;i<3;++i){core_headless_job_artifact_init(&refs[i]);if(!COPY(cJSON_GetArrayItem(arts,i),"type",refs[i].type)||!COPY(cJSON_GetArrayItem(arts,i),"path",refs[i].path)||strcmp(refs[i].path,paths[i])||strcmp(refs[i].type,types[i]))return false;}r.artifacts=refs;r.artifact_count=3;
    return core_headless_job_report_validate(&r)&&!strcmp(r.schema_family,"codework_job_report")&&!strcmp(r.schema_variant,"headless_report_v1")&&!strcmp(r.job_id,j->directory)&&!strcmp(r.program,"ball_bounce_sim")&&!strcmp(r.stage,"terminal");
}
