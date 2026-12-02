#include "worker/worker_request.h"
#include "data/bounded_json.h"
#include "scenario/scenario_catalog.h"
#include <string.h>
#include <stdio.h>

int ball_worker_request_read(const char *path, WorkerJobRequest *out, char *error, size_t cap) {
    static const char *const keys[]={"schema_version","run_id","artifact_profile","timeline_profile",
        "scenario","duration_profile","fidelity_profile"};
    BallJsonObject json={0};
    WorkerJobRequest next={0};
    char schema[128],duration[128],fidelity[128];
    const unsigned char *p;
    int result=1;
    next.scenario_index=-1;
    if (!out) { ball_json_error(error,cap,"missing request destination"); return 1; }
    { char load_error[256];
      if (!ball_json_load(path,WORKER_JOB_REQUEST_LIMIT,&json,load_error,sizeof(load_error))) {
          if (error && cap) snprintf(error,cap,"request_load failed path=%s error=%s",path ? path : "(null)",load_error);
          return 1;
      }
    }
    if (!ball_json_keys(&json,keys,sizeof(keys)/sizeof(keys[0]),error,cap)) goto cleanup;
#define STRING(key,dest,required) ball_json_string(&json,key,dest,sizeof(dest),required,error,cap)
    if (!STRING("schema_version",schema,1) || !STRING("run_id",next.run_id,1) ||
        !STRING("artifact_profile",next.artifact_profile,1) || !STRING("scenario",next.scenario_name,0) ||
        !STRING("duration_profile",duration,0) || !STRING("fidelity_profile",fidelity,0)) goto cleanup;
    if (strcmp(schema,"ball_bounce_sim.worker_job.v1")) {
        ball_json_error(error,cap,"requires schema_version=ball_bounce_sim.worker_job.v1"); goto cleanup;
    }
    if (!next.run_id[0]) { ball_json_error(error,cap,"requires a nonempty run_id"); goto cleanup; }
    for (p=(const unsigned char *)next.run_id; *p; ++p) if (!((*p>='a' && *p<='z') || (*p>='A' && *p<='Z') ||
        (*p>='0' && *p<='9') || *p=='-' || *p=='_')) {
        ball_json_error(error,cap,"requires run_id using only [A-Za-z0-9_-]"); goto cleanup;
    }
    if (strcmp(next.artifact_profile,"rigid_collision_timeline_v1")==0) {
        next.kind=WORKER_JOB_KIND_RIGID_COLLISION_TIMELINE;
        if (!STRING("timeline_profile",next.timeline_profile,1) || strcmp(next.timeline_profile,"rigid_collision_timeline_v1")) {
            ball_json_error(error,cap,"requires timeline_profile=rigid_collision_timeline_v1 when artifact_profile=rigid_collision_timeline_v1"); goto cleanup;
        }
    } else if (strcmp(next.artifact_profile,"summary_preview_v1")==0) {
        next.kind=WORKER_JOB_KIND_SCENARIO_REVIEW;
        if (!STRING("timeline_profile",next.timeline_profile,0)) goto cleanup;
        if (!next.scenario_name[0] || (next.scenario_index=scenario_index_from_name(next.scenario_name))<0 ||
            strcmp(duration,"fixed_10s") || strcmp(fidelity,"scenario_default_solver_substeps") || next.timeline_profile[0]) {
            ball_json_error(error,cap,"requires built-in scenario, duration_profile=fixed_10s, fidelity_profile=scenario_default_solver_substeps and no timeline profile"); goto cleanup;
        }
    } else { ball_json_error(error,cap,"unsupported artifact_profile"); goto cleanup; }
    /* Legacy timeline requests may include the wrapper's scenario profiles. */
    if (next.kind==WORKER_JOB_KIND_RIGID_COLLISION_TIMELINE &&
        ((ball_json_field(&json,"duration_profile") && strcmp(duration,"fixed_10s")) ||
         (ball_json_field(&json,"fidelity_profile") && strcmp(fidelity,"scenario_default_solver_substeps")) ||
         (ball_json_field(&json,"scenario") && scenario_index_from_name(next.scenario_name)<0))) {
        ball_json_error(error,cap,"unsupported optional scenario, duration or fidelity profile"); goto cleanup;
    }
    *out=next; ball_json_error(error,cap,""); result=0;
cleanup:
#undef STRING
    ball_json_dispose(&json); return result;
}
