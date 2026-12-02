#ifndef BALL_CONTROL_JOBS_H
#define BALL_CONTROL_JOBS_H
#include "core_jobs.h"
#include "core_time.h"
#include "cJSON.h"
#include <stdbool.h>
#include <stdint.h>
enum { BALL_CONTROL_JOB_COUNT=8, BALL_CONTROL_JOB_SAMPLES=64, BALL_CONTROL_JOB_OUTPUT_MAX=1048576, BALL_CONTROL_ROOT_OUTPUT_MAX=16777216 };
typedef struct BallControlJob {
    char created_at[48];
    char id[33],token[33],directory[256],reason[64],input[65],engine[65],binary[65],baseline_digest[17],digest[17];
    uint64_t run_revision;
    uint64_t baseline,requested,completed,wall_ms,output_limit,sample_limit,sample_count,bytes;
    CoreTimeNs start,deadline,end;
    bool active,cancel,outputs_valid;
    cJSON *samples;
} BallControlJob;
struct BallControl;
bool ball_control_jobs_init(struct BallControl *);
void ball_control_jobs_destroy(struct BallControl *);
cJSON *ball_control_jobs_read(struct BallControl *,const char *,const cJSON *);
cJSON *ball_control_jobs_start(struct BallControl *,const cJSON *);
cJSON *ball_control_jobs_cancel(struct BallControl *,const cJSON *);
void ball_control_jobs_service(struct BallControl *);
bool ball_control_artifact_records(struct BallControl *,BallControlJob *,const cJSON *,const cJSON *,const cJSON *,const cJSON *,const cJSON *,uint64_t);
bool ball_control_job_prepare(struct BallControl *,BallControlJob *);
bool ball_control_job_finish(struct BallControl *,BallControlJob *);
cJSON *ball_control_job_verify(struct BallControl *,const cJSON *);
cJSON *ball_control_job_state(const BallControlJob *);
#endif
