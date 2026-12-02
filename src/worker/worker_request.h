#ifndef BALL_WORKER_REQUEST_H
#define BALL_WORKER_REQUEST_H
#include <stddef.h>
#define WORKER_JOB_VALUE_MAX 128
#define WORKER_JOB_REQUEST_LIMIT 16384
typedef enum WorkerJobKind {
    WORKER_JOB_KIND_SCENARIO_REVIEW,
    WORKER_JOB_KIND_RIGID_COLLISION_TIMELINE
} WorkerJobKind;
typedef struct WorkerJobRequest {
    char run_id[WORKER_JOB_VALUE_MAX];
    char scenario_name[WORKER_JOB_VALUE_MAX];
    char artifact_profile[WORKER_JOB_VALUE_MAX];
    char timeline_profile[WORKER_JOB_VALUE_MAX];
    int scenario_index;
    WorkerJobKind kind;
} WorkerJobRequest;
/* Returns zero on admission, nonzero without changing out on rejection. */
int ball_worker_request_read(const char *path, WorkerJobRequest *out, char *error, size_t cap);
#endif
