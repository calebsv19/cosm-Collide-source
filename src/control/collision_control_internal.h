#ifndef BALL_CONTROL_INTERNAL_H
#define BALL_CONTROL_INTERNAL_H
#include "control/collision_control.h"
#include "cJSON.h"
#include <pthread.h>
#include "control/collision_control_jobs.h"
typedef struct BallControlReceipt {
    char id[65];
    char *request;
    char reply[BALL_CONTROL_RECEIPT_BYTES];
} BallControlReceipt;
struct BallControl {
    BallCollisionSession *session;
    BallSessionSnapshot *snapshot;
    BallSessionStatus status;
    pthread_t thread;
    bool desktop, writable, modal;
    char instance[33], input[65];
    uint64_t experiment, revision, observed_revision;
    bool observed_paused, observed_modal;
    char job_root[256], resource_root[512];
    int job_root_fd;
    bool job_root_locked;
    CoreJobs queue;
    CoreJob queue_slot[1];
    size_t job_count;
    BallControlJob jobs[BALL_CONTROL_JOB_COUNT];
    size_t receipt_count;
    BallControlReceipt receipts[BALL_CONTROL_RECEIPTS];
};
bool ball_control_keys(const cJSON *, const char *const *, size_t);
bool ball_control_uint(const cJSON *, uint64_t *);
bool ball_control_id(const char *);
const char *ball_control_text(const cJSON *, const char *);
cJSON *ball_control_error(const char *);
cJSON *ball_control_state(BallControl *);
bool ball_control_refresh(BallControl *);
bool ball_control_u64(cJSON *, const char *, uint64_t);
char *ball_control_encode(cJSON *);
bool ball_control_json_depth(const char *);
bool ball_control_valid_json(cJSON *, unsigned);
#endif
