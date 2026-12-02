#ifndef BALL_COLLISION_CONTROL_H
#define BALL_COLLISION_CONTROL_H
#include "session/collision_experiment.h"
enum { BALL_CONTROL_REQUEST_BYTES = 8192, BALL_CONTROL_REPLY_BYTES = 32768,
       BALL_CONTROL_RECEIPTS = 128, BALL_CONTROL_RECEIPT_BYTES = 8192 };
typedef struct BallControl BallControl;
/* Borrowed session, serviced exclusively by the thread creating this control.
 * Desktop modal state is supplied by that owner, never inspected by transport. */
BallControl *ball_control_create(BallCollisionSession *, bool desktop, bool writable);
void ball_control_destroy(BallControl *);
void ball_control_set_resource_root(BallControl *, const char *);
void ball_control_set_modal(BallControl *, bool modal);
char *ball_control_exchange(BallControl *, const char *request);
const char *ball_control_instance(const BallControl *);
bool ball_control_active_job(const BallControl *);
bool ball_control_cancel_active(void *control);
void ball_control_job_message(const BallControl *, char *, size_t);
void ball_control_service(BallControl *);
#endif
