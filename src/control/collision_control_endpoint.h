#ifndef BALL_CONTROL_ENDPOINT_H
#define BALL_CONTROL_ENDPOINT_H
#include "control/collision_control.h"
typedef struct BallControlEndpoint BallControlEndpoint;
/* Opt-in local owner-loop socket; no thread and no independent solver owner. */
BallControlEndpoint *ball_control_endpoint_open(BallControl *,const char *descriptor);
void ball_control_endpoint_poll(BallControlEndpoint *);
void ball_control_endpoint_close(BallControlEndpoint *);
#endif
