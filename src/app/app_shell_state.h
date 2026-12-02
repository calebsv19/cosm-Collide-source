#ifndef BALL_BOUNCE_SIM_APP_SHELL_STATE_H
#define BALL_BOUNCE_SIM_APP_SHELL_STATE_H

#include "app/ball_bounce_sim_types.h"

void ball_bounce_sim_app_shell_request_quit(AppShell* app);
void ball_bounce_sim_app_shell_request_reset(AppShell* app);
int ball_bounce_sim_app_shell_consume_reset(AppShell* app);

#endif
