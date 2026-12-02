// SPDX-License-Identifier: Apache-2.0

#include "app/app_shell_state.h"

void ball_bounce_sim_app_shell_request_quit(AppShell* app) {
    if (app == NULL) {
        return;
    }
    app->running = false;
}

void ball_bounce_sim_app_shell_request_reset(AppShell* app) {
    if (app == NULL) {
        return;
    }
    app->requested_reset = true;
}

int ball_bounce_sim_app_shell_consume_reset(AppShell* app) {
    if (app == NULL || !app->requested_reset) {
        return 0;
    }
    app->requested_reset = false;
    return 1;
}
