#include "app/app_session_control.h"

static int g_hosted = 0;
static int g_return_requested = 0;

void ball_bounce_sim_app_session_set_hosted(int hosted) {
    g_hosted = hosted ? 1 : 0;
    g_return_requested = 0;
}

void ball_bounce_sim_app_session_record_escape(void) {
    if (g_hosted) g_return_requested = 1;
}

int ball_bounce_sim_app_session_consume_return_request(void) {
    const int requested = g_return_requested;
    g_return_requested = 0;
    return requested;
}
