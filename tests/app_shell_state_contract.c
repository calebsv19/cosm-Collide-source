// SPDX-License-Identifier: Apache-2.0

#include "app/app_shell_state.h"
#include "app/ball_bounce_sim_types.h"
#include "input/ball_bounce_sim_input_routing.h"

#include <SDL2/SDL.h>
#include <stdio.h>

static int expect_true(int condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "app_shell_state_contract failed: %s\n", label);
        return 1;
    }
    return 0;
}

static void route_key(AppShell* app, SDL_Keycode key, BallBounceSimInputRouteResult* route) {
    SDL_Event event = {0};
    BallBounceSimInputEventRaw raw;
    BallBounceSimInputEventNormalized normalized;

    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = key;
    ball_bounce_sim_input_intake(&event, (uint64_t)app->frame_index, &raw);
    ball_bounce_sim_input_normalize(&raw, &normalized);
    ball_bounce_sim_input_route(app, &normalized, route);
}

int main(void) {
    AppShell app = {0};
    BallBounceSimInputRouteResult route = {0};

    app.running = true;
    app.frame_index = 3;

    ball_bounce_sim_app_shell_request_reset(&app);
    if (expect_true(app.requested_reset == 1, "direct helper requests reset")) {
        return 1;
    }
    if (expect_true(ball_bounce_sim_app_shell_consume_reset(&app) == 1, "direct helper consumes reset once")) {
        return 1;
    }
    if (expect_true(app.requested_reset == 0, "direct helper clears reset")) {
        return 1;
    }
    if (expect_true(ball_bounce_sim_app_shell_consume_reset(&app) == 0, "direct helper does not consume twice")) {
        return 1;
    }

    route_key(&app, SDLK_r, &route);
    if (expect_true(route.consumed == 1, "input route consumes reset")) {
        return 1;
    }
    if (expect_true(app.requested_reset == 1, "input route requests reset through shell state")) {
        return 1;
    }
    if (expect_true(ball_bounce_sim_app_shell_consume_reset(&app) == 1, "input reset consumed once")) {
        return 1;
    }
    if (expect_true(ball_bounce_sim_app_shell_consume_reset(&app) == 0, "input reset not consumed twice")) {
        return 1;
    }

    route = (BallBounceSimInputRouteResult){0};
    route_key(&app, SDLK_ESCAPE, &route);
    if (expect_true(route.consumed == 1, "input route consumes quit")) {
        return 1;
    }
    if (expect_true(app.running == 0, "input route requests quit through shell state")) {
        return 1;
    }

    puts("app_shell_state_contract: ok");
    return 0;
}
