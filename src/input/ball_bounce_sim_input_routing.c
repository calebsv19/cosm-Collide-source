// SPDX-License-Identifier: Apache-2.0

#include "input/ball_bounce_sim_input_routing.h"

#include "app/app_shell_state.h"
#include "app/ball_bounce_sim_types.h"

#include <string.h>

void ball_bounce_sim_input_intake(const SDL_Event* event,
                                  uint64_t frame_index,
                                  BallBounceSimInputEventRaw* out_raw) {
    if (!out_raw) {
        return;
    }

    memset(out_raw, 0, sizeof(*out_raw));
    out_raw->type = BALL_BOUNCE_SIM_INPUT_RAW_NONE;
    out_raw->frame_index = frame_index;

    if (!event) {
        return;
    }

    if (event->type == SDL_QUIT) {
        out_raw->type = BALL_BOUNCE_SIM_INPUT_RAW_QUIT;
    } else if (event->type == SDL_KEYDOWN) {
        out_raw->type = BALL_BOUNCE_SIM_INPUT_RAW_KEY_DOWN;
        out_raw->key = event->key.keysym.sym;
    } else {
        out_raw->type = BALL_BOUNCE_SIM_INPUT_RAW_OTHER;
    }
}

void ball_bounce_sim_input_normalize(const BallBounceSimInputEventRaw* raw,
                                     BallBounceSimInputEventNormalized* out_normalized) {
    if (!out_normalized) {
        return;
    }

    memset(out_normalized, 0, sizeof(*out_normalized));
    out_normalized->action = BALL_BOUNCE_SIM_INPUT_ACTION_NONE;
    out_normalized->target_policy = BALL_BOUNCE_SIM_INPUT_TARGET_GLOBAL;

    if (!raw) {
        return;
    }

    if (raw->type == BALL_BOUNCE_SIM_INPUT_RAW_QUIT) {
        out_normalized->action = BALL_BOUNCE_SIM_INPUT_ACTION_QUIT;
        out_normalized->immediate = 1;
    } else if (raw->type == BALL_BOUNCE_SIM_INPUT_RAW_KEY_DOWN && raw->key == SDLK_ESCAPE) {
        out_normalized->action = BALL_BOUNCE_SIM_INPUT_ACTION_QUIT;
        out_normalized->immediate = 1;
    } else if (raw->type == BALL_BOUNCE_SIM_INPUT_RAW_KEY_DOWN && raw->key == SDLK_r) {
        out_normalized->action = BALL_BOUNCE_SIM_INPUT_ACTION_RESET;
        out_normalized->immediate = 1;
    } else {
        out_normalized->action = BALL_BOUNCE_SIM_INPUT_ACTION_IGNORED;
        out_normalized->target_policy = BALL_BOUNCE_SIM_INPUT_TARGET_FALLBACK;
        out_normalized->ignored = 1;
    }
}

void ball_bounce_sim_input_route(AppShell* app,
                                 const BallBounceSimInputEventNormalized* normalized,
                                 BallBounceSimInputRouteResult* out_route) {
    if (!out_route) {
        return;
    }

    memset(out_route, 0, sizeof(*out_route));
    out_route->target_policy = normalized
        ? normalized->target_policy
        : BALL_BOUNCE_SIM_INPUT_TARGET_GLOBAL;

    if (!app || !normalized) {
        return;
    }

    if (normalized->action == BALL_BOUNCE_SIM_INPUT_ACTION_QUIT) {
        ball_bounce_sim_app_shell_request_quit(app);
        out_route->consumed = 1;
        out_route->invalidation_reason_bits = BALL_BOUNCE_SIM_INPUT_INVALIDATE_FULL;
    } else if (normalized->action == BALL_BOUNCE_SIM_INPUT_ACTION_RESET) {
        ball_bounce_sim_app_shell_request_reset(app);
        out_route->consumed = 1;
        out_route->invalidation_reason_bits = BALL_BOUNCE_SIM_INPUT_INVALIDATE_FULL;
    }
}

void ball_bounce_sim_input_invalidate(const BallBounceSimInputEventNormalized* normalized,
                                      const BallBounceSimInputRouteResult* route,
                                      BallBounceSimInputInvalidationResult* out_invalidation) {
    if (!out_invalidation) {
        return;
    }

    memset(out_invalidation, 0, sizeof(*out_invalidation));
    if (!normalized || !route || !route->consumed) {
        return;
    }

    out_invalidation->reason_bits = route->invalidation_reason_bits;
    if ((route->invalidation_reason_bits & BALL_BOUNCE_SIM_INPUT_INVALIDATE_FULL) != 0u) {
        out_invalidation->full_invalidations = 1;
    } else if ((route->invalidation_reason_bits & BALL_BOUNCE_SIM_INPUT_INVALIDATE_TARGETED) != 0u) {
        out_invalidation->targeted_invalidations = 1;
    }
}

void ball_bounce_sim_input_diagnostics_record(BallBounceSimInputDiagnostics* diagnostics,
                                              const BallBounceSimInputEventRaw* raw,
                                              const BallBounceSimInputEventNormalized* normalized,
                                              const BallBounceSimInputRouteResult* route,
                                              const BallBounceSimInputInvalidationResult* invalidation) {
    if (!diagnostics || !raw || !normalized || !route || !invalidation) {
        return;
    }

    if (raw->type != BALL_BOUNCE_SIM_INPUT_RAW_NONE) {
        diagnostics->raw_events_processed++;
    }
    if (normalized->action != BALL_BOUNCE_SIM_INPUT_ACTION_NONE &&
        normalized->action != BALL_BOUNCE_SIM_INPUT_ACTION_IGNORED) {
        diagnostics->normalized_actions_emitted++;
    }
    if (route->consumed) {
        diagnostics->consumed_events++;
    }
    diagnostics->targeted_invalidations += (unsigned int)invalidation->targeted_invalidations;
    diagnostics->full_invalidations += (unsigned int)invalidation->full_invalidations;
}
