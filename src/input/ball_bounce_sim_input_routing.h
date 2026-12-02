#ifndef BALL_BOUNCE_SIM_INPUT_ROUTING_H
#define BALL_BOUNCE_SIM_INPUT_ROUTING_H

#include <SDL2/SDL.h>
#include <stdint.h>

typedef struct AppShell AppShell;

typedef enum BallBounceSimInputRawType {
    BALL_BOUNCE_SIM_INPUT_RAW_NONE = 0,
    BALL_BOUNCE_SIM_INPUT_RAW_QUIT,
    BALL_BOUNCE_SIM_INPUT_RAW_KEY_DOWN,
    BALL_BOUNCE_SIM_INPUT_RAW_OTHER
} BallBounceSimInputRawType;

typedef enum BallBounceSimInputAction {
    BALL_BOUNCE_SIM_INPUT_ACTION_NONE = 0,
    BALL_BOUNCE_SIM_INPUT_ACTION_QUIT,
    BALL_BOUNCE_SIM_INPUT_ACTION_RESET,
    BALL_BOUNCE_SIM_INPUT_ACTION_IGNORED
} BallBounceSimInputAction;

typedef enum BallBounceSimInputTargetPolicy {
    BALL_BOUNCE_SIM_INPUT_TARGET_GLOBAL = 0,
    BALL_BOUNCE_SIM_INPUT_TARGET_FOCUSED,
    BALL_BOUNCE_SIM_INPUT_TARGET_FALLBACK
} BallBounceSimInputTargetPolicy;

typedef enum BallBounceSimInputInvalidationBits {
    BALL_BOUNCE_SIM_INPUT_INVALIDATE_NONE = 0,
    BALL_BOUNCE_SIM_INPUT_INVALIDATE_TARGETED = 1 << 0,
    BALL_BOUNCE_SIM_INPUT_INVALIDATE_FULL = 1 << 1
} BallBounceSimInputInvalidationBits;

typedef struct BallBounceSimInputEventRaw {
    BallBounceSimInputRawType type;
    uint64_t frame_index;
    SDL_Keycode key;
} BallBounceSimInputEventRaw;

typedef struct BallBounceSimInputEventNormalized {
    BallBounceSimInputAction action;
    BallBounceSimInputTargetPolicy target_policy;
    int immediate;
    int ignored;
} BallBounceSimInputEventNormalized;

typedef struct BallBounceSimInputRouteResult {
    int consumed;
    BallBounceSimInputTargetPolicy target_policy;
    unsigned int invalidation_reason_bits;
} BallBounceSimInputRouteResult;

typedef struct BallBounceSimInputInvalidationResult {
    int targeted_invalidations;
    int full_invalidations;
    unsigned int reason_bits;
} BallBounceSimInputInvalidationResult;

typedef struct BallBounceSimInputDiagnostics {
    unsigned int raw_events_processed;
    unsigned int normalized_actions_emitted;
    unsigned int consumed_events;
    unsigned int targeted_invalidations;
    unsigned int full_invalidations;
} BallBounceSimInputDiagnostics;

void ball_bounce_sim_input_intake(const SDL_Event* event,
                                  uint64_t frame_index,
                                  BallBounceSimInputEventRaw* out_raw);
void ball_bounce_sim_input_normalize(const BallBounceSimInputEventRaw* raw,
                                     BallBounceSimInputEventNormalized* out_normalized);
void ball_bounce_sim_input_route(AppShell* app,
                                 const BallBounceSimInputEventNormalized* normalized,
                                 BallBounceSimInputRouteResult* out_route);
void ball_bounce_sim_input_invalidate(const BallBounceSimInputEventNormalized* normalized,
                                      const BallBounceSimInputRouteResult* route,
                                      BallBounceSimInputInvalidationResult* out_invalidation);
void ball_bounce_sim_input_diagnostics_record(BallBounceSimInputDiagnostics* diagnostics,
                                              const BallBounceSimInputEventRaw* raw,
                                              const BallBounceSimInputEventNormalized* normalized,
                                              const BallBounceSimInputRouteResult* route,
                                              const BallBounceSimInputInvalidationResult* invalidation);

#endif
