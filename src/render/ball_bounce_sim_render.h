#ifndef BALL_BOUNCE_SIM_RENDER_H
#define BALL_BOUNCE_SIM_RENDER_H

#include <SDL2/SDL.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/rigid2d/rigid_random_scene_2d.h"
#include "physics/rigid2d/rigid_runtime_2d.h"

typedef struct BallBounceSimRenderFrame {
    SDL_Rect room;
    double pixels_per_meter;
    int frame_index;
    int ball_count;
    int rigid_runtime_ready;
    int rigid_runtime_render_mode;
    BallRigidRuntime2D rigid_runtime;
} BallBounceSimRenderFrame;

typedef struct BallBounceSimRenderDiagnostics {
    unsigned int frames_derived;
    unsigned int frames_submitted;
    unsigned int balls_submitted;
    unsigned int rigid_bodies_submitted;
} BallBounceSimRenderDiagnostics;

void ball_bounce_sim_render_derive_phase(const AppShell* app,
                                         const WorldState* world,
                                         BallBounceSimRenderFrame* out_frame);
void ball_bounce_sim_render_derive_phase_for_viewport(const AppShell* app,
                                                      const WorldState* world,
                                                      int viewport_width_px,
                                                      int viewport_height_px,
                                                      BallBounceSimRenderFrame* out_frame);
void ball_bounce_sim_render_submit_phase(SDL_Renderer* renderer,
                                         const WorldState* world,
                                         const BallBounceSimRenderFrame* frame,
                                         BallBounceSimRenderDiagnostics* diagnostics);
void ball_bounce_sim_render_submit_random_scene(
    SDL_Renderer* renderer,
    const BallRigidRandomSceneRuntime2D* runtime,
    BallBounceSimRenderDiagnostics* diagnostics);

#endif
