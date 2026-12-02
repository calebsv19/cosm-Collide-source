#ifndef BALL_BOUNCE_SIM_HEADLESS_ARTIFACTS_H
#define BALL_BOUNCE_SIM_HEADLESS_ARTIFACTS_H

#include "app/ball_bounce_sim_types.h"

int write_headless_artifacts(
    const WorldState* world,
    int tick_count,
    const char* output_dir,
    int rigid_runtime_render_mode);

#endif
