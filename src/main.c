// SPDX-License-Identifier: Apache-2.0

#include "ball_bounce_sim/ball_bounce_sim_app_main.h"
#include "runtime/runtime_cli_dispatch.h"

int ball_bounce_sim_app_main(int argc, char** argv) {
    return ball_bounce_sim_dispatch_modes(argc, argv);
}

int main(int argc, char** argv) {
    return ball_bounce_sim_app_main(argc, argv);
}
