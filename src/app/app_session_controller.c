#include "app/app_session_controller.h"

#include "app/app_collision_session.h"
#include "app/app_session_control.h"
#include "app/app_simulation_menu_shell.h"
#include "launch/simulation_launch_resolver.h"

#include <stdio.h>

int ball_bounce_sim_run_app_session(BallBounceSimLaunchPresetFn launch,
                                    void *user_context) {
    SimulationMenuState state;
    BallSceneLibrary library;
    simulation_menu_state_init(&state);
    if (!launch)
        return 1;
    if (!ball_scene_library_init_default(&library))
        return 1;
    simulation_menu_bind_scene_library(&state, &library);
    for (;;) {
        const SimulationMenuResult selection = run_simulation_menu_app(&state);
        SimulationLaunchPlan plan;
        char launch_id[BALL_SCENE_ID_CAP];
        int launch_result;
        if (selection.action != SIMULATION_MENU_ACTION_LAUNCH ||
            !selection.launch_id)
            return 0;
        snprintf(launch_id, sizeof(launch_id), "%s", selection.launch_id);
        if (!simulation_launch_resolve_with_library(launch_id, &library, &plan))
            return 1;
        if (plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_SCENE)
            ball_scene_library_mark_opened(&library, launch_id);
        ball_bounce_sim_app_session_set_hosted(1);
        launch_result = launch(plan.preset->id, user_context);
        if (ball_bounce_sim_app_session_consume_return_request()) {
            ball_bounce_sim_app_session_set_hosted(0);
            continue;
        }
        ball_bounce_sim_app_session_set_hosted(0);
        return launch_result;
    }
}

/* Direct document entry preserves the same Back route as picker-hosted pilots.
 */
int ball_bounce_sim_run_document_session(const char *asset_root,
                                         const char *path) {
    ball_bounce_sim_app_session_set_hosted(1);
    int result = run_collision_document_app(asset_root, path);
    int back = ball_bounce_sim_app_session_consume_return_request();
    ball_bounce_sim_app_session_set_hosted(0);
    return !result && back ? BALL_BOUNCE_SIM_DOCUMENT_RETURN_TO_MENU : result;
}
