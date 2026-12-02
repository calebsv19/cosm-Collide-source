#include "app/app_collision_family_controls.h"
cJSON* ball_collision_family_control_event(BallCollisionFamilyOwner* owner,
    BallSceneControlHost* host, BallControlStrip* strip, const SDL_Event* event, int* index) {
    *index = -1;
    int claimed = 0;
    int action = ball_control_strip_event(strip, event, &claimed);
    int button = action ? action - 1 : -1;
    if (!claimed && event->type == SDL_KEYDOWN && !event->key.repeat) {
        SDL_Keycode key = event->key.keysym.sym;
        if (key == SDLK_SPACE) button = 0;
        else if (key == SDLK_RIGHT) button = 1;
        else if (key == SDLK_r) button = 3;
    }
    if (button < 0 || button > 4 || ball_scene_host_job_running(host)) return NULL;
    static const char* ops[5] = {"set_running", "step", "step", "replay", "export"};
    cJSON* args = cJSON_CreateObject();
    if (button == 0) {
        cJSON* status = ball_collision_family_status(owner);
        cJSON_AddBoolToObject(args, "running", cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(status, "paused")));
        cJSON_Delete(status);
    }
    if (button == 1 || button == 2) cJSON_AddStringToObject(args, "ticks", button == 1 ? "1" : "32");
    if (button == 4) cJSON_AddStringToObject(args, "output_bytes", "8388608");
    *index = button;
    return ball_scene_host_ui_command(host, ops[button], args);
}
