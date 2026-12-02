#ifndef BALL_BOUNCE_APP_RANDOM_SCENE_SHELL_H
#define BALL_BOUNCE_APP_RANDOM_SCENE_SHELL_H

int run_random_scene_sdl_app(
    const char* seed_text,
    const char* profile_name,
    const char* report_root_override,
    const char* material_profile,
    int exact_ccd_visual_policy,
    double initial_time_scale);

#endif
