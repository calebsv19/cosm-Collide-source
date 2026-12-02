// SPDX-License-Identifier: Apache-2.0

#include "app/app_random_scene_shell.h"
#include "app/app_session_control.h"

#include <SDL2/SDL.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "app/ball_bounce_sim_types.h"
#include "physics/rigid2d/rigid_contact_world_2d.h"
#include "physics/rigid2d/rigid_random_scene_2d.h"
#include "render/ball_bounce_sim_render.h"

#define BALL_RANDOM_SCENE_REPORT_TEXT_BYTES 16384
#define BALL_RANDOM_SCENE_REPORT_SUSPICIOUS_OVERLAP_M 1.0
#define BALL_RANDOM_SCENE_TITLE_UPDATE_MS 250
#define BALL_RANDOM_SCENE_TIME_SCALE_DEFAULT 1.0
#define BALL_RANDOM_SCENE_TIME_SCALE_MIN 0.0
#define BALL_RANDOM_SCENE_TIME_SCALE_MAX 1.0

static bool random_scene_join_path(
    const char* left,
    const char* right,
    char* out_path,
    size_t out_path_size) {
    if (left == NULL || right == NULL || out_path == NULL || out_path_size == 0) {
        return false;
    }
    const size_t left_len = strlen(left);
    const bool needs_separator = left_len > 0 && left[left_len - 1] != '/';
    const int written = snprintf(out_path, out_path_size, "%s%s%s", left, needs_separator ? "/" : "", right);
    return written >= 0 && (size_t)written < out_path_size;
}

static bool random_scene_mkdir_one(const char* path) {
    if (path == NULL || path[0] == '\0') {
        return false;
    }
    if (mkdir(path, 0755) == 0) {
        return true;
    }
    return errno == EEXIST;
}

static bool random_scene_mkdir_recursive(const char* path) {
    if (path == NULL || path[0] == '\0') {
        return false;
    }

    char partial[1024];
    const int written = snprintf(partial, sizeof(partial), "%s", path);
    if (written < 0 || (size_t)written >= sizeof(partial)) {
        return false;
    }

    for (char* cursor = partial + 1; *cursor != '\0'; ++cursor) {
        if (*cursor == '/') {
            *cursor = '\0';
            if (!random_scene_mkdir_one(partial)) {
                return false;
            }
            *cursor = '/';
        }
    }
    return random_scene_mkdir_one(partial);
}

static bool random_scene_default_report_root(char* out_path, size_t out_path_size) {
    if (out_path == NULL || out_path_size == 0) {
        return false;
    }
    const char* runtime_root = getenv("BALL_BOUNCE_SIM_RUNTIME_ROOT");
    if (runtime_root != NULL && runtime_root[0] != '\0') {
        return random_scene_join_path(runtime_root, "random_scene_runs", out_path, out_path_size);
    }
    const char* home = getenv("HOME");
    if (home != NULL && home[0] != '\0') {
        const int written = snprintf(
            out_path,
            out_path_size,
            "%s/Library/Application Support/BallBounceSim/runtime/random_scene_runs",
            home);
        return written >= 0 && (size_t)written < out_path_size;
    }
    const int written = snprintf(
        out_path,
        out_path_size,
        "random_scene_runs");
    return written >= 0 && (size_t)written < out_path_size;
}

static bool random_scene_report_session_dir(
    const char* report_root,
    const BallRigidRandomSceneRuntime2D* runtime,
    char* out_path,
    size_t out_path_size) {
    if (report_root == NULL || runtime == NULL || out_path == NULL || out_path_size == 0) {
        return false;
    }
    char run_id[256];
    const int written = snprintf(
        run_id,
        sizeof(run_id),
        "%s_seed0x%016llx_%llu",
        runtime->scene.config.profile_name,
        (unsigned long long)runtime->scene.config.seed,
        (unsigned long long)SDL_GetTicks64());
    if (written < 0 || (size_t)written >= sizeof(run_id)) {
        return false;
    }
    return random_scene_join_path(report_root, run_id, out_path, out_path_size);
}

static bool random_scene_runtime_is_suspicious(const BallRigidRandomSceneRuntime2D* runtime) {
    if (runtime == NULL) {
        return false;
    }
    return runtime->escaped_body_count > 0 ||
        runtime->invalid_number_count > 0 ||
        runtime->max_overlap_m >= BALL_RANDOM_SCENE_REPORT_SUSPICIOUS_OVERLAP_M;
}

static bool random_scene_update_window_title(
    SDL_Window* window,
    const BallRigidRandomSceneRuntime2D* runtime,
    double time_scale,
    bool paused,
    char* window_title,
    size_t window_title_size) {
    if (window == NULL || runtime == NULL || window_title == NULL || window_title_size == 0) {
        return false;
    }
    const int written = snprintf(
        window_title,
        window_title_size,
        "ball_bounce_sim - random scene 0x%016llx | %.2fx%s | ccd:%s ex:%d/%d fb:%d miss:%d sub:%d toi:%d slow:%d max:%.3fm",
        (unsigned long long)runtime->scene.config.seed,
        time_scale,
        paused ? " paused" : "",
        runtime->exact_ccd_visual_policy_enabled ? "exact-opt" : "proxy",
        runtime->exact_ccd_solve_frame_count,
        runtime->exact_ccd_attempt_frame_count,
        runtime->exact_ccd_proxy_fallback_frame_count,
        runtime->exact_ccd_miss_frame_count,
        runtime->last_adaptive_substeps,
        runtime->toi_frame_count,
        runtime->feedback_slowdown_event_count,
        runtime->max_overlap_m);
    if (written < 0 || (size_t)written >= window_title_size) {
        return false;
    }
    SDL_SetWindowTitle(window, window_title);
    return true;
}

static double random_scene_clamp_time_scale(double time_scale) {
    if (!isfinite(time_scale)) {
        return BALL_RANDOM_SCENE_TIME_SCALE_DEFAULT;
    }
    if (time_scale < BALL_RANDOM_SCENE_TIME_SCALE_MIN) {
        return BALL_RANDOM_SCENE_TIME_SCALE_MIN;
    }
    if (time_scale > BALL_RANDOM_SCENE_TIME_SCALE_MAX) {
        return BALL_RANDOM_SCENE_TIME_SCALE_MAX;
    }
    return time_scale;
}

static bool random_scene_time_scale_for_key(SDL_Keycode key, double* out_time_scale) {
    if (out_time_scale == NULL) {
        return false;
    }
    switch (key) {
        case SDLK_1:
            *out_time_scale = 1.0;
            return true;
        case SDLK_2:
            *out_time_scale = 0.5;
            return true;
        case SDLK_3:
            *out_time_scale = 0.25;
            return true;
        case SDLK_4:
            *out_time_scale = 0.1;
            return true;
        case SDLK_5:
            *out_time_scale = 0.05;
            return true;
        case SDLK_6:
            *out_time_scale = 0.02;
            return true;
        default:
            return false;
    }
}

static bool random_scene_step_once_for_visual_policy(
    BallRigidRandomSceneRuntime2D* runtime,
    int exact_ccd_visual_policy) {
    return exact_ccd_visual_policy
        ? ball_rigid_random_scene_runtime_step_visual_exact_ccd(runtime)
        : ball_rigid_contact_world_runtime_step_random_scene(runtime);
}

static bool random_scene_write_report(
    const char* session_dir,
    int* report_index,
    const BallRigidRandomSceneRuntime2D* runtime,
    const char* reason) {
    if (session_dir == NULL || report_index == NULL || runtime == NULL || reason == NULL) {
        return false;
    }
    if (!random_scene_mkdir_recursive(session_dir)) {
        return false;
    }

    char report_text[BALL_RANDOM_SCENE_REPORT_TEXT_BYTES];
    if (!ball_rigid_random_scene_runtime_report_write(
            runtime,
            reason,
            report_text,
            sizeof(report_text))) {
        return false;
    }

    char filename[128];
    const int name_written = snprintf(filename, sizeof(filename), "report_%03d_%s.txt", *report_index, reason);
    if (name_written < 0 || (size_t)name_written >= sizeof(filename)) {
        return false;
    }

    char report_path[1152];
    if (!random_scene_join_path(session_dir, filename, report_path, sizeof(report_path))) {
        return false;
    }

    FILE* file = fopen(report_path, "w");
    if (file == NULL) {
        return false;
    }
    const int write_result = fputs(report_text, file);
    const int close_result = fclose(file);
    if (write_result < 0 || close_result != 0) {
        return false;
    }

    printf("random_scene_sdl_report path=\"%s\"\n", report_path);
    *report_index += 1;
    return true;
}

static uint64_t random_scene_launch_seed(void) {
    const uint64_t counter = (uint64_t)SDL_GetPerformanceCounter();
    const uint64_t ticks = (uint64_t)SDL_GetTicks64();
    const uint64_t wall_time = (uint64_t)time(NULL);
    uint64_t seed = counter ^ (ticks << 17) ^ (wall_time << 33) ^ UINT64_C(0x9e3779b97f4a7c15);
    if (seed == 0) {
        seed = ball_rigid_random_scene_default_seed();
    }
    return seed;
}

static bool random_scene_config_from_args(
    const char* seed_text,
    const char* profile_name,
    const char* material_profile,
    bool use_entropy,
    BallRigidRandomSceneConfig2D* out_config) {
    if (out_config == NULL) {
        return false;
    }

    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    if (profile_name != NULL && profile_name[0] != '\0') {
        config.profile_name = profile_name;
    }
    if (material_profile != NULL && material_profile[0] != '\0') {
        if (strcmp(material_profile, "soft") == 0 || strcmp(material_profile, "lossy") == 0) {
            config.restitution = 0.88;
            config.friction = 0.08;
        } else if (strcmp(material_profile, "elastic") == 0 || strcmp(material_profile, "default") == 0) {
            config.restitution = 1.0;
            config.friction = 0.0;
        } else {
            return false;
        }
    }

    if (seed_text != NULL && seed_text[0] != '\0') {
        if (!ball_rigid_random_scene_parse_seed(seed_text, &config.seed)) {
            return false;
        }
    } else if (use_entropy) {
        config.seed = random_scene_launch_seed();
    }

    *out_config = config;
    return true;
}

static bool random_scene_reset(
    BallRigidRandomSceneRuntime2D* runtime,
    const char* seed_text,
    const char* profile_name,
    const char* material_profile,
    bool use_entropy,
    int exact_ccd_visual_policy) {
    BallRigidRandomSceneConfig2D config;
    if (!random_scene_config_from_args(seed_text, profile_name, material_profile, use_entropy, &config)) {
        return false;
    }
    if (!ball_rigid_random_scene_runtime_init(&config, runtime)) {
        return false;
    }
    runtime->exact_ccd_visual_policy_enabled = exact_ccd_visual_policy ? 1 : 0;
    return true;
}

int run_random_scene_sdl_app(
    const char* seed_text,
    const char* profile_name,
    const char* report_root_override,
    const char* material_profile,
    int exact_ccd_visual_policy,
    double initial_time_scale) {
    SDL_Window* window = NULL;
    SDL_Renderer* renderer = NULL;
    BallRigidRandomSceneRuntime2D runtime;
    BallBounceSimRenderDiagnostics render_diagnostics = {0};
    bool running = true;
    bool suspicious_report_written = false;
    Uint64 last_counter = 0;
    double accumulator_seconds = 0.0;
    const bool use_entropy = seed_text == NULL || seed_text[0] == '\0';
    char window_title[256];
    char report_root[1024];
    char session_dir[1152];
    int report_index = 0;
    Uint64 last_title_update_ms = 0;
    double time_scale = random_scene_clamp_time_scale(initial_time_scale);
    bool paused = time_scale <= 0.0;
    bool single_step_requested = false;

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    if (!random_scene_reset(&runtime, seed_text, profile_name, material_profile, use_entropy, exact_ccd_visual_policy)) {
        fprintf(stderr, "Rigid random scene SDL init failed\n");
        SDL_Quit();
        return 1;
    }

    if (report_root_override != NULL && report_root_override[0] != '\0') {
        const int written = snprintf(report_root, sizeof(report_root), "%s", report_root_override);
        if (written < 0 || (size_t)written >= sizeof(report_root)) {
            fprintf(stderr, "Rigid random scene report root is too long\n");
            SDL_Quit();
            return 1;
        }
    } else if (!random_scene_default_report_root(report_root, sizeof(report_root))) {
        fprintf(stderr, "Rigid random scene report root init failed\n");
        SDL_Quit();
        return 1;
    }
    if (!random_scene_report_session_dir(report_root, &runtime, session_dir, sizeof(session_dir)) ||
        !random_scene_mkdir_recursive(session_dir)) {
        fprintf(stderr, "Rigid random scene report directory init failed\n");
        SDL_Quit();
        return 1;
    }

    snprintf(window_title, sizeof(window_title), "ball_bounce_sim - random scene 0x%016llx",
             (unsigned long long)runtime.scene.config.seed);

    window = SDL_CreateWindow(
        window_title,
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        WINDOW_WIDTH,
        WINDOW_HEIGHT,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    if (!window) {
        fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    SDL_SetWindowMinimumSize(window, 480, 320);

    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!renderer) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }
    if (!renderer) {
        fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    const char* material_name = material_profile != NULL && material_profile[0] != '\0'
        ? material_profile
        : "elastic";
    char material_replay_arg[96] = "";
    char time_scale_replay_arg[96] = "";
    if (material_profile != NULL && material_profile[0] != '\0') {
        const int material_arg_written = snprintf(
            material_replay_arg,
            sizeof(material_replay_arg),
            " --rigid-random-material=%s",
            material_profile);
        if (material_arg_written < 0 || (size_t)material_arg_written >= sizeof(material_replay_arg)) {
            fprintf(stderr, "Rigid random material profile is too long\n");
            SDL_DestroyRenderer(renderer);
            SDL_DestroyWindow(window);
            SDL_Quit();
            return 1;
        }
    }
    if (time_scale != BALL_RANDOM_SCENE_TIME_SCALE_DEFAULT) {
        const int time_scale_arg_written = snprintf(
            time_scale_replay_arg,
            sizeof(time_scale_replay_arg),
            " --rigid-random-time-scale=%.3f",
            time_scale);
        if (time_scale_arg_written < 0 || (size_t)time_scale_arg_written >= sizeof(time_scale_replay_arg)) {
            fprintf(stderr, "Rigid random time scale replay arg is too long\n");
            SDL_DestroyRenderer(renderer);
            SDL_DestroyWindow(window);
            SDL_Quit();
            return 1;
        }
    }

    printf(
        "random_scene_sdl profile=%s seed=0x%016llx material=%s restitution=%.3f friction=%.3f ccd_policy=%s replay=\"./build/clang/ball_bounce_sim --rigid-random-scene%s%s%s --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        runtime.scene.config.profile_name,
        (unsigned long long)runtime.scene.config.seed,
        material_name,
        runtime.scene.config.restitution,
        runtime.scene.config.friction,
        exact_ccd_visual_policy ? "explicit_exact_ccd_comparison" : "contact_world_default",
        exact_ccd_visual_policy ? " --rigid-random-ccd=exact" : "",
        material_replay_arg,
        time_scale_replay_arg,
        (unsigned long long)runtime.scene.config.seed,
        runtime.scene.config.profile_name);
    printf(
        "random_scene_sdl_time_control scale=%.3f paused=%d keys=1:1.00x,2:0.50x,3:0.25x,4:0.10x,5:0.05x,6:0.02x,p:pause,n:single_step\n",
        time_scale,
        paused ? 1 : 0);
    printf("random_scene_sdl_report_dir path=\"%s\"\n", session_dir);

    last_counter = SDL_GetPerformanceCounter();
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                const SDL_Keycode key = event.key.keysym.sym;
                if (key == SDLK_ESCAPE || key == SDLK_q) {
                    if (key == SDLK_ESCAPE) ball_bounce_sim_app_session_record_escape();
                    running = false;
                } else if (key == SDLK_r) {
                    if (!random_scene_write_report(session_dir, &report_index, &runtime, "reset")) {
                        fprintf(stderr, "Rigid random scene reset report write failed\n");
                    }
                    if (!random_scene_reset(
                            &runtime,
                            seed_text,
                            profile_name,
                            material_profile,
                            use_entropy,
                            exact_ccd_visual_policy)) {
                        fprintf(stderr, "Rigid random scene reset failed\n");
                        running = false;
                    } else {
                        suspicious_report_written = false;
                        printf(
                            "random_scene_sdl_reset profile=%s seed=0x%016llx\n",
                            runtime.scene.config.profile_name,
                            (unsigned long long)runtime.scene.config.seed);
                        (void)random_scene_update_window_title(
                            window,
                            &runtime,
                            time_scale,
                            paused,
                            window_title,
                            sizeof(window_title));
                        accumulator_seconds = 0.0;
                        last_counter = SDL_GetPerformanceCounter();
                        last_title_update_ms = SDL_GetTicks64();
                    }
                } else if (key == SDLK_p || key == SDLK_SPACE) {
                    paused = !paused;
                    if (!paused && time_scale <= 0.0) {
                        time_scale = 0.1;
                    }
                    accumulator_seconds = 0.0;
                    printf(
                        "random_scene_sdl_time_control_update scale=%.3f paused=%d frame=%d\n",
                        time_scale,
                        paused ? 1 : 0,
                        runtime.frame_index);
                } else if (key == SDLK_n) {
                    single_step_requested = true;
                } else {
                    double key_time_scale = 0.0;
                    if (random_scene_time_scale_for_key(key, &key_time_scale)) {
                        time_scale = key_time_scale;
                        paused = time_scale <= 0.0 ? true : false;
                        accumulator_seconds = 0.0;
                        printf(
                            "random_scene_sdl_time_control_update scale=%.3f paused=%d frame=%d\n",
                            time_scale,
                            paused ? 1 : 0,
                            runtime.frame_index);
                    }
                }
            }
        }

        const Uint64 current_counter = SDL_GetPerformanceCounter();
        const Uint64 delta_counter = current_counter - last_counter;
        const double frequency = (double)SDL_GetPerformanceFrequency();
        const double frame_seconds = frequency > 0.0 ? (double)delta_counter / frequency : 0.0;
        int ticks_this_frame = 0;
        last_counter = current_counter;
        if (!paused) {
            accumulator_seconds += frame_seconds * time_scale;
        }
        if (single_step_requested) {
            accumulator_seconds += runtime.scene.config.fixed_dt_s;
            single_step_requested = false;
        }
        while (accumulator_seconds >= runtime.scene.config.fixed_dt_s && ticks_this_frame < 8) {
            const bool step_ok = random_scene_step_once_for_visual_policy(&runtime, exact_ccd_visual_policy);
            if (!step_ok) {
                if (!random_scene_write_report(session_dir, &report_index, &runtime, "step_failed")) {
                    fprintf(stderr, "Rigid random scene failure report write failed\n");
                }
                fprintf(stderr, "Rigid random scene step failed at frame %d\n", runtime.frame_index);
                running = false;
                break;
            }
            if (!suspicious_report_written && random_scene_runtime_is_suspicious(&runtime)) {
                if (!random_scene_write_report(session_dir, &report_index, &runtime, "suspicious")) {
                    fprintf(stderr, "Rigid random scene suspicious report write failed\n");
                }
                suspicious_report_written = true;
            }
            accumulator_seconds -= runtime.scene.config.fixed_dt_s;
            ++ticks_this_frame;
        }
        if (ticks_this_frame >= 8) {
            const double dropped_seconds = accumulator_seconds;
            ball_rigid_random_scene_feedback_observe_render(&runtime, ticks_this_frame, dropped_seconds);
            if (dropped_seconds > 0.0) {
                printf(
                    "random_scene_sdl_slowdown frame=%d ticks=%d dropped_time=%.6fs policy=bounded_catchup_drop_backlog\n",
                    runtime.frame_index,
                    ticks_this_frame,
                    dropped_seconds);
            }
            accumulator_seconds = 0.0;
        } else {
            ball_rigid_random_scene_feedback_observe_render(&runtime, ticks_this_frame, 0.0);
        }

        const Uint64 now_ms = SDL_GetTicks64();
        if (ticks_this_frame > 0 ||
            now_ms - last_title_update_ms >= BALL_RANDOM_SCENE_TITLE_UPDATE_MS) {
            (void)random_scene_update_window_title(
                window,
                &runtime,
                time_scale,
                paused,
                window_title,
                sizeof(window_title));
            last_title_update_ms = now_ms;
        }

        ball_bounce_sim_render_submit_random_scene(renderer, &runtime, &render_diagnostics);
    }

    printf(
        "random_scene_sdl_close profile=%s seed=0x%016llx material=%s restitution=%.3f friction=%.3f ccd_policy=%s time_scale=%.3f paused=%d frames=%d contacts=%d exact_attempts=%d exact_solves=%d exact_fallbacks=%d exact_misses=%d escaped_bodies=%d invalid_numbers=%d max_overlap=%.3fm slowdown_events=%d dropped_ticks=%d dropped_time=%.6fs\n",
        runtime.scene.config.profile_name,
        (unsigned long long)runtime.scene.config.seed,
        material_name,
        runtime.scene.config.restitution,
        runtime.scene.config.friction,
        exact_ccd_visual_policy ? "explicit_exact_ccd_comparison" : "contact_world_default",
        time_scale,
        paused ? 1 : 0,
        runtime.frame_index,
        runtime.total_contacts_solved,
        runtime.exact_ccd_attempt_frame_count,
        runtime.exact_ccd_solve_frame_count,
        runtime.exact_ccd_proxy_fallback_frame_count,
        runtime.exact_ccd_miss_frame_count,
        runtime.escaped_body_count,
        runtime.invalid_number_count,
        runtime.max_overlap_m,
        runtime.feedback_slowdown_event_count,
        runtime.feedback_dropped_tick_count,
        runtime.feedback_dropped_time_s);
    if (!random_scene_write_report(session_dir, &report_index, &runtime, "close")) {
        fprintf(stderr, "Rigid random scene close report write failed\n");
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
