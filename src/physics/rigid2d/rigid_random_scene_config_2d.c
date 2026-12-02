// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_2d.h"

#include "physics/rigid2d/rigid_random_scene_internal_2d.h"

#include <ctype.h>

BallRigidRandomSceneConfig2D ball_rigid_random_scene_config_default(void) {
    BallRigidRandomSceneConfig2D config = {
        .seed = BALL_RIGID_RANDOM_SCENE_DEFAULT_SEED,
        .profile_name = BALL_RIGID_RANDOM_SCENE_DEFAULT_PROFILE,
        .body_count_min = 5,
        .body_count_max = 7,
        .room_width_m = 8.0,
        .room_height_m = 5.5,
        .gravity_y_mps2 = -9.800,
        .fixed_dt_s = 1.0 / 60.0,
        .density_kg_per_m2 = 1.0,
        .restitution = 1.0,
        .friction = 0.0,
    };
    return config;
}

const char* ball_rigid_random_scene_default_profile_name(void) {
    return BALL_RIGID_RANDOM_SCENE_DEFAULT_PROFILE;
}

uint64_t ball_rigid_random_scene_default_seed(void) {
    return BALL_RIGID_RANDOM_SCENE_DEFAULT_SEED;
}

bool ball_rigid_random_scene_parse_seed(const char* text, uint64_t* out_seed) {
    if (text == NULL || text[0] == '\0' || out_seed == NULL) {
        return false;
    }

    uint64_t value = 0;
    int base = 10;
    size_t i = 0;
    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        base = 16;
        i = 2;
        if (text[i] == '\0') {
            return false;
        }
    }

    for (; text[i] != '\0'; ++i) {
        unsigned int digit = 0;
        if (isdigit((unsigned char)text[i])) {
            digit = (unsigned int)(text[i] - '0');
        } else if (base == 16 && text[i] >= 'a' && text[i] <= 'f') {
            digit = 10u + (unsigned int)(text[i] - 'a');
        } else if (base == 16 && text[i] >= 'A' && text[i] <= 'F') {
            digit = 10u + (unsigned int)(text[i] - 'A');
        } else {
            return false;
        }
        if (digit >= (unsigned int)base) {
            return false;
        }
        const uint64_t max_before_mul = UINT64_MAX / (uint64_t)base;
        if (value > max_before_mul) {
            return false;
        }
        value *= (uint64_t)base;
        if (value > UINT64_MAX - (uint64_t)digit) {
            return false;
        }
        value += (uint64_t)digit;
    }

    *out_seed = value;
    return true;
}
