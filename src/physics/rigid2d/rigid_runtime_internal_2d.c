// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_runtime_internal_2d.h"

int ball_rigid_runtime_dynamic_body_id(const BallRigidRuntime2D* runtime) {
    bool has_box = false;
    bool has_polygon = false;
    if (runtime == NULL) {
        return -1;
    }

    for (int i = 0; i < runtime->world.body_count; ++i) {
        if (runtime->world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_BOX) {
            has_box = true;
        } else if (runtime->world.bodies[i].id == BALL_RIGID_RUNTIME_BODY_POLYGON) {
            has_polygon = true;
        }
    }

    if (has_box && has_polygon) {
        return -1;
    }
    if (has_box) {
        return BALL_RIGID_RUNTIME_BODY_BOX;
    }
    if (has_polygon) {
        return BALL_RIGID_RUNTIME_BODY_POLYGON;
    }
    return -1;
}

const char* ball_rigid_runtime_body_label(int body_id) {
    switch (body_id) {
        case BALL_RIGID_RUNTIME_BODY_POLYGON:
            return "polygon";
        case BALL_RIGID_RUNTIME_BODY_BOX:
        default:
            return "box";
    }
}
