#ifndef BALL_BOUNCE_RIGID_PAIR_VISUAL_SCENE_2D_H
#define BALL_BOUNCE_RIGID_PAIR_VISUAL_SCENE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/rigid2d/rigid_pair_response_2d.h"

enum {
    BALL_RIGID_PAIR_VISUAL_SCENE_CONTACT_MARKER_MAX = BALL_CONTACT_MAX_POINTS_2D
};

typedef struct BallRigidPairVisualScene2D {
    const char* scene_name;
    const char* fixture_name;
    const char* runtime_gate;
    const char* artifact_profile;
    const char* response_gate_set;
    int visible_body_count;
    int contact_marker_count;
    BallRigidPairCompoundResponseSummary2D compound_response;
    BallCollisionCompoundShape2D compound_shape;
} BallRigidPairVisualScene2D;

bool ball_rigid_pair_visual_scene_init(
    const char* scene_name,
    BallRigidPairVisualScene2D* out_scene);

bool ball_rigid_pair_visual_scene_write_summary(
    const BallRigidPairVisualScene2D* scene,
    char* buffer,
    size_t buffer_size);

#endif
