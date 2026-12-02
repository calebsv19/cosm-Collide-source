#ifndef BALL_BOUNCE_RIGID_GENERATED_PAIR_VISUAL_SCENE_2D_H
#define BALL_BOUNCE_RIGID_GENERATED_PAIR_VISUAL_SCENE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid2d/rigid_generated_pair_response_2d.h"

typedef struct BallRigidGeneratedPairVisualScene2D {
    const char* scene_name;
    const char* fixture_name;
    const char* source_fixture_name;
    const char* generated_fixture_name;
    const char* runtime_gate;
    const char* artifact_profile;
    const char* response_gate;
    int visible_body_count;
    int contact_marker_count;
    BallRigidGeneratedPairResponseSummary2D response;
    BallCollisionCompoundShape2D compound_shape;
    BallCollisionCompoundMassProperties2D compound_mass;
} BallRigidGeneratedPairVisualScene2D;

bool ball_rigid_generated_pair_visual_scene_init(
    const char* scene_name,
    BallRigidGeneratedPairVisualScene2D* out_scene);

bool ball_rigid_generated_pair_visual_scene_write_summary(
    const BallRigidGeneratedPairVisualScene2D* scene,
    char* buffer,
    size_t buffer_size);

#endif
