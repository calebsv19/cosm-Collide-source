#ifndef BALL_BOUNCE_RIGID_GENERATED_PAIR_INTERNAL_2D_H
#define BALL_BOUNCE_RIGID_GENERATED_PAIR_INTERNAL_2D_H

#include "physics/rigid2d/rigid_generated_pair_response_2d.h"

typedef struct BallRigidGeneratedPairDescriptor2D {
    const char* fixture_name;
    const char* source_fixture_name;
    const char* generated_fixture_name;
    int body_a_id;
    int body_b_id;
    int selected_part_index;
} BallRigidGeneratedPairDescriptor2D;

const char* ball_rigid_generated_pair_set_name(void);
int ball_rigid_generated_pair_descriptor_count(void);
const BallRigidGeneratedPairDescriptor2D* ball_rigid_generated_pair_descriptor_at(int index);

bool ball_rigid_generated_pair_fixture_summary_valid(
    const BallRigidGeneratedPairFixtureSummary2D* summary);
bool ball_rigid_generated_pair_fixture_summary_init_descriptor(
    const char* set_name,
    const BallRigidGeneratedPairDescriptor2D* descriptor,
    BallRigidGeneratedPairFixtureSummary2D* out_summary);

#endif
