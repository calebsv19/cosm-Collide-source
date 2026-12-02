#ifndef BALL_BOUNCE_RIGID_GENERATED_PAIR_RESPONSE_2D_H
#define BALL_BOUNCE_RIGID_GENERATED_PAIR_RESPONSE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/collision2d/collision_mask_decompose_2d.h"
#include "physics/collision2d/collision_mask_fixture_2d.h"
#include "physics/rigid2d/rigid_pair_response_2d.h"

typedef struct BallRigidGeneratedPairBodyState2D {
    int body_id;
    const char* role;
    const char* shape_kind;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    double angle_rad;
    double angular_velocity_radps;
    double half_width_m;
    double half_height_m;
    double mass_kg;
    double inverse_mass;
    double inertia_kg_m2;
    double inverse_inertia;
    BallCollisionVec2 local_center_of_mass_m;
    BallCollisionAabb2D local_aabb;
} BallRigidGeneratedPairBodyState2D;

typedef struct BallRigidGeneratedPairFixtureSummary2D {
    const char* set_name;
    const char* fixture_name;
    const char* source_fixture_name;
    const char* generated_fixture_name;
    double density_kg_per_m2;
    double restitution;
    double friction;
    double positional_correction_percent;
    BallCollisionMaskFixture2D source_fixture;
    BallCollisionMaskDecomposition2D decomposition;
    BallCollisionCompoundShape2D compound_shape;
    BallCollisionCompoundMassProperties2D compound_mass;
    BallRigidGeneratedPairBodyState2D body_a;
    BallRigidGeneratedPairBodyState2D body_b;
    BallRigidPairResponseTolerances2D tolerances;
} BallRigidGeneratedPairFixtureSummary2D;

typedef struct BallRigidGeneratedPairContactSummary2D {
    BallRigidGeneratedPairFixtureSummary2D fixture_summary;
    int selected_part_index;
    BallCollisionShapeKind2D selected_part_shape_kind;
    BallCollisionVec2 contact_pose_body_a_position_m;
    BallCollisionVec2 contact_pose_body_b_position_m;
    double contact_pose_body_a_angle_rad;
    double contact_pose_body_b_angle_rad;
    int contact_count;
    BallContactManifold2D contact;
} BallRigidGeneratedPairContactSummary2D;

typedef struct BallRigidGeneratedPairResponseSummary2D {
    BallRigidGeneratedPairContactSummary2D contact_summary;
    BallRigidSolverConfig2D solver_config;
    BallRigidPairResponseTolerances2D tolerances;
    BallRigidBody2D body_a_pre;
    BallRigidBody2D body_b_pre;
    BallRigidBody2D body_a_post;
    BallRigidBody2D body_b_post;
    BallRigidSolverResult2D solver_result;
    BallCollisionVec2 linear_momentum_pre_kg_mps;
    BallCollisionVec2 linear_momentum_post_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_pre_kg_m2ps;
    double angular_momentum_post_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_pre_j;
    double kinetic_energy_post_j;
    double kinetic_energy_ratio;
    double normal_speed_after_mps;
    double restitution_measured;
    double post_separation_m;
    bool penetration_reduced;
    bool separating_velocity;
    bool linear_momentum_within_tolerance;
    bool angular_momentum_within_tolerance;
    bool kinetic_energy_within_tolerance;
} BallRigidGeneratedPairResponseSummary2D;

enum {
    BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX = 3
};

typedef struct BallRigidGeneratedPairCuratedResponseSummary2D {
    const char* set_name;
    int response_count;
    BallRigidGeneratedPairResponseSummary2D responses[BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX];
} BallRigidGeneratedPairCuratedResponseSummary2D;

typedef struct BallRigidGeneratedPairCuratedContactSummary2D {
    const char* set_name;
    int contact_summary_count;
    BallRigidGeneratedPairContactSummary2D contacts[BALL_RIGID_GENERATED_PAIR_CURATED_RESPONSE_MAX];
} BallRigidGeneratedPairCuratedContactSummary2D;

bool ball_rigid_generated_pair_fixture_summary_init(
    const char* set_name,
    BallRigidGeneratedPairFixtureSummary2D* out_summary);
bool ball_rigid_generated_pair_fixture_write_summary(
    const BallRigidGeneratedPairFixtureSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_generated_pair_contact_summary_init(
    const char* set_name,
    BallRigidGeneratedPairContactSummary2D* out_summary);
bool ball_rigid_generated_pair_contact_write_summary(
    const BallRigidGeneratedPairContactSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_generated_pair_curated_contact_summary_init(
    const char* set_name,
    BallRigidGeneratedPairCuratedContactSummary2D* out_summary);
bool ball_rigid_generated_pair_curated_contact_write_summary(
    const BallRigidGeneratedPairCuratedContactSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_generated_pair_response_summary_init(
    const char* set_name,
    BallRigidGeneratedPairResponseSummary2D* out_summary);
bool ball_rigid_generated_pair_response_write_summary(
    const BallRigidGeneratedPairResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_generated_pair_curated_response_summary_init(
    const char* set_name,
    BallRigidGeneratedPairCuratedResponseSummary2D* out_summary);
bool ball_rigid_generated_pair_curated_response_write_summary(
    const BallRigidGeneratedPairCuratedResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
