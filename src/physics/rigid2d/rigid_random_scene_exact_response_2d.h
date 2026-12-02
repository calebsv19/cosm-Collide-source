#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_EXACT_RESPONSE_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_EXACT_RESPONSE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

typedef struct BallRigidRandomSceneExactResponseHardening2D {
    int normal_reoriented;
    double original_normal_speed_mps;
    double hardened_normal_speed_mps;
    double closing_speed_mps;
} BallRigidRandomSceneExactResponseHardening2D;

typedef struct BallRigidRandomSceneGlancingResponseSummary2D {
    int fixture_ready;
    int raw_contact_count;
    int raw_impulse_applied;
    int hardened_impulse_applied;
    int normal_reoriented;
    double raw_normal_speed_mps;
    double hardened_normal_speed_mps;
    double closing_speed_mps;
    double raw_impulse_kg_mps;
    double hardened_impulse_kg_mps;
    double raw_post_overlap_m;
    double hardened_post_overlap_m;
    double overlap_reduction_m;
    int regression_fixture_count;
    int regression_ready_count;
    int regression_reoriented_count;
    int regression_impulse_stronger_count;
    int regression_overlap_nonworse_count;
    double regression_min_impulse_gain;
    double regression_max_overlap_regression_m;
    int wall_slide_fixture_count;
    int wall_slide_ready_count;
    int wall_slide_normal_reoriented_count;
    int wall_slide_tangent_preserved_count;
    int wall_slide_overlap_nonworse_count;
    double wall_slide_max_tangent_delta_mps;
    double wall_slide_max_overlap_regression_m;
    int wall_corner_fixture_count;
    int wall_corner_ready_count;
    int wall_corner_contact_count;
    int wall_corner_normal_reoriented_count;
    int wall_corner_resolved_count;
    double wall_corner_max_post_closing_speed_mps;
    int rotated_wall_support_fixture_count;
    int rotated_wall_support_ready_count;
    int rotated_wall_support_floor_contact_count;
    int rotated_wall_support_vertex_bound_count;
    int rotated_wall_support_angular_damped_count;
    double rotated_wall_support_max_floor_violation_m;
    double rotated_wall_support_max_angular_speed_after_radps;
    int resting_pair_fixture_count;
    int resting_pair_ready_count;
    int resting_pair_inelastic_count;
    int resting_pair_overlap_reduced_count;
    int resting_pair_angular_damped_count;
    double resting_pair_max_post_overlap_m;
    double resting_pair_max_impulse_kg_mps;
} BallRigidRandomSceneGlancingResponseSummary2D;

bool ball_rigid_random_scene_exact_harden_staged_manifold(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallContactManifold2D* manifold,
    BallRigidRandomSceneExactResponseHardening2D* out_hardening);

bool ball_rigid_random_scene_glancing_response_summary_init(
    BallRigidRandomSceneGlancingResponseSummary2D* out_summary);

bool ball_rigid_random_scene_glancing_response_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_glancing_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_wall_slide_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_wall_corner_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_rotated_wall_support_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_random_scene_resting_pair_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
