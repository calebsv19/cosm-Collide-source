#ifndef BALL_BOUNCE_RIGID_CONTACT_WORLD_3D_H
#define BALL_BOUNCE_RIGID_CONTACT_WORLD_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_contacts_3d.h"
#include "physics/collision3d/collision_manifold_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"

typedef struct BallRigid3DFoundationSummary {
    const char* profile_name;
    int collision3d_ready;
    int rigid3d_ready;
    int contact_world3d_boundary_ready;
    int body_count;
    int shape_count;
    int max_manifold_points;
    int contact_generation_deferred;
    int solver_deferred;
    int random_scene_deferred;
    int sdl_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D sphere_body;
    BallRigidBody3D box_body;
    BallCollisionShape3D plane_shape;
    BallContactManifold3D sample_manifold;
} BallRigid3DFoundationSummary;

typedef struct BallRigid3DContactWorldSummary {
    const char* profile_name;
    const char* mode_name;
    int phase_shape_validation;
    int phase_contact_generation;
    int phase_manifold_preservation;
    int phase_solver_deferred;
    int phase_runtime_readback;
    int candidate_pairs;
    int contacts;
    int contact_source_analytic_sphere_plane;
    int contact_source_analytic_sphere_sphere;
    int contact_source_unsupported;
    int manifold_point_count;
    int max_manifold_points;
    int solver_ready_points;
    int solver_prepared_points;
    int solver_deferred;
    int random_scene_deferred;
    int sdl_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallCollisionContactGenerationSummary3D contact_generation;
    BallContactManifold3D selected_manifold;
} BallRigid3DContactWorldSummary;

bool ball_rigid3d_foundation_summary_init(
    const char* profile_name,
    BallRigid3DFoundationSummary* out_summary);

bool ball_rigid3d_foundation_summary_write(
    const BallRigid3DFoundationSummary* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid3d_contact_world_summary_init(
    const char* profile_name,
    BallRigid3DContactWorldSummary* out_summary);

bool ball_rigid3d_contact_world_summary_write(
    const BallRigid3DContactWorldSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
