#ifndef BALL_BOUNCE_COLLISION_CONTACTS_3D_H
#define BALL_BOUNCE_COLLISION_CONTACTS_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_manifold_3d.h"

typedef struct BallSpherePlaneContactInput3D {
    int sphere_body_id;
    int plane_body_id;
    BallCollisionShape3D sphere_shape;
    BallCollisionShape3D plane_shape;
    BallCollisionVec3 sphere_center_m;
    double signed_distance_m;
    double penetration_depth_m;
} BallSpherePlaneContactInput3D;

typedef struct BallSphereSphereContactInput3D {
    int body_a_id;
    int body_b_id;
    BallCollisionShape3D shape_a;
    BallCollisionShape3D shape_b;
    BallCollisionVec3 center_a_m;
    BallCollisionVec3 center_b_m;
    double center_distance_m;
    double combined_radius_m;
    double penetration_depth_m;
} BallSphereSphereContactInput3D;

typedef struct BallSphereBoxContactInput3D {
    int sphere_body_id;
    int box_body_id;
    BallCollisionShape3D sphere_shape;
    BallCollisionShape3D box_shape;
    BallCollisionVec3 sphere_center_m;
    BallCollisionVec3 box_center_m;
    BallCollisionVec3 closest_point_m;
    double closest_distance_m;
    double penetration_depth_m;
} BallSphereBoxContactInput3D;

typedef struct BallCollisionContactGenerationSummary3D {
    const char* profile_name;
    int candidate_pairs;
    int contacts;
    int analytic_sphere_plane_contacts;
    int analytic_sphere_sphere_contacts;
    int unsupported_pairs;
    int max_manifold_points;
    int solver_deferred;
    int random_scene_deferred;
    int sdl_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallSpherePlaneContactInput3D sphere_plane_input;
    BallContactManifold3D sphere_plane_manifold;
    BallSphereSphereContactInput3D sphere_sphere_input;
    BallContactManifold3D sphere_sphere_manifold;
    BallContactManifold3D selected_manifold;
} BallCollisionContactGenerationSummary3D;

bool ball_contact_sphere_plane_3d(
    int sphere_body_id,
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    int plane_body_id,
    const BallCollisionShape3D* plane_shape,
    BallContactManifold3D* out_manifold);

bool ball_contact_sphere_sphere_3d(
    int body_a_id,
    const BallCollisionShape3D* shape_a,
    BallCollisionVec3 center_a_m,
    int body_b_id,
    const BallCollisionShape3D* shape_b,
    BallCollisionVec3 center_b_m,
    BallContactManifold3D* out_manifold);

bool ball_contact_sphere_box_3d(
    int sphere_body_id,
    const BallCollisionShape3D* sphere_shape,
    BallCollisionVec3 sphere_center_m,
    int box_body_id,
    const BallCollisionShape3D* box_shape,
    BallCollisionVec3 box_center_m,
    BallContactManifold3D* out_manifold);

bool ball_collision_contact_generation_summary_3d_init(
    const char* profile_name,
    BallCollisionContactGenerationSummary3D* out_summary);

bool ball_collision_contact_generation_summary_3d_write(
    const BallCollisionContactGenerationSummary3D* summary,
    char* buffer,
    size_t buffer_size);

#endif
