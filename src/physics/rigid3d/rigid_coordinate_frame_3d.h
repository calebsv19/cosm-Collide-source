#ifndef BALL_RIGID_COORDINATE_FRAME_3D_H
#define BALL_RIGID_COORDINATE_FRAME_3D_H

#include "physics/collision3d/collision_polyhedron_mass_3d.h"
#include "physics/collision3d/collision_convex_asset_principal_3d.h"
#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"

#include <stdbool.h>

#define BALL_RIGID_COORDINATE_SYSTEM_3D \
    "right_handed_z_up_meters"

BallCollisionVec3 ball_rigid_coordinate_y_up_to_z_up_vec_3d(
    BallCollisionVec3 value);
BallCollisionVec3 ball_rigid_coordinate_z_up_to_y_up_vec_3d(
    BallCollisionVec3 value);
bool ball_rigid_coordinate_y_up_to_z_up_quat_3d(
    BallCollisionQuat3D value, BallCollisionQuat3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_principal_orientation_3d(
    BallCollisionQuat3D value,
    const BallCollisionPrincipalFrame3D* legacy_frame,
    const BallCollisionPrincipalFrame3D* z_up_frame,
    BallCollisionQuat3D* output);
bool ball_rigid_coordinate_z_up_to_y_up_quat_3d(
    BallCollisionQuat3D value, BallCollisionQuat3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_mat3_3d(
    BallCollisionMat3D value, BallCollisionMat3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_aabb_3d(
    BallCollisionAabb3D value, BallCollisionAabb3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_shape_3d(
    const BallCollisionShape3D* value, BallCollisionShape3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_body_3d(
    const BallRigidBody3D* value, BallRigidBody3D* output);
bool ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
    BallCollisionConvexAsset3D* parts, size_t part_count,
    BallCollisionCompoundAsset3D* compound);
bool ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(
    BallCollisionRepresentationArtifact3D* artifact);

#endif
