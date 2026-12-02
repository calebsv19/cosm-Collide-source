#ifndef BALL_RIGID_IMPORTED_COMPOUND_PROFILES_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_PROFILES_3D_H

#include "physics/collision3d/collision_shapes_3d.h"

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DImportedCompoundMotionPlane {
    BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY = 0,
    BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_YZ = 1,
} BallRigid3DImportedCompoundMotionPlane;

typedef struct BallRigid3DImportedCompoundProfile {
    const char* name;
    const char* title;
    const char* dynamic_file;
    const char* static_file;
    BallCollisionVec3 position_m;
    BallCollisionVec3 velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    BallCollisionVec3 static_position_m;
    BallCollisionVec3 initial_rotation_axis;
    double initial_rotation_rad;
    double initial_clearance_m;
    double static_support_height_m;
    double restitution;
    double friction;
    double contact_tangent_damping_per_s;
    double contact_angular_damping_per_s;
    BallCollisionVec3 framing_target_m;
    double framing_padding_x_m;
    double framing_padding_y_m;
    double framing_padding_z_m;
    bool restore_dynamic_authoring_frame;
    bool restore_static_authoring_frame;
    bool constrain_motion_plane;
    bool gravity_enabled;
    bool expected_contact;
    bool allow_loop_reset;
    int frame_limit;
    BallRigid3DImportedCompoundMotionPlane motion_plane;
    int intended_angular_axis;
    int expected_first_angular_sign;
    size_t expected_first_dynamic_child;
    BallCollisionVec3 initial_tilt_axis;
    double initial_tilt_rad;
    bool require_non_collinear_support_patch;
} BallRigid3DImportedCompoundProfile;

const BallRigid3DImportedCompoundProfile*
ball_rigid3d_imported_compound_profile_find(const char* name);
size_t ball_rigid3d_imported_compound_profile_count(void);
const BallRigid3DImportedCompoundProfile*
ball_rigid3d_imported_compound_profile_at(size_t index);

#endif
