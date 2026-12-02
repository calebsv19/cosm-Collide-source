#ifndef BALL_BOUNCE_RIGID_MASK_RUNTIME_2D_H
#define BALL_BOUNCE_RIGID_MASK_RUNTIME_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_contacts_2d.h"
#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_shapes_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

enum {
    BALL_RIGID_MASK_RUNTIME_BODY_COMPOUND = 503,
    BALL_RIGID_MASK_RUNTIME_BODY_WALL_BASE = 1000
};

typedef struct BallRigidMaskRuntime2D {
    const char* gate_name;
    const char* mutation_owner;
    const char* source_fixture_name;
    const char* generated_fixture_name;
    double room_width_m;
    double room_height_m;
    double gravity_y_mps2;
    double linear_drag_per_second;
    BallCollisionCompoundShape2D compound_shape;
    BallCollisionCompoundMassProperties2D compound_mass_properties;
    BallCollisionVec2 compound_position_m;
    BallCollisionVec2 compound_velocity_mps;
    double compound_angle_rad;
    double compound_angular_velocity_radps;
    BallRigidBodyMaterial2D compound_material;
    BallRigidBodyMaterial2D wall_material;
} BallRigidMaskRuntime2D;

typedef struct BallRigidMaskRuntimeResponseSummary2D {
    int contact_count;
    int solved_contact_index;
    int solved_part_index;
    BallCollisionShapeKind2D solved_part_shape_kind;
    int body_a_id;
    int body_b_id;
    BallCollisionVec2 pre_position_m;
    BallCollisionVec2 pre_center_of_mass_m;
    BallCollisionVec2 pre_velocity_mps;
    double pre_angle_rad;
    double pre_angular_velocity_radps;
    BallCollisionVec2 post_position_m;
    BallCollisionVec2 post_center_of_mass_m;
    BallCollisionVec2 post_velocity_mps;
    double post_angle_rad;
    double post_angular_velocity_radps;
    BallCompoundRoomContactRecord2D contact_record;
    BallRigidSolverFrictionResult2D solver_result;
} BallRigidMaskRuntimeResponseSummary2D;

bool ball_rigid_mask_runtime_init(
    BallRigidMaskRuntime2D* runtime,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping);
bool ball_rigid_mask_runtime_init_named(
    BallRigidMaskRuntime2D* runtime,
    const char* source_fixture_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping);
bool ball_rigid_mask_runtime_set_contact_fixture(BallRigidMaskRuntime2D* runtime);
bool ball_rigid_mask_runtime_generate_contacts(
    const BallRigidMaskRuntime2D* runtime,
    BallCompoundRoomContactSummary2D* out_summary);
bool ball_rigid_mask_runtime_apply_first_contact_response(
    BallRigidMaskRuntime2D* runtime,
    double dt_seconds,
    BallRigidMaskRuntimeResponseSummary2D* out_summary);
bool ball_rigid_mask_runtime_write_summary(
    const BallRigidMaskRuntime2D* runtime,
    const BallCompoundRoomContactSummary2D* contacts,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_mask_runtime_write_response_summary(
    const BallRigidMaskRuntimeResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_mask_runtime_write_curated_contact_summary(
    const char* set_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_mask_runtime_write_curated_response_summary(
    const char* set_name,
    double room_width_m,
    double room_height_m,
    double gravity_y_mps2,
    double linear_drag_per_second,
    double restitution,
    double wall_tangent_damping,
    double pair_tangent_damping,
    double dt_seconds,
    char* buffer,
    size_t buffer_size);

#endif
