#ifndef BALL_BOUNCE_RIGID_RUNTIME_2D_H
#define BALL_BOUNCE_RIGID_RUNTIME_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_contacts_2d.h"
#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"
#include "physics/rigid2d/rigid_world_2d.h"

enum {
    BALL_RIGID_RUNTIME_BODY_BOX = 500,
    BALL_RIGID_RUNTIME_BODY_POLYGON = 501,
    BALL_RIGID_RUNTIME_BODY_COMPOUND = 502,
    BALL_RIGID_RUNTIME_BODY_WALL_BASE = 1000
};

#define BALL_RIGID_RUNTIME_BOX_HALF_WIDTH_M 0.45
#define BALL_RIGID_RUNTIME_BOX_HALF_HEIGHT_M 0.25
#define BALL_RIGID_RUNTIME_POLYGON_VERTEX_COUNT 5
#define BALL_RIGID_RUNTIME_MAX_CONTACTS BALL_COMPOUND_ROOM_MAX_CONTACTS

typedef enum BallRigidRuntimeRenderMode {
    BALL_RIGID_RUNTIME_RENDER_OFF = 0,
    BALL_RIGID_RUNTIME_RENDER_BOX = 1,
    BALL_RIGID_RUNTIME_RENDER_POLYGON = 2,
    BALL_RIGID_RUNTIME_RENDER_COMPOUND = 3
} BallRigidRuntimeRenderMode;

struct WorldState;

typedef struct BallRigidRuntime2D {
    const char* gate_name;
    const char* mutation_owner;
    double room_width_m;
    double room_height_m;
    double gravity_y_mps2;
    double linear_drag_per_second;
    BallRigidWorld2D world;
    bool has_compound_body;
    BallCollisionCompoundShape2D compound_shape;
    BallCollisionCompoundMassProperties2D compound_mass_properties;
    BallCollisionVec2 compound_position_m;
    BallCollisionVec2 compound_velocity_mps;
    double compound_angle_rad;
    double compound_angular_velocity_radps;
    BallRigidBodyMaterial2D compound_material;
} BallRigidRuntime2D;

typedef struct BallRigidRuntimeContactSummary2D {
    int total_count;
    int wall_counts[BALL_ROOM_WALL_COUNT];
    BallContactManifold2D contacts[BALL_RIGID_RUNTIME_MAX_CONTACTS];
} BallRigidRuntimeContactSummary2D;

typedef struct BallRigidRuntimeSolveSummary2D {
    int contact_count;
    int solved_contact_index;
    int body_a_id;
    int body_b_id;
    BallCollisionVec2 pre_position_m;
    BallCollisionVec2 pre_velocity_mps;
    BallCollisionVec2 post_position_m;
    BallCollisionVec2 post_velocity_mps;
    BallContactManifold2D contact;
    BallRigidSolverResult2D solver_result;
} BallRigidRuntimeSolveSummary2D;

typedef struct BallRigidRuntimeAngularSolveSummary2D {
    const char* body_label;
    int contact_count;
    int solved_contact_index;
    int body_a_id;
    int body_b_id;
    BallCollisionVec2 pre_position_m;
    BallCollisionVec2 pre_velocity_mps;
    double pre_angle_rad;
    double pre_angular_velocity_radps;
    BallCollisionVec2 post_position_m;
    BallCollisionVec2 post_velocity_mps;
    double post_angle_rad;
    double post_angular_velocity_radps;
    BallContactManifold2D contact;
    BallRigidSolverAngularResult2D solver_result;
} BallRigidRuntimeAngularSolveSummary2D;

typedef struct BallRigidRuntimeFrictionSolveSummary2D {
    const char* body_label;
    int contact_count;
    int solved_contact_index;
    int body_a_id;
    int body_b_id;
    BallCollisionVec2 pre_position_m;
    BallCollisionVec2 pre_velocity_mps;
    double pre_angle_rad;
    double pre_angular_velocity_radps;
    BallCollisionVec2 post_position_m;
    BallCollisionVec2 post_velocity_mps;
    double post_angle_rad;
    double post_angular_velocity_radps;
    BallContactManifold2D contact;
    BallRigidSolverFrictionResult2D solver_result;
} BallRigidRuntimeFrictionSolveSummary2D;

typedef struct BallRigidRuntimeCompoundFrictionSolveSummary2D {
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
} BallRigidRuntimeCompoundFrictionSolveSummary2D;

bool ball_rigid_runtime_init_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source);
bool ball_rigid_runtime_init_polygon_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source);
bool ball_rigid_runtime_init_compound_from_world_state(
    BallRigidRuntime2D* runtime,
    const struct WorldState* source);

bool ball_rigid_runtime_validate(const BallRigidRuntime2D* runtime);
bool ball_rigid_runtime_set_box_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps);
bool ball_rigid_runtime_set_box_angular_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps);
bool ball_rigid_runtime_set_polygon_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps);
bool ball_rigid_runtime_set_compound_kinematics(
    BallRigidRuntime2D* runtime,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double angle_rad,
    double angular_velocity_radps);
const BallCollisionVec2* ball_rigid_runtime_polygon_fixture_vertices(int* out_vertex_count);
bool ball_rigid_runtime_generate_contacts(
    const BallRigidRuntime2D* runtime,
    BallRigidRuntimeContactSummary2D* out_summary);
bool ball_rigid_runtime_generate_compound_contacts(
    const BallRigidRuntime2D* runtime,
    BallCompoundRoomContactSummary2D* out_summary);
bool ball_rigid_runtime_apply_first_contact_response(
    BallRigidRuntime2D* runtime,
    BallRigidRuntimeSolveSummary2D* out_summary);
bool ball_rigid_runtime_apply_first_contact_angular_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeAngularSolveSummary2D* out_summary);
bool ball_rigid_runtime_apply_first_contact_friction_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeFrictionSolveSummary2D* out_summary);
bool ball_rigid_runtime_apply_first_compound_contact_friction_response(
    BallRigidRuntime2D* runtime,
    double dt_seconds,
    BallRigidRuntimeCompoundFrictionSolveSummary2D* out_summary);

const char* ball_rigid_runtime_render_mode_name(int render_mode);
int ball_rigid_runtime_parse_render_mode(const char* value, int* out_render_mode);

bool ball_rigid_runtime_write_summary(
    const BallRigidRuntime2D* runtime,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_runtime_write_solve_summary(
    const BallRigidRuntimeSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_runtime_write_angular_solve_summary(
    const BallRigidRuntimeAngularSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_runtime_write_friction_solve_summary(
    const BallRigidRuntimeFrictionSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_runtime_write_compound_friction_solve_summary(
    const BallRigidRuntimeCompoundFrictionSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
