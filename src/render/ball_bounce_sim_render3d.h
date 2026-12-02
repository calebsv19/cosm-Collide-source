#ifndef BALL_BOUNCE_SIM_RENDER3D_H
#define BALL_BOUNCE_SIM_RENDER3D_H

#include <stdbool.h>
#include <stddef.h>

#include <SDL2/SDL.h>

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_box_box_dynamic_runtime_3d.h"
#include "physics/rigid3d/rigid_box_static_convex_runtime_3d.h"
#include "physics/rigid3d/rigid_convex_pair_runtime_3d.h"
#include "physics/rigid3d/rigid_convex_world_runtime_3d.h"
#include "physics/rigid3d/rigid_obb_body_set_3d.h"
#include "physics/rigid3d/rigid_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_contact_solver_3d.h"
#include "physics/rigid3d/rigid_mixed_shape_runtime_3d.h"
#include "physics/rigid3d/rigid_multi_sphere_runtime_3d.h"
#include "physics/rigid3d/rigid_runtime_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_rotating_box_runtime_3d.h"

typedef struct BallRender3DProjectedPoint {
    int x_px;
    int y_px;
} BallRender3DProjectedPoint;


typedef struct BallRender3DViewSummary {
    const char* profile_name;
    const char* mode_name;
    int z_up_coordinates;
    int window_width_px;
    int window_height_px;
    int margin_px;
    double room_width_m;
    double room_height_m;
    double room_depth_m;
    BallRender3DProjectedPoint screen_center_px;
    BallCollisionVec3 room_min_m;
    BallCollisionVec3 room_max_m;
    double axis_x_screen_x;
    double axis_x_screen_y;
    double axis_y_screen_x;
    double axis_y_screen_y;
    double axis_z_screen_x;
    double axis_z_screen_y;
    double raw_center_x;
    double raw_center_y;
    double pixels_per_meter;
    int projected_min_x_px;
    int projected_min_y_px;
    int projected_max_x_px;
    int projected_max_y_px;
    int corner_count;
    int edge_count;
    int floor_grid_lines;
    int axis_lines;
    int orthographic_parallel;
    int perspective_enabled;
    int wireframe_only;
    int physics_step_deferred;
    int solver_attach_deferred;
    int random_scene_deferred;
    int sdl_default_unchanged;
    int runtime_2d_unchanged;
} BallRender3DViewSummary;

void ball_bounce_sim_render3d_submit_box_static_convex_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoxStaticConvexRuntimeState* state);
void ball_bounce_sim_render3d_submit_convex_pair_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DConvexPairRuntimeState* state);
void ball_bounce_sim_render3d_submit_convex_world_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DConvexWorldRuntimeState* state);
void ball_bounce_sim_render3d_draw_box_static_convex_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DBoxStaticConvexRuntimeState* state);
void ball_bounce_sim_render3d_draw_convex_pair_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DConvexPairRuntimeState* state);
void ball_bounce_sim_render3d_draw_convex_world_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DConvexWorldRuntimeState* state);

typedef struct BallRender3DFixtureSummary {
    const char* profile_name;
    const char* mode_name;
    BallRender3DViewSummary view;
    BallRigid3DSolverResponseSummary solver;
    int attached_solver_fixture;
    int solver_source_reused;
    int physics_step_deferred;
    int random_scene_deferred;
    int default_runtime_unchanged;
    int runtime_2d_unchanged;
    int wireframe_only;
    int sphere_wire_segments;
    int sphere_axis_rings;
    int plane_patch_corners;
    int plane_wire_edges;
    int contact_marker_segments;
    int normal_line_segments;
    double sphere_radius_m;
    double plane_y_m;
    double normal_length_m;
    BallCollisionVec3 sphere_center_m;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 contact_normal;
    BallCollisionVec3 normal_end_m;
    BallRender3DProjectedPoint sphere_center_px;
    BallRender3DProjectedPoint contact_point_px;
    BallRender3DProjectedPoint normal_end_px;
} BallRender3DFixtureSummary;

typedef struct BallRender3DRuntimeBoxSample {
    int frame;
    BallCollisionVec3 position_m;
    BallCollisionVec3 velocity_mps;
    BallRender3DProjectedPoint screen_center_px;
} BallRender3DRuntimeBoxSample;

typedef struct BallRender3DRuntimeBoxSummary {
    const char* profile_name;
    const char* mode_name;
    BallRender3DViewSummary view;
    BallRigid3DBoundedBoxRuntimeSummary runtime;
    int dynamic_runtime_attached;
    int sdl_opt_in_ready;
    int default_runtime_unchanged;
    int runtime_2d_unchanged;
    int sample_count;
    int sphere_wire_segments;
    int sphere_axis_rings;
    BallRender3DRuntimeBoxSample samples[4];
} BallRender3DRuntimeBoxSummary;

typedef struct BallRender3DTwoSphereViewSummary {
    const char* profile_name;
    const char* mode_name;
    BallRender3DViewSummary view;
    BallRigid3DTwoSphereResponseSummary response;
    int sdl_opt_in_ready;
    int default_runtime_unchanged;
    int runtime_2d_unchanged;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int shared_api_deferred;
    int sphere_wire_segments;
    int sphere_axis_rings;
    int contact_marker_segments;
    int normal_line_segments;
    int velocity_lines;
    double normal_length_m;
    double velocity_arrow_length_s;
    double sphere_radius_m;
    BallCollisionVec3 sphere_a_center_m;
    BallCollisionVec3 sphere_b_center_m;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 contact_normal;
    BallCollisionVec3 normal_end_m;
    BallCollisionVec3 body_a_velocity_after_end_m;
    BallCollisionVec3 body_b_velocity_after_end_m;
    BallRender3DProjectedPoint sphere_a_center_px;
    BallRender3DProjectedPoint sphere_b_center_px;
    BallRender3DProjectedPoint contact_point_px;
    BallRender3DProjectedPoint normal_end_px;
    BallRender3DProjectedPoint body_a_velocity_after_end_px;
    BallRender3DProjectedPoint body_b_velocity_after_end_px;
} BallRender3DTwoSphereViewSummary;

bool ball_render3d_view_summary_native_z_up_init(BallCollisionVec3 min_m, BallCollisionVec3 max_m, BallRender3DViewSummary* out);
bool ball_render3d_view_summary_init(const char* profile_name, BallRender3DViewSummary* out_summary);
bool ball_render3d_view_summary_resize(BallRender3DViewSummary* summary,
                                      int window_width_px,
                                      int window_height_px);
bool ball_render3d_view_summary_write(
    const BallRender3DViewSummary* summary,
    char* buffer,
    size_t buffer_size);
bool ball_render3d_fixture_summary_init(const char* profile_name, BallRender3DFixtureSummary* out_summary);
bool ball_render3d_fixture_summary_write(
    const BallRender3DFixtureSummary* summary,
    char* buffer,
    size_t buffer_size);
bool ball_render3d_runtime_box_summary_init(const char* profile_name, BallRender3DRuntimeBoxSummary* out_summary);
bool ball_render3d_runtime_box_summary_write(
    const BallRender3DRuntimeBoxSummary* summary,
    char* buffer,
    size_t buffer_size);
bool ball_render3d_two_sphere_view_summary_init(
    const char* profile_name,
    BallRender3DTwoSphereViewSummary* out_summary);
bool ball_render3d_two_sphere_view_summary_write(
    const BallRender3DTwoSphereViewSummary* summary,
    char* buffer,
    size_t buffer_size);
BallRender3DProjectedPoint ball_render3d_project_point(
    const BallRender3DViewSummary* summary,
    BallCollisionVec3 point_m);
void ball_bounce_sim_render3d_draw_basic_room(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* summary);
void ball_bounce_sim_render3d_submit_basic_box(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* summary);
void ball_bounce_sim_render3d_submit_solver_fixture(
    SDL_Renderer* renderer,
    const BallRender3DFixtureSummary* summary);
void ball_bounce_sim_render3d_submit_runtime_box(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoundedBoxRuntimeState* state);
void ball_bounce_sim_render3d_submit_two_sphere(
    SDL_Renderer* renderer,
    const BallRender3DTwoSphereViewSummary* summary);
void ball_bounce_sim_render3d_submit_two_sphere_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DTwoSphereRuntimeState* state);
void ball_bounce_sim_render3d_submit_multi_sphere_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DMultiSphereRuntimeState* state);
void ball_bounce_sim_render3d_submit_mixed_shape_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DMixedShapeRuntimeState* state);
void ball_bounce_sim_render3d_submit_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_submit_sphere_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DSphereDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_submit_rotating_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DRotatingDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_submit_sphere_rotating_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DSphereRotatingBoxRuntimeState* state);
void ball_bounce_sim_render3d_submit_box_box_dynamic_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoxBoxDynamicRuntimeState* state);
void ball_bounce_sim_render3d_submit_multi_box_oriented_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view, const BallRigid3DObbBodySet3D* state);
void ball_bounce_sim_render3d_draw_basic_box(
    SDL_Renderer* renderer, const BallRender3DViewSummary* summary);
void ball_bounce_sim_render3d_draw_solver_fixture(
    SDL_Renderer* renderer, const BallRender3DFixtureSummary* summary);
void ball_bounce_sim_render3d_draw_runtime_box(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DBoundedBoxRuntimeState* state);
void ball_bounce_sim_render3d_draw_two_sphere(
    SDL_Renderer* renderer, const BallRender3DTwoSphereViewSummary* summary);
void ball_bounce_sim_render3d_draw_two_sphere_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DTwoSphereRuntimeState* state);
void ball_bounce_sim_render3d_draw_multi_sphere_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DMultiSphereRuntimeState* state);
void ball_bounce_sim_render3d_draw_mixed_shape_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DMixedShapeRuntimeState* state);
void ball_bounce_sim_render3d_draw_dynamic_box_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_draw_sphere_dynamic_box_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DSphereDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_draw_rotating_dynamic_box_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DRotatingDynamicBoxRuntimeState* state);
void ball_bounce_sim_render3d_draw_sphere_rotating_box_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DSphereRotatingBoxRuntimeState* state);
void ball_bounce_sim_render3d_draw_box_box_dynamic_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DBoxBoxDynamicRuntimeState* state);
void ball_bounce_sim_render3d_draw_multi_box_oriented_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DObbBodySet3D* state);

#endif
