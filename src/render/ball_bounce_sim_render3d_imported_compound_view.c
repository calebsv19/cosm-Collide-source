#include "render/ball_bounce_sim_render3d_imported_compound_view.h"

#include <math.h>

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(
        v, ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static BallCollisionVec3 vertex_world(
    const BallRigid3DCompoundBody* body,
    size_t child_index,
    BallCollisionVec3 child_vertex) {
    const BallCollisionCompoundChild3D* child = &body->compound->children[child_index];
    const BallCollisionVec3 child_offset = ball_collision_geometry_vec3_sub(
        child->local_position_m, body->compound->local_center_of_mass_m);
    return ball_collision_geometry_vec3_add(
        body->body.position_m,
        rotate(body->body.orientation,
               ball_collision_geometry_vec3_add(
                   child_offset, rotate(child->local_orientation, child_vertex))));
}

static void include_point(BallCollisionAabb3D* aabb, BallCollisionVec3 point) {
    aabb->min_m.x = fmin(aabb->min_m.x, point.x);
    aabb->min_m.y = fmin(aabb->min_m.y, point.y);
    aabb->min_m.z = fmin(aabb->min_m.z, point.z);
    aabb->max_m.x = fmax(aabb->max_m.x, point.x);
    aabb->max_m.y = fmax(aabb->max_m.y, point.y);
    aabb->max_m.z = fmax(aabb->max_m.z, point.z);
}

static BallCollisionAabb3D empty_aabb(void) {
    return (BallCollisionAabb3D){
        .min_m = {INFINITY, INFINITY, INFINITY},
        .max_m = {-INFINITY, -INFINITY, -INFINITY},
    };
}

bool ball_bounce_sim_render3d_imported_compound_body_aabb(
    const BallRigid3DCompoundBody* body,
    BallCollisionAabb3D* out_aabb) {
    if (body == NULL || out_aabb == NULL ||
        !ball_rigid3d_compound_body_validate(body)) return false;
    BallCollisionAabb3D aabb = empty_aabb();
    for (size_t child_index = 0u; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child_index].asset;
        for (size_t vertex_index = 0u; vertex_index < asset->vertex_count; ++vertex_index)
            include_point(&aabb, vertex_world(
                body, child_index, asset->local_vertices[vertex_index]));
    }
    if (!ball_collision_aabb_3d_validate(&aabb)) return false;
    *out_aabb = aabb;
    return true;
}

static void include_aabb(BallCollisionAabb3D* target, BallCollisionAabb3D source) {
    include_point(target, source.min_m);
    include_point(target, source.max_m);
}

static BallCollisionAabb3D translated(
    BallCollisionAabb3D source, BallCollisionVec3 translation) {
    return (BallCollisionAabb3D){
        .min_m = ball_collision_geometry_vec3_add(source.min_m, translation),
        .max_m = ball_collision_geometry_vec3_add(source.max_m, translation),
    };
}

static bool contains(BallCollisionAabb3D outer, BallCollisionAabb3D inner) {
    const double epsilon = 1.0e-9;
    return inner.min_m.x >= outer.min_m.x - epsilon &&
        inner.min_m.y >= outer.min_m.y - epsilon &&
        inner.min_m.z >= outer.min_m.z - epsilon &&
        inner.max_m.x <= outer.max_m.x + epsilon &&
        inner.max_m.y <= outer.max_m.y + epsilon &&
        inner.max_m.z <= outer.max_m.z + epsilon;
}

bool ball_bounce_sim_render3d_imported_compound_view_init(
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DViewSummary* out_view,
    BallRender3DImportedCompoundViewContract* out_contract) {
    if (state == NULL || state->profile == NULL || out_view == NULL ||
        out_contract == NULL) return false;
    BallCollisionAabb3D dynamic_aabb;
    BallCollisionAabb3D static_aabb;
    if (!ball_bounce_sim_render3d_imported_compound_body_aabb(
            &state->dynamic_body, &dynamic_aabb) ||
        !ball_bounce_sim_render3d_imported_compound_body_aabb(
            &state->static_body, &static_aabb)) return false;
    const BallCollisionVec3 target_delta = ball_collision_geometry_vec3_sub(
        state->profile->framing_target_m, state->dynamic_body.body.position_m);
    const BallCollisionAabb3D target_aabb = translated(dynamic_aabb, target_delta);
    BallCollisionAabb3D framing = empty_aabb();
    include_aabb(&framing, dynamic_aabb);
    include_aabb(&framing, target_aabb);
    const bool include_full_static = state->static_body.compound->child_count > 1u;
    if (include_full_static) include_aabb(&framing, static_aabb);
    else {
        framing.min_m.y = fmin(framing.min_m.y, state->profile->static_support_height_m);
        framing.max_m.y = fmax(framing.max_m.y, state->profile->static_support_height_m);
    }
    framing.min_m.x -= state->profile->framing_padding_x_m;
    framing.max_m.x += state->profile->framing_padding_x_m;
    framing.min_m.y -= state->profile->framing_padding_y_m;
    framing.max_m.y += state->profile->framing_padding_y_m;
    framing.min_m.z -= state->profile->framing_padding_z_m;
    framing.max_m.z += state->profile->framing_padding_z_m;

    BallRender3DViewSummary view = {
        .profile_name = state->profile_name,
        .mode_name = "imported_compound_profile_aabb_v1",
        .window_width_px = 960,
        .window_height_px = 720,
        .room_min_m = framing.min_m,
        .room_max_m = framing.max_m,
        .orthographic_parallel = 1,
        .perspective_enabled = 0,
        .wireframe_only = 1,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1,
    };
    view.room_width_m = framing.max_m.x - framing.min_m.x;
    view.room_height_m = framing.max_m.y - framing.min_m.y;
    view.room_depth_m = framing.max_m.z - framing.min_m.z;
    view.axis_y_screen_y = -1.0;
    if (state->profile->motion_plane ==
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY) {
        view.axis_x_screen_x = 1.0;
        view.axis_z_screen_x = -0.22;
        view.axis_z_screen_y = 0.12;
    } else {
        view.axis_z_screen_x = 1.0;
        view.axis_x_screen_x = 0.22;
        view.axis_x_screen_y = 0.12;
    }
    if (state->profile->require_non_collinear_support_patch) {
        view.axis_x_screen_x = 1.0;
        view.axis_x_screen_y = 0.04;
        view.axis_z_screen_x = -0.46;
        view.axis_z_screen_y = 0.24;
    }
    if (!ball_render3d_view_summary_resize(
            &view, view.window_width_px, view.window_height_px)) return false;
    *out_view = view;
    *out_contract = (BallRender3DImportedCompoundViewContract){
        .dynamic_initial_aabb = dynamic_aabb,
        .dynamic_target_aabb = target_aabb,
        .static_aabb = static_aabb,
        .framing_aabb = framing,
        .motion_plane = state->profile->motion_plane,
        .aabb_derived = true,
        .initial_contained = contains(framing, dynamic_aabb),
        .target_contained = contains(framing, target_aabb),
        .full_static_contained = include_full_static && contains(framing, static_aabb),
    };
    return true;
}
