#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d_seeded_compound_pair.h"

#include "render/ball_bounce_sim_render3d_imported_compound.h"

#include <math.h>

static void draw_line(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 start,
    BallCollisionVec3 end) {
    const BallRender3DProjectedPoint projected_start =
        ball_render3d_project_point(view, start);
    const BallRender3DProjectedPoint projected_end =
        ball_render3d_project_point(view, end);
    ball_scene_line(
        renderer,
        projected_start.x_px,
        projected_start.y_px,
        projected_end.x_px,
        projected_end.y_px);
}

static SDL_Color shaded_triangle_color(
    SDL_Color base,
    const BallCollisionVec3 points[3]) {
    const BallCollisionVec3 edge_a =
        ball_collision_geometry_vec3_sub(points[1], points[0]);
    const BallCollisionVec3 edge_b =
        ball_collision_geometry_vec3_sub(points[2], points[0]);
    BallCollisionVec3 normal;
    double shade = 0.43;
    if (ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(edge_a, edge_b), &normal)) {
        shade += 0.57 * fabs(ball_collision_geometry_vec3_dot(
            normal, (BallCollisionVec3){0.36, 0.84, -0.41}));
    }
    return (SDL_Color){
        (unsigned char)(base.r * shade),
        (unsigned char)(base.g * shade),
        (unsigned char)(base.b * shade),
        255};
}

bool ball_bounce_sim_render3d_seeded_compound_pair_view_init(
    BallRender3DViewSummary* output) {
    if (!output) return false;
    BallRender3DViewSummary view = {
        .profile_name = BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D,
        .mode_name = "seeded_compound_pair_live_v1",
        .window_width_px = 1040,
        .window_height_px = 760,
        .room_min_m = {-8, 0, -6},
        .room_max_m = {8, 10, 6},
        .room_width_m = 16,
        .room_height_m = 10,
        .room_depth_m = 12,
        .axis_x_screen_x = 1,
        .axis_x_screen_y = 0.06,
        .axis_y_screen_y = -1,
        .axis_z_screen_x = -0.42,
        .axis_z_screen_y = 0.22,
        .orthographic_parallel = 1,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1,
    };
    if (!ball_render3d_view_summary_resize(
            &view, view.window_width_px, view.window_height_px))
        return false;
    *output = view;
    return true;
}

bool ball_bounce_sim_render3d_draw_seeded_compound_pair(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundPairState3D* state,
    BallRender3DDepthSurface* depth_surface) {
    if (!renderer || !view || !depth_surface ||
        !ball_rigid_seeded_compound_pair_3d_validate(state))
        return false;

    SDL_SetRenderDrawColor(renderer, 9, 14, 23, 255);
    if (ball_scene_clear(renderer) != 0) return false;
    ball_bounce_sim_render3d_draw_basic_room(renderer, view);

    if (!view->wireframe_only) {
        ball_render3d_depth_surface_reset(depth_surface);
        for (size_t body_index = 0; body_index < 2; ++body_index) {
            const BallRigid3DCompoundBody* body = &state->bodies[body_index];
            const SDL_Color base = body_index
                ? (SDL_Color){240, 178, 64, 255}
                : (SDL_Color){64, 190, 235, 255};
            for (size_t child_index = 0;
                 child_index < body->compound->child_count;
                 ++child_index) {
                const BallCollisionConvexAsset3D* asset =
                    body->compound->children[child_index].asset;
                for (size_t face_index = 0;
                     face_index < asset->face_count;
                     ++face_index) {
                    BallCollisionVec3 points[3];
                    for (int vertex_index = 0; vertex_index < 3;
                         ++vertex_index) {
                        points[vertex_index] =
                            ball_bounce_sim_render3d_imported_compound_vertex_world(
                                body,
                                child_index,
                                asset->local_vertices[
                                    asset->faces[face_index]
                                        .vertex_indices[vertex_index]]);
                    }
                    if (!ball_render3d_depth_surface_raster_triangle(
                            depth_surface,
                            view,
                            points,
                            shaded_triangle_color(base, points)))
                        return false;
                }
            }
        }
        if (!ball_render3d_depth_surface_present(depth_surface, renderer))
            return false;
    } else {
        for (size_t body_index = 0; body_index < 2; ++body_index) {
            const BallRigid3DCompoundBody* body = &state->bodies[body_index];
            const SDL_Color color = body_index
                ? (SDL_Color){240, 178, 64, 255}
                : (SDL_Color){64, 190, 235, 255};
            SDL_SetRenderDrawColor(
                renderer, color.r, color.g, color.b, color.a);
            for (size_t child_index = 0;
                 child_index < body->compound->child_count;
                 ++child_index) {
                const BallCollisionConvexAsset3D* asset =
                    body->compound->children[child_index].asset;
                for (size_t face_index = 0;
                     face_index < asset->face_count;
                     ++face_index) {
                    for (int edge_index = 0; edge_index < 3; ++edge_index) {
                        const size_t vertex_a = asset->faces[face_index]
                            .vertex_indices[edge_index];
                        const size_t vertex_b = asset->faces[face_index]
                            .vertex_indices[(edge_index + 1) % 3];
                        draw_line(
                            renderer,
                            view,
                            ball_bounce_sim_render3d_imported_compound_vertex_world(
                                body, child_index,
                                asset->local_vertices[vertex_a]),
                            ball_bounce_sim_render3d_imported_compound_vertex_world(
                                body, child_index,
                                asset->local_vertices[vertex_b]));
                    }
                }
            }
        }
    }

    for (size_t body_index = 0; body_index < 2; ++body_index) {
        const BallRigidBody3D* body = &state->bodies[body_index].body;
        SDL_SetRenderDrawColor(renderer, 255, 92, 112, 255);
        const BallRender3DProjectedPoint position =
            ball_render3d_project_point(view, body->position_m);
        ball_scene_line(
            renderer, position.x_px - 5, position.y_px,
            position.x_px + 5, position.y_px);
        ball_scene_line(
            renderer, position.x_px, position.y_px - 5,
            position.x_px, position.y_px + 5);
        SDL_SetRenderDrawColor(renderer, 118, 240, 176, 255);
        draw_line(
            renderer,
            view,
            body->position_m,
            ball_collision_geometry_vec3_add(
                body->position_m,
                ball_collision_geometry_vec3_scale(body->velocity_mps, 0.45)));
    }

    SDL_SetRenderDrawColor(renderer, 255, 238, 92, 255);
    for (size_t constraint_index = 0;
         constraint_index < state->latest_step.constraints_solved;
         ++constraint_index) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_step.constraints[constraint_index];
        const int first_id = state->bodies[0].body.id;
        const int second_id = state->bodies[1].body.id;
        if (!((constraint->body_a_id == first_id &&
               constraint->body_b_id == second_id) ||
              (constraint->body_a_id == second_id &&
               constraint->body_b_id == first_id)))
            continue;
        for (int point_index = 0;
             point_index < constraint->manifold.point_count;
             ++point_index) {
            const BallCollisionVec3 point =
                constraint->manifold.points[point_index].point_m;
            const BallRender3DProjectedPoint projected =
                ball_render3d_project_point(view, point);
            ball_scene_line(
                renderer, projected.x_px - 4, projected.y_px,
                projected.x_px + 4, projected.y_px);
            ball_scene_line(
                renderer, projected.x_px, projected.y_px - 4,
                projected.x_px, projected.y_px + 4);
            draw_line(
                renderer,
                view,
                point,
                ball_collision_geometry_vec3_add(
                    point,
                    ball_collision_geometry_vec3_scale(
                        constraint->manifold.normal_from_a_to_b, 0.28)));
        }
    }
    return true;
}

bool ball_bounce_sim_render3d_submit_seeded_compound_pair(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundPairState3D* state,
    BallRender3DDepthSurface* depth_surface) {
    if (!ball_bounce_sim_render3d_draw_seeded_compound_pair(
            renderer, view, state, depth_surface))
        return false;
    SDL_RenderPresent(renderer);
    return true;
}
