#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d_imported_compound.h"

#include <math.h>

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(
        v,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

BallCollisionVec3 ball_bounce_sim_render3d_imported_compound_vertex_world(
    const BallRigid3DCompoundBody* body,
    size_t child_index,
    BallCollisionVec3 child_vertex) {
    if (!body || !body->compound || child_index >= body->compound->child_count) {
        return (BallCollisionVec3){0.0, 0.0, 0.0};
    }
    const BallCollisionCompoundChild3D* child = &body->compound->children[child_index];
    const BallCollisionVec3 child_offset = ball_collision_geometry_vec3_sub(
        child->local_position_m,
        body->compound->local_center_of_mass_m);
    const BallCollisionVec3 child_centered_vertex = ball_collision_geometry_vec3_add(
        child_offset,
        rotate(child->local_orientation, child_vertex));
    return ball_collision_geometry_vec3_add(
        body->body.position_m,
        rotate(body->body.orientation, child_centered_vertex));
}

static void draw_world_line(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 a,
    BallCollisionVec3 b) {
    const BallRender3DProjectedPoint projected_a = ball_render3d_project_point(view, a);
    const BallRender3DProjectedPoint projected_b = ball_render3d_project_point(view, b);
    ball_scene_line(renderer, projected_a.x_px, projected_a.y_px,
                      projected_b.x_px, projected_b.y_px);
}

static void draw_marker(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 point,
    int radius_px) {
    const BallRender3DProjectedPoint projected = ball_render3d_project_point(view, point);
    ball_scene_line(renderer, projected.x_px - radius_px, projected.y_px,
                      projected.x_px + radius_px, projected.y_px);
    ball_scene_line(renderer, projected.x_px, projected.y_px - radius_px,
                      projected.x_px, projected.y_px + radius_px);
}

static unsigned draw_guides(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state) {
    const double y = state->profile->static_support_height_m;
    const BallCollisionVec3 minimum = view->room_min_m;
    const BallCollisionVec3 maximum = view->room_max_m;
    const BallCollisionVec3 corners[4] = {
        {minimum.x, y, minimum.z}, {maximum.x, y, minimum.z},
        {maximum.x, y, maximum.z}, {minimum.x, y, maximum.z},
    };
    SDL_SetRenderDrawColor(renderer, 52, 63, 78, 255);
    for (int index = 0; index < 4; ++index)
        draw_world_line(renderer, view, corners[index], corners[(index + 1) % 4]);
    const double axis_length = fmax(0.20, fmin(view->room_width_m, view->room_depth_m) * 0.12);
    const BallCollisionVec3 origin = {
        minimum.x + view->room_width_m * 0.08,
        y + view->room_height_m * 0.06,
        minimum.z + view->room_depth_m * 0.08,
    };
    SDL_SetRenderDrawColor(renderer, 238, 88, 88, 255);
    draw_world_line(renderer, view, origin,
                    ball_collision_geometry_vec3_add(origin, (BallCollisionVec3){axis_length, 0, 0}));
    SDL_SetRenderDrawColor(renderer, 102, 225, 125, 255);
    draw_world_line(renderer, view, origin,
                    ball_collision_geometry_vec3_add(origin, (BallCollisionVec3){0, axis_length, 0}));
    SDL_SetRenderDrawColor(renderer, 92, 155, 250, 255);
    draw_world_line(renderer, view, origin,
                    ball_collision_geometry_vec3_add(origin, (BallCollisionVec3){0, 0, axis_length}));
    return 7u;
}

static bool same_edge(size_t a0, size_t a1, size_t b0, size_t b1) {
    return (a0 == b0 && a1 == b1) || (a0 == b1 && a1 == b0);
}

static bool feature_edge(
    const BallCollisionConvexAsset3D* asset,
    size_t face_index,
    int edge_index,
    bool* out_triangle_diagonal) {
    const size_t a = asset->faces[face_index].vertex_indices[edge_index];
    const size_t b = asset->faces[face_index].vertex_indices[(edge_index + 1) % 3];
    for (size_t other_face = 0u; other_face < asset->face_count; ++other_face) {
        if (other_face == face_index) continue;
        for (int other_edge = 0; other_edge < 3; ++other_edge) {
            const size_t c = asset->faces[other_face].vertex_indices[other_edge];
            const size_t d = asset->faces[other_face].vertex_indices[(other_edge + 1) % 3];
            if (!same_edge(a, b, c, d)) continue;
            if (other_face < face_index) return false;
            const double alignment = ball_collision_geometry_vec3_dot(
                asset->faces[face_index].outward_normal,
                asset->faces[other_face].outward_normal);
            if (alignment > 0.999) {
                if (out_triangle_diagonal) *out_triangle_diagonal = true;
                return false;
            }
            return true;
        }
    }
    return true;
}

static void draw_body(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DCompoundBody* body,
    bool dynamic,
    BallRender3DImportedCompoundFrameTrace* trace) {
    static const SDL_Color colors[] = {
        {255, 153, 72, 255}, {75, 205, 255, 255}, {126, 235, 142, 255},
        {225, 112, 255, 255}, {255, 220, 92, 255},
    };
    for (size_t child_index = 0; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionCompoundChild3D* child = &body->compound->children[child_index];
        const SDL_Color color = dynamic ? colors[child_index % 5]
                                        : (SDL_Color){104, 124, 150, 255};
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
        for (size_t face = 0; face < child->asset->face_count; ++face) {
            for (int edge = 0; edge < 3; ++edge) {
                bool suppressed_diagonal = false;
                if (!feature_edge(child->asset, face, edge, &suppressed_diagonal)) {
                    if (trace && suppressed_diagonal) ++trace->suppressed_triangle_edges;
                    continue;
                }
                const size_t a = child->asset->faces[face].vertex_indices[edge];
                const size_t b = child->asset->faces[face].vertex_indices[(edge + 1) % 3];
                draw_world_line(
                    renderer, view,
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child_index, child->asset->local_vertices[a]),
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child_index, child->asset->local_vertices[b]));
                if (trace) ++trace->feature_edge_count;
            }
        }
    }
}

static unsigned draw_supporting_face(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state) {
    const BallRigid3DCompoundBody* body = &state->dynamic_body;
    BallCollisionVec3 support_normal;
    if (state->latest_manifold.point_count <= 0 ||
        !ball_collision_geometry_vec3_normalize(
            state->latest_manifold.normal_from_a_to_b,
            &support_normal)) return 0u;
    size_t best_child = SIZE_MAX;
    size_t best_face = SIZE_MAX;
    double best_score = INFINITY;
    for (size_t child_index = 0u; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        const BallCollisionConvexAsset3D* asset =
            child->asset;
        for (size_t face = 0u; face < asset->face_count; ++face) {
            BallCollisionVec3 face_normal = rotate(
                body->body.orientation,
                rotate(child->local_orientation,
                       asset->faces[face].outward_normal));
            if (!ball_collision_geometry_vec3_normalize(
                    face_normal, &face_normal)) continue;
            const double alignment = ball_collision_geometry_vec3_dot(
                face_normal, support_normal);
            if (alignment < 0.50) continue;
            const size_t first_vertex = asset->faces[face].vertex_indices[0];
            const BallCollisionVec3 plane_point =
                ball_bounce_sim_render3d_imported_compound_vertex_world(
                    body, child_index, asset->local_vertices[first_vertex]);
            double plane_error_m = 0.0;
            for (int point = 0; point < state->latest_manifold.point_count; ++point) {
                plane_error_m += fabs(ball_collision_geometry_vec3_dot(
                    ball_collision_geometry_vec3_sub(
                        state->latest_manifold.points[point].point_m,
                        plane_point),
                    face_normal));
            }
            plane_error_m /= (double)state->latest_manifold.point_count;
            const double score = plane_error_m + (1.0 - alignment) * 0.05;
            if (score < best_score) {
                best_score = score;
                best_child = child_index;
                best_face = face;
            }
        }
    }
    if (best_child == SIZE_MAX || best_face == SIZE_MAX) return 0u;
    const BallCollisionConvexAsset3D* asset = body->compound->children[best_child].asset;
    SDL_SetRenderDrawColor(renderer, 245, 247, 255, 255);
    for (int edge = 0; edge < 3; ++edge) {
        const size_t a = asset->faces[best_face].vertex_indices[edge];
        const size_t b = asset->faces[best_face].vertex_indices[(edge + 1) % 3];
        draw_world_line(
            renderer, view,
            ball_bounce_sim_render3d_imported_compound_vertex_world(
                body, best_child, asset->local_vertices[a]),
            ball_bounce_sim_render3d_imported_compound_vertex_world(
                body, best_child, asset->local_vertices[b]));
    }
    return 1u;
}

static void trace_step(BallRender3DImportedCompoundFrameTrace* trace, unsigned step) {
    if (trace) trace->sequence_code = trace->sequence_code * 10u + step;
}

bool ball_bounce_sim_render3d_draw_imported_compound_lab_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DImportedCompoundFrameTrace* trace) {
    if (!renderer || !view || !state) return false;
    if (trace) *trace = (BallRender3DImportedCompoundFrameTrace){0};

    SDL_SetRenderDrawColor(renderer, 12, 17, 27, 255);
    if (ball_scene_clear(renderer) != 0) return false;
    if (trace) ++trace->clear_count;
    trace_step(trace, 1);

    const unsigned guide_lines = draw_guides(renderer, view, state);
    if (trace) {
        ++trace->room_count;
        trace->guide_line_count += guide_lines;
    }
    trace_step(trace, 2);

    draw_body(renderer, view, &state->static_body, false, trace);
    if (trace) ++trace->static_compound_count;
    trace_step(trace, 3);

    draw_body(renderer, view, &state->dynamic_body, true, trace);
    if (trace) ++trace->dynamic_compound_count;
    SDL_SetRenderDrawColor(renderer, 255, 82, 106, 255);
    draw_marker(renderer, view, state->dynamic_body.body.position_m, 6);
    if (trace) ++trace->center_of_mass_marker_count;
    SDL_SetRenderDrawColor(renderer, 255, 245, 116, 255);
    for (size_t index = 0u; index < state->latest_contacts.contact_count; ++index) {
        draw_marker(renderer, view, state->latest_contacts.contacts[index].point_m, 4);
        if (trace) ++trace->contact_marker_count;
    }
    const unsigned supporting_faces = draw_supporting_face(renderer, view, state);
    if (trace) {
        trace->supporting_face_count += supporting_faces;
        trace->contact_derived_supporting_face_count += supporting_faces;
    }
    trace_step(trace, 4);

    return true;
}

bool ball_bounce_sim_render3d_draw_imported_compound_lab(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state) {
    return ball_bounce_sim_render3d_draw_imported_compound_lab_traced(
        renderer, view, state, NULL);
}

bool ball_bounce_sim_render3d_submit_imported_compound_lab_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state,
    BallRender3DImportedCompoundFrameTrace* trace) {
    if (!ball_bounce_sim_render3d_draw_imported_compound_lab_traced(
            renderer, view, state, trace))
        return false;
    SDL_RenderPresent(renderer);
    if (trace) ++trace->present_count;
    trace_step(trace, 5);
    return true;
}

void ball_bounce_sim_render3d_submit_imported_compound_lab(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundLabState* state) {
    (void)ball_bounce_sim_render3d_submit_imported_compound_lab_traced(
        renderer, view, state, NULL);
}
