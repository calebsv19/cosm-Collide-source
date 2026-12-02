#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d_imported_compound_pair.h"

#include "render/ball_bounce_sim_render3d_imported_compound.h"
#include "render/ball_bounce_sim_render3d_imported_compound_view.h"

#include <math.h>

static void include_point(BallCollisionAabb3D* aabb, BallCollisionVec3 point) {
    aabb->min_m.x = fmin(aabb->min_m.x, point.x);
    aabb->min_m.y = fmin(aabb->min_m.y, point.y);
    aabb->min_m.z = fmin(aabb->min_m.z, point.z);
    aabb->max_m.x = fmax(aabb->max_m.x, point.x);
    aabb->max_m.y = fmax(aabb->max_m.y, point.y);
    aabb->max_m.z = fmax(aabb->max_m.z, point.z);
}

static bool contains(BallCollisionAabb3D outer, BallCollisionAabb3D inner) {
    return inner.min_m.x >= outer.min_m.x && inner.min_m.y >= outer.min_m.y &&
        inner.min_m.z >= outer.min_m.z && inner.max_m.x <= outer.max_m.x &&
        inner.max_m.y <= outer.max_m.y && inner.max_m.z <= outer.max_m.z;
}

bool ball_bounce_sim_render3d_imported_compound_pair_view_init(
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DViewSummary* out_view,
    BallRender3DImportedCompoundPairContract* out_contract) {
    if (state == NULL || out_view == NULL || out_contract == NULL) return false;
    BallCollisionAabb3D a, b;
    if (!ball_bounce_sim_render3d_imported_compound_body_aabb(&state->bodies[0], &a) ||
        !ball_bounce_sim_render3d_imported_compound_body_aabb(&state->bodies[1], &b))
        return false;
    BallCollisionAabb3D pair = a;
    include_point(&pair, b.min_m);
    include_point(&pair, b.max_m);
    BallCollisionAabb3D framing = {
        .min_m = {-3.95, -0.30, -2.95},
        .max_m = {3.95, 5.35, 2.95}};
    include_point(&framing, pair.min_m);
    include_point(&framing, pair.max_m);
    BallRender3DViewSummary view = {
        .profile_name = state->profile_name,
        .mode_name = "imported_compound_pair_aabb_v1",
        .window_width_px = 1040,
        .window_height_px = 760,
        .room_min_m = framing.min_m,
        .room_max_m = framing.max_m,
        .axis_x_screen_x = 1.0,
        .axis_x_screen_y = 0.06,
        .axis_y_screen_y = -1.0,
        .axis_z_screen_x = -0.42,
        .axis_z_screen_y = 0.22,
        .orthographic_parallel = 1,
        .wireframe_only = 1,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1};
    view.room_width_m = framing.max_m.x - framing.min_m.x;
    view.room_height_m = framing.max_m.y - framing.min_m.y;
    view.room_depth_m = framing.max_m.z - framing.min_m.z;
    if (!ball_render3d_view_summary_resize(
            &view, view.window_width_px, view.window_height_px)) return false;
    *out_view = view;
    *out_contract = (BallRender3DImportedCompoundPairContract){
        .initial_pair_aabb = pair,
        .framing_aabb = framing,
        .aabb_derived = true,
        .initial_contained = contains(framing, pair)};
    return true;
}

static void line(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                 BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallRender3DProjectedPoint pa = ball_render3d_project_point(view, a);
    const BallRender3DProjectedPoint pb = ball_render3d_project_point(view, b);
    ball_scene_line(renderer, pa.x_px, pa.y_px, pb.x_px, pb.y_px);
}

static void marker(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                   BallCollisionVec3 point, int radius) {
    const BallRender3DProjectedPoint p = ball_render3d_project_point(view, point);
    ball_scene_line(renderer, p.x_px-radius, p.y_px, p.x_px+radius, p.y_px);
    ball_scene_line(renderer, p.x_px, p.y_px-radius, p.x_px, p.y_px+radius);
}

static bool same_edge(size_t a, size_t b, size_t c, size_t d) {
    return (a == c && b == d) || (a == d && b == c);
}

static bool visible_feature_edge(
    const BallCollisionConvexAsset3D* asset, size_t face, int edge) {
    const size_t a = asset->faces[face].vertex_indices[edge];
    const size_t b = asset->faces[face].vertex_indices[(edge+1)%3];
    for (size_t other = 0; other < asset->face_count; ++other) {
        if (other == face) continue;
        for (int e = 0; e < 3; ++e) {
            const size_t c = asset->faces[other].vertex_indices[e];
            const size_t d = asset->faces[other].vertex_indices[(e+1)%3];
            if (!same_edge(a,b,c,d)) continue;
            if (other < face) return false;
            return ball_collision_geometry_vec3_dot(
                asset->faces[face].outward_normal,
                asset->faces[other].outward_normal) <= 0.999;
        }
    }
    return true;
}

static unsigned char channel_offset(unsigned char channel, int offset) {
    const int value = (int)channel + offset;
    return (unsigned char)(value < 0 ? 0 : (value > 255 ? 255 : value));
}

static SDL_Color child_color(SDL_Color base, size_t child, bool active) {
    static const int offsets[12] = {
        34, -26, 12, -42, 24, -14, 44, -34, 4, -20, 28, -8};
    if (active) return (SDL_Color){255, 245, 150, 255};
    const int offset = offsets[child % 12u];
    return (SDL_Color){
        channel_offset(base.r, offset),
        channel_offset(base.g, offset / 2),
        channel_offset(base.b, -offset / 3), 255};
}

static bool child_has_active_contact(
    const BallRigid3DImportedCompoundPairLabState* state,
    int body_index, size_t child) {
    const int body_id = 3801 + body_index;
    for (size_t i = 0; i < state->latest_world_result.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_world_result.constraints[i];
        for (size_t point = 0; point < constraint->contacts.contact_count; ++point) {
            const BallRigidCompoundContactPoint3D* contact =
                &constraint->contacts.contacts[point];
            if ((constraint->body_a_id == body_id && contact->child_a == child) ||
                (constraint->body_b_id == body_id && contact->child_b == child))
                return true;
        }
    }
    if (!state->first_contact_snapshot_valid ||
        state->first_wrench_contact_frame < 0 ||
        state->frame > (unsigned long)state->first_wrench_contact_frame + 1u)
        return false;
    return body_index == 0
        ? child == state->first_wrench_child_a
        : child == state->first_wrench_child_b;
}

static void draw_wrench(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state, int body_index,
    const BallRigid3DCompoundBody* body, SDL_Color color,
    BallRender3DImportedCompoundPairTrace* trace) {
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        const bool active = child_has_active_contact(state, body_index, child);
        const SDL_Color resolved = child_color(color, child, active);
        SDL_SetRenderDrawColor(
            renderer, resolved.r, resolved.g, resolved.b, resolved.a);
        const BallCollisionConvexAsset3D* asset = body->compound->children[child].asset;
        if (trace) {
            ++trace->child_count;
            ++trace->child_palette_assignment_count;
            if (active) ++trace->active_contact_child_highlight_count;
        }
        for (size_t face = 0; face < asset->face_count; ++face)
            for (int edge = 0; edge < 3; ++edge) {
                if (!visible_feature_edge(asset, face, edge)) continue;
                const size_t a = asset->faces[face].vertex_indices[edge];
                const size_t b = asset->faces[face].vertex_indices[(edge+1)%3];
                line(renderer, view,
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child, asset->local_vertices[a]),
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child, asset->local_vertices[b]));
                if (trace) ++trace->feature_edge_count;
            }
    }
}

static unsigned draw_room(SDL_Renderer* renderer, const BallRender3DViewSummary* view) {
    const BallCollisionVec3 lo = {-3.6,0,-2.6}, hi = {3.6,5.0,2.6};
    const BallCollisionVec3 floor[4] = {
        {lo.x,0,lo.z},{hi.x,0,lo.z},{hi.x,0,hi.z},{lo.x,0,hi.z}};
    SDL_SetRenderDrawColor(renderer, 58, 72, 91, 255);
    for (int i=0;i<4;++i) line(renderer,view,floor[i],floor[(i+1)%4]);
    line(renderer,view,floor[0],(BallCollisionVec3){lo.x,hi.y,lo.z});
    line(renderer,view,floor[1],(BallCollisionVec3){hi.x,hi.y,lo.z});
    line(renderer,view,floor[3],(BallCollisionVec3){lo.x,hi.y,hi.z});
    line(renderer,view,(BallCollisionVec3){lo.x,hi.y,lo.z},
         (BallCollisionVec3){hi.x,hi.y,lo.z});
    return 8;
}

static bool draw_top_view_inset(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DImportedCompoundPairTrace* trace) {
    if (state->first_floor_contact_frame < 0) return true;
    int output_width = 0, output_height = 0;
    if (SDL_GetRendererOutputSize(renderer, &output_width, &output_height) != 0 ||
        output_width < 320 || output_height < 240) return false;
    SDL_Rect viewport = {
        .w = output_width * 32 / 100,
        .h = output_height * 30 / 100};
    if (viewport.w < 220) viewport.w = 220;
    if (viewport.h < 160) viewport.h = 160;
    viewport.x = output_width - viewport.w - 18;
    viewport.y = 18;
    BallRender3DViewSummary inset = *view;
    inset.mode_name = "imported_compound_pair_top_inset_v1";
    inset.axis_x_screen_x = 1.0;
    inset.axis_x_screen_y = 0.0;
    inset.axis_y_screen_x = 0.0;
    inset.axis_y_screen_y = 0.0;
    inset.axis_z_screen_x = 0.0;
    inset.axis_z_screen_y = -1.0;
    if (!ball_render3d_view_summary_resize(&inset, viewport.w, viewport.h) ||
        SDL_RenderSetViewport(renderer, &viewport) != 0) return false;
    SDL_SetRenderDrawColor(renderer, 7, 11, 18, 255);
    if (ball_scene_fill(renderer, NULL) != 0) {
        SDL_RenderSetViewport(renderer, NULL);
        return false;
    }
    SDL_SetRenderDrawColor(renderer, 118, 132, 154, 255);
    const SDL_Rect border = {0, 0, viewport.w - 1, viewport.h - 1};
    ball_scene_border(renderer, &border);
    const BallCollisionVec3 lo = {-3.6, 0.0, -2.6};
    const BallCollisionVec3 hi = {3.6, 0.0, 2.6};
    const BallCollisionVec3 floor[4] = {
        {lo.x, 0.0, lo.z}, {hi.x, 0.0, lo.z},
        {hi.x, 0.0, hi.z}, {lo.x, 0.0, hi.z}};
    SDL_SetRenderDrawColor(renderer, 42, 58, 76, 255);
    for (int i = 0; i < 4; ++i)
        line(renderer, &inset, floor[i], floor[(i + 1) % 4]);
    static const SDL_Color body_colors[2] = {
        {225, 132, 58, 255}, {58, 181, 231, 255}};
    BallRender3DImportedCompoundPairTrace inset_trace = {0};
    for (size_t body = 0; body < state->active_wrench_count; ++body) {
        draw_wrench(renderer, &inset, state, (int)body, &state->bodies[body],
            body_colors[body], &inset_trace);
        SDL_SetRenderDrawColor(renderer,
            body_colors[body].r, body_colors[body].g, body_colors[body].b, 255);
        marker(renderer, &inset, state->bodies[body].body.position_m, 4);
    }
    SDL_SetRenderDrawColor(renderer, 225, 92, 92, 255);
    ball_scene_line(renderer, 14, viewport.h - 14, 40, viewport.h - 14);
    SDL_SetRenderDrawColor(renderer, 86, 166, 242, 255);
    ball_scene_line(renderer, 14, viewport.h - 14, 14, viewport.h - 40);
    if (SDL_RenderSetViewport(renderer, NULL) != 0) return false;
    if (trace != NULL) {
        trace->top_view_inset_count = 1;
        trace->top_view_body_count = (unsigned)state->active_wrench_count;
        trace->top_view_feature_edge_count = inset_trace.feature_edge_count;
    }
    return true;
}

bool ball_bounce_sim_render3d_draw_imported_compound_pair_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DImportedCompoundPairTrace* trace) {
    if (renderer == NULL || view == NULL || state == NULL) return false;
    if (trace) *trace = (BallRender3DImportedCompoundPairTrace){0};
    SDL_SetRenderDrawColor(renderer, 12, 17, 27, 255);
    if (ball_scene_clear(renderer) != 0) return false;
    if (trace) trace->clear_count = 1;
    const unsigned room_lines = draw_room(renderer, view);
    if (trace) trace->room_line_count = room_lines;
    static const SDL_Color body_colors[2] = {
        {225,132,58,255}, {58,181,231,255}};
    static const SDL_Color marker_colors[2] = {
        {255,80,105,255}, {105,245,255,255}};
    for (size_t body = 0; body < state->active_wrench_count; ++body) {
        draw_wrench(renderer, view, state, (int)body, &state->bodies[body],
            body_colors[body], trace);
        SDL_SetRenderDrawColor(renderer, marker_colors[body].r,
            marker_colors[body].g, marker_colors[body].b, 255);
        marker(renderer, view, state->bodies[body].body.position_m, 5);
    }
    if (trace) {
        trace->dynamic_body_count = (unsigned)state->active_wrench_count;
        trace->center_of_mass_marker_count =
            (unsigned)state->active_wrench_count;
    }
    SDL_SetRenderDrawColor(renderer, 255, 241, 112, 255);
    for (size_t i=0;i<state->latest_world_result.constraints_solved;++i)
        for (int p=0;p<state->latest_world_result.constraints[i].manifold.point_count;++p) {
            const BallCollisionVec3 point =
                state->latest_world_result.constraints[i].manifold.points[p].point_m;
            const BallCollisionVec3 normal_end =
                ball_collision_geometry_vec3_add(point,
                    ball_collision_geometry_vec3_scale(
                        state->latest_world_result.constraints[i].manifold.normal_from_a_to_b,
                        0.28));
            marker(renderer,view,point,3);
            line(renderer, view, point, normal_end);
            if (trace) {
                ++trace->contact_marker_count;
                ++trace->current_contact_normal_count;
            }
        }
    if (state->first_contact_snapshot_valid) {
        SDL_SetRenderDrawColor(renderer, 255, 90, 210, 255);
        marker(renderer, view, state->first_contact_point_m, 7);
        line(renderer, view, state->first_contact_point_m,
            ball_collision_geometry_vec3_add(
                state->first_contact_point_m,
                ball_collision_geometry_vec3_scale(
                    state->first_contact_normal_from_a_to_b, 0.55)));
        if (trace) {
            trace->first_contact_snapshot_count = 1;
            trace->first_contact_normal_count = 1;
        }
    }
    SDL_SetRenderDrawColor(renderer, 245, 247, 255, 255);
    for (size_t i=0;i<state->active_wrench_count;++i)
      if (state->support_patch[i].non_collinear &&
          state->support_patch[i].center_inside) {
        BallCollisionVec3 floor_point = state->bodies[i].body.position_m;
        floor_point.y = 0.0;
        line(renderer, view, state->bodies[i].body.position_m, floor_point);
        marker(renderer, view, floor_point, 6);
        if (trace) ++trace->support_evidence_count;
    }
    if (!draw_top_view_inset(renderer, view, state, trace)) return false;
    return true;
}

bool ball_bounce_sim_render3d_draw_imported_compound_pair(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state) {
    return ball_bounce_sim_render3d_draw_imported_compound_pair_traced(
        renderer, view, state, NULL);
}

bool ball_bounce_sim_render3d_submit_imported_compound_pair_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRender3DImportedCompoundPairTrace* trace) {
    if (!ball_bounce_sim_render3d_draw_imported_compound_pair_traced(
            renderer, view, state, trace))
        return false;
    SDL_RenderPresent(renderer);
    if (trace) trace->present_count = 1;
    return true;
}

void ball_bounce_sim_render3d_submit_imported_compound_pair(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigid3DImportedCompoundPairLabState* state) {
    (void)ball_bounce_sim_render3d_submit_imported_compound_pair_traced(
        renderer, view, state, NULL);
}
