#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d_seeded_compound_room.h"

#include "render/ball_bounce_sim_render3d_imported_compound.h"

#include <math.h>

static void line(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallRender3DProjectedPoint pa =
        ball_render3d_project_point(view, a);
    const BallRender3DProjectedPoint pb =
        ball_render3d_project_point(view, b);
    ball_scene_line(renderer, pa.x_px, pa.y_px, pb.x_px, pb.y_px);
}

static void marker(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    BallCollisionVec3 point, int radius) {
    const BallRender3DProjectedPoint projected =
        ball_render3d_project_point(view, point);
    ball_scene_line(renderer, projected.x_px - radius, projected.y_px,
                      projected.x_px + radius, projected.y_px);
    ball_scene_line(renderer, projected.x_px, projected.y_px - radius,
                      projected.x_px, projected.y_px + radius);
}

static bool same_edge(size_t a, size_t b, size_t c, size_t d) {
    return (a == c && b == d) || (a == d && b == c);
}

static bool feature_edge(
    const BallCollisionConvexAsset3D* asset, size_t face, int edge) {
    const size_t a = asset->faces[face].vertex_indices[edge];
    const size_t b =
        asset->faces[face].vertex_indices[(edge + 1) % 3];
    for (size_t other = 0; other < asset->face_count; ++other) {
        if (other == face)
            continue;
        for (int other_edge = 0; other_edge < 3; ++other_edge) {
            const size_t c =
                asset->faces[other].vertex_indices[other_edge];
            const size_t d = asset->faces[other].vertex_indices[
                (other_edge + 1) % 3];
            if (!same_edge(a, b, c, d))
                continue;
            if (other < face)
                return false;
            return ball_collision_geometry_vec3_dot(
                asset->faces[face].outward_normal,
                asset->faces[other].outward_normal) <= 0.999;
        }
    }
    return true;
}

static unsigned char offset_channel(unsigned char channel, int offset) {
    const int value = (int)channel + offset;
    return (unsigned char)(value < 0 ? 0 : value > 255 ? 255 : value);
}

static SDL_Color child_color(size_t child, bool active) {
    static const int offsets[8] = {36, -28, 16, -42, 28, -14, 48, -34};
    if (active)
        return (SDL_Color){255, 244, 118, 255};
    const SDL_Color base = {64, 190, 235, 255};
    const int offset = offsets[child % 8u];
    return (SDL_Color){
        offset_channel(base.r, offset),
        offset_channel(base.g, offset / 2),
        offset_channel(base.b, -offset / 3), 255};
}

static bool child_active(
    const BallRigidSeededCompoundRoomState3D* state, size_t child) {
    for (size_t i = 0; i < state->latest_step.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_step.constraints[i];
        const bool dynamic_a =
            constraint->body_a_id ==
            BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D;
        const bool dynamic_b =
            constraint->body_b_id ==
            BALL_RIGID_SEEDED_COMPOUND_ROOM_DYNAMIC_BODY_ID_3D;
        if (!dynamic_a && !dynamic_b)
            continue;
        for (size_t point = 0;
             point < constraint->contacts.contact_count; ++point) {
            const BallRigidCompoundContactPoint3D* contact =
                &constraint->contacts.contacts[point];
            if ((dynamic_a ? contact->child_a : contact->child_b) == child)
                return true;
        }
    }
    return false;
}

static bool body_has_active_child(
    const BallRigidSeededCompoundRoomState3D* state) {
    const BallRigid3DCompoundBody* body = &state->bodies[0];
    for (size_t child = 0; child < body->compound->child_count; ++child)
        if (child_active(state, child))
            return true;
    return false;
}

static SDL_Color shaded_face_color(
    SDL_Color base, const BallCollisionVec3 vertices[3]) {
    const BallCollisionVec3 edge_a =
        ball_collision_geometry_vec3_sub(vertices[1], vertices[0]);
    const BallCollisionVec3 edge_b =
        ball_collision_geometry_vec3_sub(vertices[2], vertices[0]);
    BallCollisionVec3 normal = {0};
    const BallCollisionVec3 light = {0.36, 0.84, -0.41};
    double light_amount = 0.45;
    if (ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(edge_a, edge_b), &normal))
        light_amount += 0.55 * fabs(
            ball_collision_geometry_vec3_dot(normal, light));
    return (SDL_Color){
        (unsigned char)((double)base.r * light_amount),
        (unsigned char)((double)base.g * light_amount),
        (unsigned char)((double)base.b * light_amount),
        255};
}

static bool draw_solid_faces(
    SDL_Renderer* renderer,
    BallRender3DDepthSurface* depth_surface,
    const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DSeededCompoundRoomTrace* trace) {
    if (!depth_surface)
        return false;
    ball_render3d_depth_surface_reset(depth_surface);
    const BallRigid3DCompoundBody* body = &state->bodies[0];
    const SDL_Color body_color = body_has_active_child(state)
        ? (SDL_Color){255, 244, 118, 255}
        : (SDL_Color){64, 190, 235, 255};
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child].asset;
        for (size_t face = 0; face < asset->face_count; ++face) {
            BallCollisionVec3 world_vertices[3];
            for (int vertex = 0; vertex < 3; ++vertex) {
                const size_t index =
                    asset->faces[face].vertex_indices[vertex];
                world_vertices[vertex] =
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child, asset->local_vertices[index]);
            }
            if (!ball_render3d_depth_surface_raster_triangle(depth_surface,
                    view, world_vertices,
                    shaded_face_color(body_color, world_vertices)))
                return false;
            if (trace)
                ++trace->solid_face_count;
        }
    }
    if (!ball_render3d_depth_surface_present(depth_surface, renderer))
        return false;
    if (trace) {
        trace->depth_covered_pixel_count = depth_surface->covered_pixel_count;
        trace->depth_rejected_fragment_count =
            depth_surface->depth_rejected_fragment_count;
    }
    return true;
}

static void draw_body(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DSeededCompoundRoomTrace* trace) {
    const BallRigid3DCompoundBody* body = &state->bodies[0];
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        const bool active = child_active(state, child);
        const SDL_Color color = child_color(child, active);
        SDL_SetRenderDrawColor(
            renderer, color.r, color.g, color.b, color.a);
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child].asset;
        for (size_t face = 0; face < asset->face_count; ++face)
            for (int edge = 0; edge < 3; ++edge) {
                if (!feature_edge(asset, face, edge))
                    continue;
                const size_t a =
                    asset->faces[face].vertex_indices[edge];
                const size_t b = asset->faces[face].vertex_indices[
                    (edge + 1) % 3];
                line(renderer, view,
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child, asset->local_vertices[a]),
                    ball_bounce_sim_render3d_imported_compound_vertex_world(
                        body, child, asset->local_vertices[b]));
                if (trace)
                    ++trace->feature_edge_count;
            }
    }
}

bool ball_bounce_sim_render3d_seeded_compound_room_view_init(
    BallRender3DViewSummary* output) {
    return ball_bounce_sim_render3d_seeded_compound_room_view_init_for_profile(
        BALL_RIGID_SEEDED_COMPOUND_ROOM_PROFILE_3D, output);
}

bool ball_bounce_sim_render3d_seeded_compound_room_view_init_for_profile(
    const char* profile_name, BallRender3DViewSummary* output) {
    if (!output ||
        !ball_rigid_seeded_compound_room_3d_profile(profile_name))
        return false;
    const bool gravity =
        strcmp(profile_name,
            BALL_RIGID_SEEDED_COMPOUND_GRAVITY_ROOM_PROFILE_3D) == 0;
    BallRender3DViewSummary view = {
        .profile_name = profile_name,
        .mode_name = gravity
            ? "seeded_compound_gravity_room_live_v1"
            : "seeded_compound_room_live_v1",
        .window_width_px = 1040,
        .window_height_px = 760,
        .room_min_m = {-3.6, 0.0, -2.6},
        .room_max_m = {3.6, 5.0, 2.6},
        .room_width_m = 7.2,
        .room_height_m = 5.0,
        .room_depth_m = 5.2,
        .axis_x_screen_x = 1.0,
        .axis_x_screen_y = 0.06,
        .axis_y_screen_y = -1.0,
        .axis_z_screen_x = -0.42,
        .axis_z_screen_y = 0.22,
        .orthographic_parallel = 1,
        .wireframe_only = 0,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1};
    if (!strcmp(profile_name, BALL_COLLISION_SESSION_PROFILE)) {
        view.mode_name = "seeded_compound_gravity_room_live_z_up_v2";
        view.room_min_m = (BallCollisionVec3){-3.6, -2.6, 0};
        view.room_max_m = (BallCollisionVec3){3.6, 2.6, 5};
        view.room_height_m = 5.2;
        view.room_depth_m = 5;
        view.axis_y_screen_x = 0.42;
        view.axis_y_screen_y = -0.22;
        view.axis_z_screen_x = 0;
        view.axis_z_screen_y = -1;
    }
    if (!ball_render3d_view_summary_resize(
            &view, view.window_width_px, view.window_height_px))
        return false;
    *output = view;
    return true;
}

bool ball_bounce_sim_render3d_draw_seeded_compound_room_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface,
    BallRender3DSeededCompoundRoomTrace* trace) {
    if (!renderer || !view ||
        !ball_rigid_seeded_compound_room_3d_validate(state))
        return false;
    if (trace)
        *trace = (BallRender3DSeededCompoundRoomTrace){0};
    SDL_SetRenderDrawColor(renderer, 9, 14, 23, 255);
    if (ball_scene_clear(renderer) != 0)
        return false;
    if (trace)
        ++trace->clear_count;
    ball_bounce_sim_render3d_draw_basic_room(renderer, view);
    if (trace)
        ++trace->room_count;
    if (!view->wireframe_only &&
        !draw_solid_faces(renderer, depth_surface, view, state, trace))
        return false;
    if (trace) {
        const BallRigid3DCompoundBody* dynamic_body = &state->bodies[0];
        trace->child_count = (unsigned)dynamic_body->compound->child_count;
        for (size_t child = 0; child < dynamic_body->compound->child_count;
             ++child)
            if (child_active(state, child))
                ++trace->active_child_highlight_count;
        ++trace->dynamic_body_count;
    }
    if (view->wireframe_only)
        draw_body(renderer, view, state, trace);

    const BallRigidBody3D* body = &state->bodies[0].body;
    SDL_SetRenderDrawColor(renderer, 255, 92, 112, 255);
    marker(renderer, view, body->position_m, 6);
    if (trace)
        ++trace->center_of_mass_marker_count;
    SDL_SetRenderDrawColor(renderer, 118, 240, 176, 255);
    line(renderer, view, body->position_m,
        ball_collision_geometry_vec3_add(
            body->position_m,
            ball_collision_geometry_vec3_scale(
                body->velocity_mps, 0.45)));
    if (trace)
        ++trace->velocity_cue_count;
    SDL_SetRenderDrawColor(renderer, 242, 242, 252, 255);
    line(renderer, view, body->position_m,
        ball_collision_geometry_vec3_add(
            body->position_m,
            ball_collision_geometry_vec3_scale(
                body->angular_velocity_radps, 0.18)));
    if (trace)
        ++trace->orientation_cue_count;
    SDL_SetRenderDrawColor(renderer, 255, 238, 92, 255);
    for (size_t i = 0; i < state->latest_step.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_step.constraints[i];
        for (int point = 0;
             point < constraint->manifold.point_count; ++point) {
            const BallCollisionVec3 contact =
                constraint->manifold.points[point].point_m;
            marker(renderer, view, contact, 4);
            line(renderer, view, contact,
                ball_collision_geometry_vec3_add(
                    contact,
                    ball_collision_geometry_vec3_scale(
                        constraint->manifold.normal_from_a_to_b, 0.30)));
            if (trace) {
                ++trace->contact_marker_count;
                ++trace->contact_normal_count;
            }
        }
    }
    return true;
}

bool ball_bounce_sim_render3d_submit_seeded_compound_room_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface,
    BallRender3DSeededCompoundRoomTrace* trace) {
    if (!ball_bounce_sim_render3d_draw_seeded_compound_room_traced(
            renderer, view, state, depth_surface, trace))
        return false;
    SDL_RenderPresent(renderer);
    if (trace)
        ++trace->present_count;
    return true;
}

void ball_bounce_sim_render3d_submit_seeded_compound_room(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidSeededCompoundRoomState3D* state,
    BallRender3DDepthSurface* depth_surface) {
    (void)ball_bounce_sim_render3d_submit_seeded_compound_room_traced(
        renderer, view, state, depth_surface, NULL);
}

static void draw_native_session_room(SDL_Renderer* renderer, const BallRender3DViewSummary* view) {
    const BallCollisionVec3 lo=view->room_min_m, hi=view->room_max_m;
    const BallCollisionVec3 c[8]={{lo.x,lo.y,lo.z},{hi.x,lo.y,lo.z},{hi.x,hi.y,lo.z},{lo.x,hi.y,lo.z},
        {lo.x,lo.y,hi.z},{hi.x,lo.y,hi.z},{hi.x,hi.y,hi.z},{lo.x,hi.y,hi.z}};
    SDL_SetRenderDrawColor(renderer,34,45,58,255);
    for (int i=1; i<5; ++i) {
        const double x=lo.x+(hi.x-lo.x)*i/5.0, y=lo.y+(hi.y-lo.y)*i/5.0;
        line(renderer,view,(BallCollisionVec3){x,lo.y,lo.z},(BallCollisionVec3){x,hi.y,lo.z});
        line(renderer,view,(BallCollisionVec3){lo.x,y,lo.z},(BallCollisionVec3){hi.x,y,lo.z});
    }
    for (int i=0; i<4; ++i) {
        SDL_SetRenderDrawColor(renderer,118,228,204,255); line(renderer,view,c[i],c[(i+1)%4]);
        SDL_SetRenderDrawColor(renderer,65,83,104,255); line(renderer,view,c[i+4],c[(i+1)%4+4]);
        SDL_SetRenderDrawColor(renderer,92,126,158,255); line(renderer,view,c[i],c[i+4]);
    }
}

/* Native BBF-2 view consumes values copied out of the owner. No domain pointers. */
bool ball_bounce_sim_render3d_draw_session_snapshot(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallSessionSnapshot* snapshot, BallRender3DDepthSurface* depth,
    BallRender3DSeededCompoundRoomTrace* trace) {
    if (!renderer || !view || !snapshot || snapshot->body_count!=BALL_SESSION_BODIES ||
        snapshot->triangle_count>BALL_SESSION_TRIANGLES || snapshot->contact_count>BALL_SESSION_CONTACTS ||
        snapshot->child_count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN)
        return false;
    if (trace) *trace=(BallRender3DSeededCompoundRoomTrace){0};
    SDL_SetRenderDrawColor(renderer,9,14,23,255);
    if (ball_scene_clear(renderer)!=0) return false;
    draw_native_session_room(renderer,view);
    if (trace) { ++trace->clear_count; ++trace->room_count; ++trace->dynamic_body_count; trace->child_count=(unsigned)snapshot->child_count; }
    bool active[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN]={0};
    for (size_t i=0; i<snapshot->triangle_count; ++i) {
        const BallSessionTriangle* t=&snapshot->triangles[i];
        if (t->child>=BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN) return false;
        active[t->child]|=t->active;
    }
    if (!view->wireframe_only) {
        if (!depth) return false;
        ball_render3d_depth_surface_reset(depth);
        bool any_active=false;
        for (size_t i=0; i<snapshot->child_count; ++i) any_active|=active[i];
        const SDL_Color color=any_active ? (SDL_Color){255,244,118,255} : (SDL_Color){64,190,235,255};
        for (size_t i=0; i<snapshot->triangle_count; ++i) {
            const BallSessionTriangle* t=&snapshot->triangles[i];
            if (!ball_render3d_depth_surface_raster_triangle(depth,view,t->vertices,shaded_face_color(color,t->vertices))) return false;
            if (trace) ++trace->solid_face_count;
        }
        if (!ball_render3d_depth_surface_present(depth,renderer)) return false;
        if (trace) { trace->depth_covered_pixel_count=depth->covered_pixel_count; trace->depth_rejected_fragment_count=depth->depth_rejected_fragment_count; }
    } else {
        for (size_t i=0; i<snapshot->triangle_count; ++i) {
            const BallSessionTriangle* t=&snapshot->triangles[i];
            const SDL_Color color=child_color(t->child,t->active);
            SDL_SetRenderDrawColor(renderer,color.r,color.g,color.b,color.a);
            for (int e=0; e<3; ++e) if (t->feature_edge_bits & (1u<<e)) {
                line(renderer,view,t->vertices[e],t->vertices[(e+1)%3]);
                if (trace) ++trace->feature_edge_count;
            }
        }
    }
    if (trace) for (size_t i=0; i<snapshot->child_count; ++i) if (active[i]) ++trace->active_child_highlight_count;
    const BallRigidBody3D* body=&snapshot->bodies[0];
    SDL_SetRenderDrawColor(renderer,255,92,112,255); marker(renderer,view,body->position_m,6);
    SDL_SetRenderDrawColor(renderer,118,240,176,255);
    line(renderer,view,body->position_m,ball_collision_geometry_vec3_add(body->position_m,ball_collision_geometry_vec3_scale(body->velocity_mps,0.45)));
    SDL_SetRenderDrawColor(renderer,242,242,252,255);
    line(renderer,view,body->position_m,ball_collision_geometry_vec3_add(body->position_m,ball_collision_geometry_vec3_scale(body->angular_velocity_radps,0.18)));
    if (trace) { ++trace->center_of_mass_marker_count; ++trace->velocity_cue_count; ++trace->orientation_cue_count; }
    SDL_SetRenderDrawColor(renderer,255,238,92,255);
    for (size_t i=0; i<snapshot->contact_count; ++i) {
        const BallSessionContact* c=&snapshot->contacts[i];
        marker(renderer,view,c->point_m,4);
        line(renderer,view,c->point_m,ball_collision_geometry_vec3_add(c->point_m,ball_collision_geometry_vec3_scale(c->normal_from_a_to_b,0.30)));
        if (trace) { ++trace->contact_marker_count; ++trace->contact_normal_count; }
    }
    return true;
}
