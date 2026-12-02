#include "render/ball_scene_painter.h"
#include "render/ball_bounce_sim_render3d_collision_scenario.h"

#include <math.h>

#include "physics/rigid3d/rigid_compound_body_3d.h"
#include "render/ball_bounce_sim_render3d_imported_compound.h"

static void draw_line(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                      BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallRender3DProjectedPoint pa = ball_render3d_project_point(view, a);
    const BallRender3DProjectedPoint pb = ball_render3d_project_point(view, b);
    ball_scene_line(renderer, pa.x_px, pa.y_px, pb.x_px, pb.y_px);
}

static void draw_marker(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                        BallCollisionVec3 p, int radius) {
    const BallRender3DProjectedPoint q = ball_render3d_project_point(view, p);
    ball_scene_line(renderer, q.x_px-radius, q.y_px, q.x_px+radius, q.y_px);
    ball_scene_line(renderer, q.x_px, q.y_px-radius, q.x_px, q.y_px+radius);
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a,
                                    BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D p = {0.0,v.x,v.y,v.z};
    const BallCollisionQuat3D c = {q.w,-q.x,-q.y,-q.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(q,p),c);
    return ball_collision_vec3(r.x,r.y,r.z);
}

static void draw_motion_cues(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidCollisionVisualBody3D* body, double x_offset,
    SDL_Color color) {
    BallCollisionVec3 center = body->position_m;
    center.x += x_offset;
    BallCollisionVec3 velocity_end = ball_collision_geometry_vec3_add(
        center, ball_collision_geometry_vec3_scale(
            body->linear_velocity_mps, .55));
    BallCollisionVec3 orientation_end = ball_collision_geometry_vec3_add(
        center, rotate(body->orientation, (BallCollisionVec3){.y = .24}));
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, 255);
    draw_line(renderer, view, center, velocity_end);
    draw_marker(renderer, view, velocity_end, 3);
    SDL_SetRenderDrawColor(renderer, 239, 242, 248, 255);
    draw_line(renderer, view, center, orientation_end);
}

static BallCollisionVec3 body_point(const BallRigidCollisionVisualBody3D* body,
                                    BallCollisionVec3 local, double x_offset) {
    BallCollisionVec3 p = ball_collision_geometry_vec3_add(
        body->position_m, rotate(body->orientation, local));
    p.x += x_offset;
    return p;
}

static bool same_edge(size_t a,size_t b,size_t c,size_t d) {
    return (a==c&&b==d)||(a==d&&b==c);
}

static bool feature_edge(const BallCollisionConvexAsset3D* asset,
                         size_t face,int edge) {
    const size_t a=asset->faces[face].vertex_indices[edge];
    const size_t b=asset->faces[face].vertex_indices[(edge+1)%3];
    for(size_t other=0;other<asset->face_count;++other){
        if(other==face)continue;
        for(int e=0;e<3;++e){
            const size_t c=asset->faces[other].vertex_indices[e];
            const size_t d=asset->faces[other].vertex_indices[(e+1)%3];
            if(!same_edge(a,b,c,d))continue;
            if(other<face)return false;
            return ball_collision_geometry_vec3_dot(
                asset->faces[face].outward_normal,
                asset->faces[other].outward_normal)<=.999;
        }
    }
    return true;
}

static void draw_compound(SDL_Renderer* renderer,
                          const BallRender3DViewSummary* view,
                          const BallCollisionCompoundAsset3D* compound,
                          const BallRigidCollisionVisualBody3D* visual,
                          double x_offset, SDL_Color color,
                          BallRender3DCollisionScenarioTrace* trace) {
    BallRigid3DCompoundBody body = {0};
    body.compound = compound;
    body.body.position_m = visual->position_m;
    body.body.position_m.x += x_offset;
    body.body.orientation = visual->orientation;
    SDL_SetRenderDrawColor(renderer,color.r,color.g,color.b,255);
    if(trace){++trace->body_count;trace->child_count+=(unsigned)compound->child_count;}
    for(size_t child=0;child<compound->child_count;++child){
        const BallCollisionConvexAsset3D* asset=compound->children[child].asset;
        for(size_t face=0;face<asset->face_count;++face)for(int edge=0;edge<3;++edge){
            if(!feature_edge(asset,face,edge))continue;
            const size_t a=asset->faces[face].vertex_indices[edge];
            const size_t b=asset->faces[face].vertex_indices[(edge+1)%3];
            draw_line(renderer,view,
                ball_bounce_sim_render3d_imported_compound_vertex_world(
                    &body,child,asset->local_vertices[a]),
                ball_bounce_sim_render3d_imported_compound_vertex_world(
                    &body,child,asset->local_vertices[b]));
            if(trace)++trace->feature_edge_count;
        }
    }
}

static void draw_box(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                     const BallRigidCollisionVisualBody3D* body, double x_offset,
                     SDL_Color color, BallRender3DCollisionScenarioTrace* trace) {
    BallCollisionVec3 p[8];
    for(int i=0;i<8;++i)p[i]=body_point(body,(BallCollisionVec3){
        i&1?body->half_extent_m.x:-body->half_extent_m.x,
        i&2?body->half_extent_m.y:-body->half_extent_m.y,
        i&4?body->half_extent_m.z:-body->half_extent_m.z},x_offset);
    static const int edges[12][2]={{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},
        {4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
    SDL_SetRenderDrawColor(renderer,color.r,color.g,color.b,255);
    for(size_t i=0;i<12;++i)draw_line(renderer,view,p[edges[i][0]],p[edges[i][1]]);
    if(trace){++trace->body_count;++trace->child_count;trace->feature_edge_count+=12;}
}

static void draw_role(SDL_Renderer* renderer, const BallRender3DViewSummary* view,
                      const BallCollisionRepresentationArtifact3D* primary,
                      const BallCollisionRepresentationArtifact3D* secondary,
                      const BallRigidCollisionVisualFrame3D* frame,
                      double x_offset, SDL_Color primary_color,
                      SDL_Color secondary_color,
                      BallRender3DCollisionScenarioTrace* trace) {
    for(size_t i=0;i<frame->body_count;++i){
        const SDL_Color color = frame->bodies[i].representation_slot == 1
            ? secondary_color : primary_color;
        if(frame->bodies[i].kind==BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND)
            draw_compound(renderer,view,
                          frame->bodies[i].representation_slot == 1
                            ? &secondary->owned.compound
                            : &primary->owned.compound,
                          &frame->bodies[i],x_offset,color,trace);
        else draw_box(renderer,view,&frame->bodies[i],x_offset,color,trace);
        SDL_SetRenderDrawColor(renderer,246,232,123,255);
        BallCollisionVec3 marker=frame->bodies[i].position_m;marker.x+=x_offset;
        draw_marker(renderer,view,marker,5);
        if (frame->body_count == 2)
            draw_motion_cues(renderer, view, &frame->bodies[i], x_offset, color);
        if(trace)++trace->center_of_mass_marker_count;
    }
    if(frame->contact_active){
        SDL_SetRenderDrawColor(renderer,247,83,83,255);
        BallCollisionVec3 marker=frame->bodies[0].position_m;marker.x+=x_offset;
        draw_marker(renderer,view,marker,8);
        if(trace)++trace->contact_marker_count;
    }
    if(frame->semantic_phase!=BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE){
        SDL_SetRenderDrawColor(renderer,
            frame->semantic_phase==BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_SEAM_REGION?255:112,
            214,128,255);
        BallCollisionVec3 marker=frame->bodies[0].position_m;marker.x+=x_offset;
        draw_marker(renderer,view,marker,11);
        if(trace)++trace->semantic_marker_count;
    }
}

static const BallRigidCollisionVisualFrame3D* pair_frame(
    const BallRender3DCollisionPairInput3D* input, size_t role) {
    if (!input || role > 1 || !input->streams[role] ||
        !input->streams[role]->frame_count)
        return NULL;
    double tick = input->playback_ticks[role];
    if (tick < 0.0)
        tick = 0.0;
    const double last = (double)(input->streams[role]->frame_count - 1);
    if (tick > last)
        tick = last;
    return ball_rigid_collision_visual_stream_3d_frame(
        input->streams[role], (uint64_t)floor(tick));
}

bool ball_bounce_sim_render3d_collision_pair_view_init(
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DViewSummary* out_view) {
    if (!input || !out_view || !input->profile_name ||
        !input->streams[0] || !input->streams[1])
        return false;
    double minimum_x = -0.2;
    double maximum_x = 0.2;
    double minimum_y = -0.2;
    double maximum_y = 0.2;
    double minimum_z = -0.2;
    double maximum_z = 0.2;
    for (size_t role = 0; role < 2; ++role) {
        const double x_offset = role == 0 ? -1.35 : 1.35;
        const BallRigidCollisionVisualStream3D* stream =
            input->streams[role];
        if (!ball_rigid_collision_visual_stream_3d_validate(stream))
            return false;
        for (size_t frame_index = 0;
             frame_index < stream->frame_count; ++frame_index) {
            const BallRigidCollisionVisualFrame3D* frame =
                &stream->frames[frame_index];
            for (size_t body = 0; body < frame->body_count; ++body) {
                const BallCollisionVec3 p = frame->bodies[body].position_m;
                const double x = p.x + x_offset;
                if (x < minimum_x) minimum_x = x;
                if (x > maximum_x) maximum_x = x;
                if (p.y < minimum_y) minimum_y = p.y;
                if (p.y > maximum_y) maximum_y = p.y;
                if (p.z < minimum_z) minimum_z = p.z;
                if (p.z > maximum_z) maximum_z = p.z;
            }
        }
    }
    const double x_padding = 1.0;
    const double y_padding = 1.0;
    const double z_padding = 1.0;
    BallRender3DViewSummary view = {
        .profile_name = input->profile_name,
        .mode_name = "collision_pair_exact_tick_reference_compiler_v1",
        .window_width_px = 1120,
        .window_height_px = 760,
        .room_min_m = {
            minimum_x - x_padding,
            minimum_y - y_padding,
            minimum_z - z_padding},
        .room_max_m = {
            maximum_x + x_padding,
            maximum_y + y_padding,
            maximum_z + z_padding},
        .axis_x_screen_x = 1.0,
        .axis_x_screen_y = .08,
        .axis_y_screen_y = -1.0,
        .axis_z_screen_x = -.35,
        .axis_z_screen_y = .18,
        .orthographic_parallel = 1,
        .wireframe_only = 1,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1};
    view.room_width_m = view.room_max_m.x - view.room_min_m.x;
    view.room_height_m = view.room_max_m.y - view.room_min_m.y;
    view.room_depth_m = view.room_max_m.z - view.room_min_m.z;
    if (!ball_render3d_view_summary_resize(
            &view, view.window_width_px, view.window_height_px))
        return false;
    *out_view = view;
    return true;
}

bool ball_bounce_sim_render3d_draw_collision_pair_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DCollisionScenarioTrace* trace) {
    if (!renderer || !view || !input ||
        !input->artifacts[0][0] || !input->artifacts[0][1] ||
        !input->artifacts[1][0] || !input->artifacts[1][1])
        return false;
    const BallRigidCollisionVisualFrame3D* reference =
        pair_frame(input, 0);
    const BallRigidCollisionVisualFrame3D* compiler =
        pair_frame(input, 1);
    if (!reference || !compiler)
        return false;
    if (trace) {
        *trace = (BallRender3DCollisionScenarioTrace){0};
        trace->milestone_index = input->checkpoint_index;
        trace->milestone_kind = input->checkpoint_kind;
        trace->reference_tick = reference->tick;
        trace->compiler_tick = compiler->tick;
    }
    SDL_SetRenderDrawColor(renderer, 8, 13, 22, 255);
    ball_scene_clear(renderer);
    if (trace) ++trace->clear_count;
    if (reference->floor_visible || compiler->floor_visible) {
        SDL_SetRenderDrawColor(renderer, 62, 78, 101, 255);
        draw_line(renderer, view, (BallCollisionVec3){-2.5,0,-1.2},
                                  (BallCollisionVec3){2.5,0,-1.2});
        draw_line(renderer, view, (BallCollisionVec3){-2.5,0,1.2},
                                  (BallCollisionVec3){2.5,0,1.2});
        if (trace) trace->floor_line_count = 2;
    }
    SDL_SetRenderDrawColor(renderer, 94, 105, 124, 255);
    draw_line(renderer, view,
        (BallCollisionVec3){0, view->room_min_m.y, view->room_min_m.z},
        (BallCollisionVec3){0, view->room_max_m.y, view->room_min_m.z});
    if (trace) trace->divider_line_count = 1;
    draw_role(renderer, view,
        input->artifacts[0][0], input->artifacts[0][1],
        reference, -1.35,
        (SDL_Color){231,145,62,255},
        (SDL_Color){255,224,86,255}, trace);
    draw_role(renderer, view,
        input->artifacts[1][0], input->artifacts[1][1],
        compiler, 1.35,
        (SDL_Color){63,190,235,255},
        (SDL_Color){84,235,168,255}, trace);
    return true;
}

bool ball_bounce_sim_render3d_collision_scenario_view_init(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DViewSummary* out_view) {
    if(!state||!out_view||!state->milestone_count)return false;
    BallRender3DViewSummary view={.profile_name=state->profile_name,
        .mode_name="collision_scenario_exact_tick_reference_compiler_v1",
        .window_width_px=1040,.window_height_px=720,
        .room_min_m={-2.6,-.7,-1.8},.room_max_m={2.6,3.2,1.8},
        .axis_x_screen_x=1.0,.axis_x_screen_y=.08,.axis_y_screen_y=-1.0,
        .axis_z_screen_x=-.35,.axis_z_screen_y=.18,.orthographic_parallel=1,
        .wireframe_only=1,.sdl_default_unchanged=1,.runtime_2d_unchanged=1};
    if(state->visual_case==BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S3_PROJECTILE&&
       state->roles[0].stream.frame_count&&
       state->roles[0].stream.frames[0].body_count>1){
        const double target_y=state->roles[0].stream.frames[0].bodies[1].position_m.y;
        view.room_min_m.y=target_y-1.95;
        view.room_max_m.y=target_y+1.95;
    }
    view.room_width_m=5.2;view.room_height_m=3.9;view.room_depth_m=3.6;
    if(!ball_render3d_view_summary_resize(&view,view.window_width_px,
                                          view.window_height_px))return false;
    *out_view=view;return true;
}

bool ball_bounce_sim_render3d_draw_collision_scenario_traced(
    SDL_Renderer* renderer,const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DCollisionScenarioTrace* trace) {
    if (!renderer || !view || !state)
        return false;
    const BallRender3DCollisionPairInput3D input = {
        .profile_name = state->profile_name,
        .streams = {
            &state->roles[0].stream,
            &state->roles[1].stream},
        .artifacts = {
            {&state->roles[0].artifact,
             &state->roles[0].secondary_artifact},
            {&state->roles[1].artifact,
             &state->roles[1].secondary_artifact}},
        .playback_ticks = {
            state->role_playback_ticks[0],
            state->role_playback_ticks[1]},
        .checkpoint_index = state->milestone_index,
        .checkpoint_kind =
            state->roles[0].trace.events[state->milestone_index].kind};
    return ball_bounce_sim_render3d_draw_collision_pair_traced(
        renderer, view, &input, trace);
}

bool ball_bounce_sim_render3d_submit_collision_pair_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DCollisionScenarioTrace* trace) {
    if (!ball_bounce_sim_render3d_draw_collision_pair_traced(
            renderer, view, input, trace))
        return false;
    SDL_RenderPresent(renderer);
    if (trace) ++trace->present_count;
    return true;
}

bool ball_bounce_sim_render3d_submit_collision_scenario_traced(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DCollisionScenarioTrace* trace) {
    if (!ball_bounce_sim_render3d_draw_collision_scenario_traced(
            renderer, view, state, trace))
        return false;
    SDL_RenderPresent(renderer);
    if (trace) ++trace->present_count;
    return true;
}

void ball_bounce_sim_render3d_submit_collision_scenario(
    SDL_Renderer* renderer,const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state) {
    (void)ball_bounce_sim_render3d_submit_collision_scenario_traced(
        renderer,view,state,NULL);
}
