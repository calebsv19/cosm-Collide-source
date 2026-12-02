#include "physics/rigid3d/rigid_box_static_convex_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_oriented_box_bounds_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool runtime_profile(const char* name) {
    return name != NULL && (strcmp(name, "box_static_wedge_bounded_v1") == 0 ||
        strcmp(name, "box_static_wedge_bounded_z_up_v2") == 0);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, -v.z, v.y);
}
static BallCollisionVec3 map_half(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, v.z, v.y);
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z, a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x, a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D quat_normalize(BallCollisionQuat3D q) {
    const double length=sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    return length>0.0 ? (BallCollisionQuat3D){q.w/length,q.x/length,q.y/length,q.z/length} : ball_collision_quat3d_identity();
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n=quat_normalize(q), p={0.0,v.x,v.y,v.z}, c={n.w,-n.x,-n.y,-n.z};
    const BallCollisionQuat3D r=quat_mul(quat_mul(n,p),c);
    return ball_collision_vec3(r.x,r.y,r.z);
}

static void integrate_orientation(BallRigidBody3D* body, double dt_s) {
    const BallCollisionQuat3D omega={0.0,body->angular_velocity_radps.x,body->angular_velocity_radps.y,body->angular_velocity_radps.z};
    const BallCollisionQuat3D derivative=quat_mul(omega,body->orientation);
    body->orientation=quat_normalize((BallCollisionQuat3D){body->orientation.w+0.5*dt_s*derivative.w,body->orientation.x+0.5*dt_s*derivative.x,body->orientation.y+0.5*dt_s*derivative.y,body->orientation.z+0.5*dt_s*derivative.z});
}

static const char* contact_feature(const BallRigid3DBoxStaticConvexRuntimeState* state, BallCollisionVec3 normal_from_box) {
    double best_score=-2.0; int best_face=-1;
    for(int i=0;i<state->static_hull.face_count;++i) {
        const BallCollisionVec3 outward=quat_rotate(state->static_hull_orientation,state->static_hull.faces[i].outward_normal);
        const double score=ball_collision_geometry_vec3_dot(normal_from_box,ball_collision_geometry_vec3_scale(outward,-1.0));
        if(score>best_score){best_score=score;best_face=i;}
    }
    if(best_face==3) return "slope";
    if(best_face==2) return "bottom";
    if(best_face==4) return "left_endcap";
    return "side_endcap";
}

bool ball_rigid3d_box_static_convex_runtime_state_init(const char* profile_name, BallRigid3DBoxStaticConvexRuntimeState* out_state) {
    if(out_state==NULL) return false;
    const char* profile=(profile_name!=NULL && profile_name[0]!='\0')?profile_name:"box_static_wedge_bounded_z_up_v2";
    if(!runtime_profile(profile)) return false;
    const bool z_up=strcmp(profile,"box_static_wedge_bounded_z_up_v2")==0;
    BallRigid3DBoxStaticConvexRuntimeState state={.profile_name=profile,.coordinate_system=z_up?"right_handed_z_up_meters":"right_handed_y_up_meters",.gravity_mps2=z_up?(BallCollisionVec3){0.0,0.0,-3.5}:(BallCollisionVec3){0.0,-3.5,0.0},.dt_s=1.0/60.0,.bounds_min_m=z_up?(BallCollisionVec3){-2.0,-2.0,0.0}:(BallCollisionVec3){-2.0,0.0,-2.0},.bounds_max_m=z_up?(BallCollisionVec3){2.0,2.0,3.0}:(BallCollisionVec3){2.0,3.0,2.0},.static_hull_position_m={0.15,0.72,0.0},.static_hull_orientation={1.0,0.0,0.0,0.0},.expected_slope_normal_from_box={-0.6,-0.8,0.0}};
    if(!ball_collision_convex_hull_3d_wedge_fixture(&state.static_hull)) return false;
    if(z_up) {
        BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
        BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
        for(int i=0;i<state.static_hull.vertex_count;++i) vertices[i]=map_vec(state.static_hull.local_vertices[i]);
        for(int i=0;i<state.static_hull.face_count;++i){faces[i]=state.static_hull.faces[i];faces[i].outward_normal=map_vec(faces[i].outward_normal);}
        BallCollisionConvexHull3D mapped;
        if(!ball_collision_convex_hull_3d_init(&mapped,state.static_hull.name,vertices,state.static_hull.vertex_count,faces,state.static_hull.face_count)) return false;
        state.static_hull=mapped;
        state.static_hull_position_m=map_vec(state.static_hull_position_m);
        state.expected_slope_normal_from_box=map_vec(state.expected_slope_normal_from_box);
    }
    /* Deliberately above/right of the ramp; zero initial spin makes the
       contact-generated angular response observable and auditable. */
    BallCollisionVec3 half=ball_collision_vec3(0.32,0.22,0.26),position=ball_collision_vec3(0.66,1.95,0.08),velocity=ball_collision_vec3(-0.46,-0.78,-0.04);
    if(z_up){half=map_half(half);position=map_vec(position);velocity=map_vec(velocity);}
    if(!ball_rigid_body_init_dynamic_3d(&state.dynamic_box,9701,ball_collision_shape_3d_box(half),position,velocity,1.8,ball_rigid_body_material_3d(0.0,0.0))) return false;
    state.dynamic_box.angular_velocity_radps=ball_collision_vec3(0.0,0.0,0.0);
    *out_state=state;
    return true;
}

bool ball_rigid3d_box_static_convex_runtime_state_step(BallRigid3DBoxStaticConvexRuntimeState* state) {
    if(state==NULL || !ball_rigid_body_validate_3d(&state->dynamic_box)) return false;
    BallRigidBody3D* body=&state->dynamic_box;
    body->velocity_mps=ball_collision_geometry_vec3_add(body->velocity_mps,ball_collision_geometry_vec3_scale(state->gravity_mps2,state->dt_s));
    body->position_m=ball_collision_geometry_vec3_add(body->position_m,ball_collision_geometry_vec3_scale(body->velocity_mps,state->dt_s));
    integrate_orientation(body,state->dt_s);

    const BallGjkShape3D box=ball_gjk_shape_3d_box(body->position_m,body->orientation,body->shape.data.box.half_extents_m);
    const BallGjkShape3D hull=ball_gjk_shape_3d_hull(&state->static_hull,state->static_hull_position_m,state->static_hull_orientation);
    BallConvexPenetrationResult3D contact;
    if(!ball_convex_penetration_3d(&box,&hull,40,&contact)) return false;
    if(contact.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP) {
        const char* feature=contact_feature(state,contact.normal_from_a_to_b);
        ++state->convex_contact_frames;
        state->latest_contact=contact;
        if(state->first_contact_feature==NULL) state->first_contact_feature=feature;
        if(strcmp(feature,"slope")==0) ++state->slope_contact_frames; else ++state->non_slope_contact_frames;
        if(!ball_rigid3d_solve_static_contact_point(body,&(BallRigid3DStaticContact){contact.solver_point_m,contact.normal_from_a_to_b,contact.penetration_depth_m,body->material.restitution},&state->latest_response)) return false;
        if(state->latest_response.response_applied) ++state->convex_response_events;
        if(ball_collision_geometry_vec3_length(state->latest_response.angular_velocity_delta_radps)>0.000001) ++state->angular_response_events;
    }
    BallRigid3DOrientedBoundsResult bounds;
    if(!ball_rigid3d_resolve_oriented_box_bounds(body,state->bounds_min_m,state->bounds_max_m,body->material.restitution,&bounds)) return false;
    state->wall_response_events+=bounds.response_count;
    if(!bounds.inside_bounds_after) ++state->containment_violations;
    const double linear_speed=ball_collision_geometry_vec3_length(body->velocity_mps);
    const double angular_speed=ball_collision_geometry_vec3_length(body->angular_velocity_radps);
    if(linear_speed>state->max_linear_speed_mps) state->max_linear_speed_mps=linear_speed;
    if(angular_speed>state->max_angular_speed_radps) state->max_angular_speed_radps=angular_speed;
    ++state->frame;
    return ball_rigid_body_validate_3d(body);
}

bool ball_rigid3d_box_static_convex_runtime_summary_init(const char* profile_name, BallRigid3DBoxStaticConvexRuntimeSummary* out_summary) {
    if(out_summary==NULL) return false;
    BallRigid3DBoxStaticConvexRuntimeState state;
    if(!ball_rigid3d_box_static_convex_runtime_state_init(profile_name,&state)) return false;
    for(int i=0;i<240;++i) if(!ball_rigid3d_box_static_convex_runtime_state_step(&state)) return false;
    *out_summary=(BallRigid3DBoxStaticConvexRuntimeSummary){.profile_name=state.profile_name,.coordinate_system=state.coordinate_system,.frames=state.frame,.convex_contact_frames=state.convex_contact_frames,.convex_response_events=state.convex_response_events,.wall_response_events=state.wall_response_events,.containment_violations=state.containment_violations,.slope_contact_frames=state.slope_contact_frames,.non_slope_contact_frames=state.non_slope_contact_frames,.angular_response_events=state.angular_response_events,.first_contact_feature=state.first_contact_feature,.final_inside_bounds=ball_rigid3d_oriented_box_inside_bounds(&state.dynamic_box,state.bounds_min_m,state.bounds_max_m),.final_position_m=state.dynamic_box.position_m,.final_velocity_mps=state.dynamic_box.velocity_mps,.latest_response=state.latest_response,.latest_contact=state.latest_contact};
    return true;
}

bool ball_rigid3d_box_static_convex_runtime_summary_write(const BallRigid3DBoxStaticConvexRuntimeSummary* summary, char* buffer, size_t buffer_size) {
    if(summary==NULL || buffer==NULL || buffer_size==0) return false;
    const int written=snprintf(buffer,buffer_size,"rigid3d_box_static_convex profile=%s coordinate_system=%s frames=%d first=%s slope=%d nonslope=%d responses=%d angular=%d walls=%d violations=%d inside=%d final=(%.3f,%.3f,%.3f)m",summary->profile_name,summary->coordinate_system,summary->frames,summary->first_contact_feature?summary->first_contact_feature:"none",summary->slope_contact_frames,summary->non_slope_contact_frames,summary->convex_response_events,summary->angular_response_events,summary->wall_response_events,summary->containment_violations,summary->final_inside_bounds,summary->final_position_m.x,summary->final_position_m.y,summary->final_position_m.z);
    return written>=0 && (size_t)written<buffer_size;
}
