#include "physics/rigid3d/rigid_obb_body_set_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static BallCollisionQuat3D set_quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z, a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x, a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
static BallCollisionVec3 set_y_up_to_z_up_vec(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, -v.z, v.y);
}
static BallCollisionVec3 set_y_up_to_z_up_half(BallCollisionVec3 v) {
    return ball_collision_vec3(v.x, v.z, v.y);
}
static BallCollisionQuat3D set_y_up_to_z_up_quat(BallCollisionQuat3D q) {
    const double h = 0.70710678118654752440;
    const BallCollisionQuat3D basis = {h, h, 0.0, 0.0};
    const BallCollisionQuat3D inverse = {h, -h, 0.0, 0.0};
    return set_quat_mul(set_quat_mul(basis, q), inverse);
}
static BallCollisionVec3 set_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const double l = sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    const BallCollisionQuat3D n = l > 0.0 ? (BallCollisionQuat3D){q.w/l,q.x/l,q.y/l,q.z/l} : ball_collision_quat3d_identity();
    const BallCollisionQuat3D r = set_quat_mul(set_quat_mul(n, (BallCollisionQuat3D){0,v.x,v.y,v.z}), (BallCollisionQuat3D){n.w,-n.x,-n.y,-n.z});
    return ball_collision_vec3(r.x,r.y,r.z);
}
static double set_component(BallCollisionVec3 v, int axis) { return axis == 0 ? v.x : axis == 1 ? v.y : v.z; }
static BallCollisionVec3 set_component_value(BallCollisionVec3 v, int axis, double value) { if (axis==0) v.x=value; else if(axis==1) v.y=value; else v.z=value; return v; }
static bool set_project_inside(BallRigidBody3D* body, BallCollisionVec3 min, BallCollisionVec3 max) {
    const BallCollisionVec3 h = body->shape.data.box.half_extents_m;
    for (int axis=0; axis<3; ++axis) {
        double low=INFINITY, high=-INFINITY;
        for (int sx=-1; sx<=1; sx+=2) for (int sy=-1; sy<=1; sy+=2) for (int sz=-1; sz<=1; sz+=2) {
            const BallCollisionVec3 p = ball_collision_geometry_vec3_add(body->position_m, set_rotate(body->orientation, ball_collision_vec3(sx*h.x,sy*h.y,sz*h.z)));
            const double c=set_component(p,axis); if(c<low)low=c; if(c>high)high=c;
        }
        double shift=0.0; if(low<set_component(min,axis)) shift=set_component(min,axis)-low; else if(high>set_component(max,axis)) shift=set_component(max,axis)-high;
        body->position_m=set_component_value(body->position_m,axis,set_component(body->position_m,axis)+shift);
    }
    return ball_rigid_body_validate_3d(body);
}
static void set_configure(BallRigid3DRotatingDynamicBoxRuntimeState* state, int id, BallCollisionVec3 p, BallCollisionVec3 v, BallCollisionVec3 w, BallCollisionVec3 h, double mass, BallCollisionQuat3D orientation) {
    (void)ball_rigid_body_init_dynamic_3d(&state->body,id,ball_collision_shape_3d_box(h),p,v,mass,ball_rigid_body_material_3d(0.72,0.0));
    state->body.orientation=orientation; state->body.angular_velocity_radps=w; state->body_initial=state->body; state->half_extents_m=h; state->restitution=0.72;
}
bool ball_rigid3d_obb_body_set_init_three_box(BallRigid3DObbBodySet3D* out_set) {
    return ball_rigid3d_obb_body_set_init_three_box_profile(
        "multi_box_oriented_bounded_z_up_v2", out_set);
}
bool ball_rigid3d_obb_body_set_init_three_box_profile(
    const char* profile_name, BallRigid3DObbBodySet3D* out_set) {
    if(out_set==NULL) return false;
    const bool unnamed = profile_name == NULL || profile_name[0] == '\0';
    const bool z_up = unnamed ||
        strcmp(profile_name, "multi_box_oriented_bounded_z_up_v2") == 0;
    if (!unnamed && !z_up &&
        strcmp(profile_name, "multi_box_oriented_bounded_v1") != 0)
        return false;
    BallRigid3DObbBodySet3D set={.body_count=3,.solver_passes_per_frame=2};
    for(int i=0;i<3;++i) if(!ball_rigid3d_rotating_dynamic_box_runtime_state_init(
        z_up ? "rotating_dynamic_box_bounded_z_up_v2" :
               "rotating_dynamic_box_bounded_v1", &set.bodies[i])) return false;
    set.bounds_min_m=set.bodies[0].bounds_min_m; set.bounds_max_m=set.bodies[0].bounds_max_m;
    BallCollisionVec3 p[3] = {ball_collision_vec3(-1.35,1.05,-1.05),ball_collision_vec3(1.25,1.10,-0.22),ball_collision_vec3(0.05,2.32,1.32)};
    BallCollisionVec3 v[3] = {ball_collision_vec3(1.03,0.06,0.42),ball_collision_vec3(-0.76,-0.04,-0.31),ball_collision_vec3(0.18,-0.42,-0.82)};
    BallCollisionVec3 w[3] = {ball_collision_vec3(0.83,0.37,-0.64),ball_collision_vec3(-0.43,0.69,0.37),ball_collision_vec3(0.48,-0.34,0.79)};
    BallCollisionVec3 h[3] = {ball_collision_vec3(0.46,0.26,0.32),ball_collision_vec3(0.40,0.29,0.28),ball_collision_vec3(0.34,0.24,0.38)};
    BallCollisionQuat3D q[3] = {{0.990,0.000,0.141,0.000},{0.996,0.087,0.000,0.000},{0.985,0.000,0.000,0.174}};
    const double mass[3] = {2.2, 1.8, 1.5};
    for (int i = 0; i < 3; ++i) {
        if (z_up) {
            p[i] = set_y_up_to_z_up_vec(p[i]);
            v[i] = set_y_up_to_z_up_vec(v[i]);
            w[i] = set_y_up_to_z_up_vec(w[i]);
            h[i] = set_y_up_to_z_up_half(h[i]);
            q[i] = set_y_up_to_z_up_quat(q[i]);
        }
        set_configure(&set.bodies[i], 9501 + i, p[i], v[i], w[i], h[i],
            mass[i], q[i]);
    }
    for(int a=0;a<set.body_count;++a) for(int b=a+1;b<set.body_count;++b) { BallOrientedBoxContactResult3D contact={0}; const int found=ball_contact_oriented_box_box_3d(set.bodies[a].body.id,&set.bodies[a].body.shape,set.bodies[a].body.position_m,set.bodies[a].body.orientation,set.bodies[b].body.id,&set.bodies[b].body.shape,set.bodies[b].body.position_m,set.bodies[b].body.orientation,&contact); if(found!=0) return false; set.initial_separated_pairs+=1; }
    *out_set=set; return true;
}
bool ball_rigid3d_obb_body_set_step(BallRigid3DObbBodySet3D* set) {
    if(set==NULL || set->body_count!=3) return false;
    for(int i=0;i<set->body_count;++i) if(!ball_rigid3d_rotating_dynamic_box_runtime_state_step(&set->bodies[i])) return false;
    set->frame=set->bodies[0].frame;
    for(int pass=0;pass<set->solver_passes_per_frame;++pass) for(int a=0;a<set->body_count;++a) for(int b=a+1;b<set->body_count;++b) {
        BallRigidBody3D* body_a=&set->bodies[a].body; BallRigidBody3D* body_b=&set->bodies[b].body; BallOrientedBoxContactResult3D contact={0};
        const int found=ball_contact_oriented_box_box_3d(body_a->id,&body_a->shape,body_a->position_m,body_a->orientation,body_b->id,&body_b->shape,body_b->position_m,body_b->orientation,&contact);
        if(found<0) return false; set->candidate_pairs+=1; if(found==0) continue; set->manifold_pairs+=1;
        BallRigid3DObbPairSolveResult result; if(!ball_rigid3d_obb_pair_solve(body_a,body_b,&contact,ball_rigid3d_obb_pair_solver_config(0.72),&result)) return false;
        set->response_events+=result.response_applied; set->angular_response_events+=result.angular_response_applied; set->latest_pair_result=result;
    }
    for(int i=0;i<set->body_count;++i) if(!set_project_inside(&set->bodies[i].body,set->bounds_min_m,set->bounds_max_m)) return false;
    return true;
}
