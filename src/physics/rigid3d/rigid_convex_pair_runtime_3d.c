#include "physics/rigid3d/rigid_convex_pair_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool profile_ok(const char* name){return name!=NULL&&(strcmp(name,"convex_pair_bounded_v1")==0||strcmp(name,"convex_pair_bounded_z_up_v2")==0);}
static BallCollisionVec3 map_vec(BallCollisionVec3 v){return ball_collision_vec3(v.x,-v.z,v.y);}
static bool map_hull(BallCollisionConvexHull3D* hull){
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    for(int i=0;i<hull->vertex_count;++i)vertices[i]=map_vec(hull->local_vertices[i]);
    for(int i=0;i<hull->face_count;++i){faces[i]=hull->faces[i];faces[i].outward_normal=map_vec(faces[i].outward_normal);}
    BallCollisionConvexHull3D mapped;
    if(!ball_collision_convex_hull_3d_init(&mapped,hull->name,vertices,hull->vertex_count,faces,hull->face_count))return false;
    *hull=mapped;return true;
}
/* This is only a numerical residue threshold; contact persistence and
 * manifold reduction own any larger resting-contact policy. */
static const double CONVEX_PAIR_RESTING_SLOP_M=0.0001;
static BallCollisionQuat3D qmul(BallCollisionQuat3D a,BallCollisionQuat3D b){return(BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
static void integrate(BallRigidBody3D* body,double dt){const double w=ball_collision_geometry_vec3_length(body->angular_velocity_radps);if(!(w>0.0))return;const double half=.5*w*dt,s=sin(half)/w;const BallCollisionQuat3D d={cos(half),body->angular_velocity_radps.x*s,body->angular_velocity_radps.y*s,body->angular_velocity_radps.z*s};const BallCollisionQuat3D q=qmul(d,body->orientation);const double l=sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);body->orientation=(BallCollisionQuat3D){q.w/l,q.x/l,q.y/l,q.z/l};}
static void record_speeds(BallRigid3DConvexPairRuntimeState* s){const double linear=fmax(ball_collision_geometry_vec3_length(s->body_a.body.velocity_mps),ball_collision_geometry_vec3_length(s->body_b.body.velocity_mps));const double angular=fmax(ball_collision_geometry_vec3_length(s->body_a.body.angular_velocity_radps),ball_collision_geometry_vec3_length(s->body_b.body.angular_velocity_radps));if(linear>s->max_linear_speed_mps)s->max_linear_speed_mps=linear;if(angular>s->max_angular_speed_radps)s->max_angular_speed_radps=angular;}

bool ball_rigid3d_convex_pair_runtime_state_init(const char* profile,BallRigid3DConvexPairRuntimeState* out){if(out==NULL)return false;const char* p=(profile&&profile[0])?profile:"convex_pair_bounded_z_up_v2";if(!profile_ok(p))return false;const bool z_up=strcmp(p,"convex_pair_bounded_z_up_v2")==0;BallCollisionConvexHull3D wedge,beveled;if(!ball_collision_convex_hull_3d_wedge_fixture(&wedge)||!ball_collision_convex_hull_3d_beveled_box_fixture(&beveled)||(z_up&&(!map_hull(&wedge)||!map_hull(&beveled))))return false;/* retain one immutable fixture pair per coordinate profile */static BallCollisionConvexHull3D stored_wedge[2],stored_beveled[2];const int fixture_index=z_up?1:0;stored_wedge[fixture_index]=wedge;stored_beveled[fixture_index]=beveled;BallRigid3DConvexPairRuntimeState s={.profile_name=p,.coordinate_system=z_up?"right_handed_z_up_meters":"right_handed_y_up_meters",.dt_s=1.0/120.0};const BallRigidBodyMaterial3D material=ball_rigid_body_material_3d(0.0,0.55);const BallCollisionVec3 position_a=ball_collision_vec3(-1.10,.03,0),velocity_a=ball_collision_vec3(1.05,0,.12),position_b=ball_collision_vec3(1.10,-.03,0),velocity_b=ball_collision_vec3(-.55,0,-.08);if(!ball_rigid3d_convex_body_init_dynamic(&s.body_a,9951,&stored_wedge[fixture_index],z_up?map_vec(position_a):position_a,z_up?map_vec(velocity_a):velocity_a,1.5,material)||!ball_rigid3d_convex_body_init_dynamic(&s.body_b,9952,&stored_beveled[fixture_index],z_up?map_vec(position_b):position_b,z_up?map_vec(velocity_b):velocity_b,1.8,material))return false;*out=s;return true;}
bool ball_rigid3d_convex_pair_runtime_state_step(BallRigid3DConvexPairRuntimeState* s){
    if(s==NULL||!ball_rigid3d_convex_body_validate(&s->body_a)||!ball_rigid3d_convex_body_validate(&s->body_b))return false;
    if(s->contact_visual_frames_remaining>0)--s->contact_visual_frames_remaining;
    BallRigidBody3D* a=&s->body_a.body,*b=&s->body_b.body;
    if(!s->contact_cache.frame_initialized)ball_rigid3d_contact_cache_init(&s->contact_cache);
    if(!ball_rigid3d_contact_cache_advance(&s->contact_cache,(unsigned long)s->frame))return false;
    a->position_m=ball_collision_geometry_vec3_add(a->position_m,ball_collision_geometry_vec3_scale(a->velocity_mps,s->dt_s));
    b->position_m=ball_collision_geometry_vec3_add(b->position_m,ball_collision_geometry_vec3_scale(b->velocity_mps,s->dt_s));
    integrate(a,s->dt_s);integrate(b,s->dt_s);
    bool contacted=false;
    BallGjkShape3D sa,sb;
    if(!ball_rigid3d_convex_body_gjk_shape(&s->body_a,&sa)||!ball_rigid3d_convex_body_gjk_shape(&s->body_b,&sb)||!ball_convex_penetration_3d(&sa,&sb,40,&s->latest_contact))return false;
    if(s->latest_contact.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP && s->latest_contact.penetration_depth_m>CONVEX_PAIR_RESTING_SLOP_M){
        contacted=true;
        BallConvexSupportManifold3D manifold;
        if(!ball_convex_support_manifold_3d(&sa,&sb,&s->latest_contact,&manifold))return false;
        s->latest_manifold=manifold;
        s->contact_visual_frames_remaining=12;
        ++s->manifold_builds;
        if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A||manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B)++s->face_manifold_builds;
        else if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)++s->edge_manifold_builds;
        else if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK)++s->fallback_manifold_builds;
        if(manifold.point_count>=2)++s->two_point_manifold_frames;
        if(manifold.point_count>s->max_manifold_point_count)s->max_manifold_point_count=manifold.point_count;
        const BallCollisionVec3 angular_a_before=a->angular_velocity_radps;
        const BallCollisionVec3 angular_b_before=b->angular_velocity_radps;
        BallRigid3DConvexManifoldSolverConfig config=ball_rigid3d_convex_manifold_solver_default_config();
        config.restitution=0.20;
        config.enable_friction=true;
        config.friction_coefficient=sqrt(a->material.friction*b->material.friction);
        if(!ball_rigid3d_solve_convex_manifold(a,b,&manifold,&s->contact_cache,(unsigned long)s->frame,&config,&s->latest_response))return false;
        if(s->latest_response.response_applied)s->response_events+=manifold.point_count;
        if(s->latest_response.warm_started_points>0)++s->warm_started_frames;
        if(s->latest_response.friction_applied)++s->friction_response_frames;
        s->sticking_points+=s->latest_response.sticking_points;
        s->sliding_points+=s->latest_response.sliding_points;
        s->friction_clamped_points+=s->latest_response.friction_clamped_points;
        s->exact_cache_matches+=s->latest_response.exact_cache_matches;
        s->anchor_cache_matches+=s->latest_response.anchor_cache_matches;
        if(ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(a->angular_velocity_radps,angular_a_before))>1e-6||ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(b->angular_velocity_radps,angular_b_before))>1e-6)s->angular_response_events+=manifold.point_count;
    }
    if(contacted){if(s->current_consecutive_contact_frames==0)++s->contact_run_count;++s->current_consecutive_contact_frames;if(s->current_consecutive_contact_frames>s->max_consecutive_contact_frames)s->max_consecutive_contact_frames=s->current_consecutive_contact_frames;++s->contact_frames;}else s->current_consecutive_contact_frames=0;
    record_speeds(s);++s->frame;return ball_rigid3d_convex_body_validate(&s->body_a)&&ball_rigid3d_convex_body_validate(&s->body_b);
}
bool ball_rigid3d_convex_pair_runtime_summary_init(const char* profile,BallRigid3DConvexPairRuntimeSummary* out){if(out==NULL)return false;BallRigid3DConvexPairRuntimeState s;if(!ball_rigid3d_convex_pair_runtime_state_init(profile,&s))return false;for(int i=0;i<180;++i)if(!ball_rigid3d_convex_pair_runtime_state_step(&s))return false;*out=(BallRigid3DConvexPairRuntimeSummary){.profile_name=s.profile_name,.coordinate_system=s.coordinate_system,.frames=s.frame,.contact_frames=s.contact_frames,.response_events=s.response_events,.angular_response_events=s.angular_response_events,.manifold_builds=s.manifold_builds,.face_manifold_builds=s.face_manifold_builds,.edge_manifold_builds=s.edge_manifold_builds,.fallback_manifold_builds=s.fallback_manifold_builds,.max_manifold_point_count=s.max_manifold_point_count,.contact_run_count=s.contact_run_count,.max_consecutive_contact_frames=s.max_consecutive_contact_frames,.warm_started_frames=s.warm_started_frames,.friction_response_frames=s.friction_response_frames,.sticking_points=s.sticking_points,.sliding_points=s.sliding_points,.friction_clamped_points=s.friction_clamped_points,.exact_cache_matches=s.exact_cache_matches,.anchor_cache_matches=s.anchor_cache_matches,.max_linear_speed_mps=s.max_linear_speed_mps,.max_angular_speed_radps=s.max_angular_speed_radps,.final_a_position_m=s.body_a.body.position_m,.final_b_position_m=s.body_b.body.position_m};return true;}
bool ball_rigid3d_convex_pair_runtime_summary_write(const BallRigid3DConvexPairRuntimeSummary* s,char* b,size_t n){if(s==NULL||b==NULL||n==0)return false;const int w=snprintf(b,n,"rigid3d_convex_pair profile=%s coordinate_system=%s frames=%d contacts=%d responses=%d angular=%d manifolds=%d face=%d edge=%d fallback=%d max_points=%d runs=%d max_run=%d warm=%d friction_frames=%d stick=%d slide=%d clamped=%d exact=%d anchor=%d peak=(%.3f,%.3f)",s->profile_name,s->coordinate_system,s->frames,s->contact_frames,s->response_events,s->angular_response_events,s->manifold_builds,s->face_manifold_builds,s->edge_manifold_builds,s->fallback_manifold_builds,s->max_manifold_point_count,s->contact_run_count,s->max_consecutive_contact_frames,s->warm_started_frames,s->friction_response_frames,s->sticking_points,s->sliding_points,s->friction_clamped_points,s->exact_cache_matches,s->anchor_cache_matches,s->max_linear_speed_mps,s->max_angular_speed_radps);return w>=0&&(size_t)w<n;}
