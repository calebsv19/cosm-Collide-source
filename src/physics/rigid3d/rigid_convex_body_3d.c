#include "physics/rigid3d/rigid_convex_body_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) { return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w}; }
static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) { const double l=sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z); const BallCollisionQuat3D n=l>0.0?(BallCollisionQuat3D){q.w/l,q.x/l,q.y/l,q.z/l}:ball_collision_quat3d_identity(); const BallCollisionQuat3D p={0,v.x,v.y,v.z},c={n.w,-n.x,-n.y,-n.z},r=quat_mul(quat_mul(n,p),c); return ball_collision_vec3(r.x,r.y,r.z); }
static BallCollisionVec3 aabb_half_extents(const BallCollisionConvexHull3D* hull) { return ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_sub(hull->local_aabb.max_m,hull->local_aabb.min_m),0.5); }
static BallCollisionVec3 sampled_vertex_inertia(const BallCollisionConvexHull3D* hull, double mass) { BallCollisionVec3 inertia={0,0,0}; const double point_mass=mass/(double)hull->vertex_count; for(int i=0;i<hull->vertex_count;++i){const BallCollisionVec3 r=ball_collision_geometry_vec3_sub(hull->local_vertices[i],hull->local_centroid_m); inertia.x+=point_mass*(r.y*r.y+r.z*r.z); inertia.y+=point_mass*(r.x*r.x+r.z*r.z); inertia.z+=point_mass*(r.x*r.x+r.y*r.y);} return inertia; }
static bool set_dynamic_inertia(BallRigidBody3D* body,const BallCollisionConvexHull3D* hull,double mass){const BallCollisionVec3 inertia=sampled_vertex_inertia(hull,mass);if(!(inertia.x>0&&inertia.y>0&&inertia.z>0))return false;body->inertia_kg_m2=inertia;body->inverse_inertia=ball_collision_vec3(1.0/inertia.x,1.0/inertia.y,1.0/inertia.z);return ball_rigid_body_validate_3d(body);}

bool ball_rigid3d_convex_body_init_dynamic(BallRigid3DConvexBody* out,int id,const BallCollisionConvexHull3D* hull,BallCollisionVec3 center,BallCollisionVec3 velocity,double mass,BallRigidBodyMaterial3D material){if(out==NULL||!ball_collision_convex_hull_3d_validate(hull))return false;BallRigid3DConvexBody result={.hull=hull};if(!ball_rigid_body_init_dynamic_3d(&result.body,id,ball_collision_shape_3d_box(aabb_half_extents(hull)),center,velocity,mass,material)||!set_dynamic_inertia(&result.body,hull,mass))return false;*out=result;return true;}
bool ball_rigid3d_convex_body_init_static(BallRigid3DConvexBody* out,int id,const BallCollisionConvexHull3D* hull,BallCollisionVec3 center,BallCollisionQuat3D orientation,BallRigidBodyMaterial3D material){if(out==NULL||!ball_collision_convex_hull_3d_validate(hull))return false;BallRigid3DConvexBody result={.hull=hull};if(!ball_rigid_body_init_static_3d(&result.body,id,ball_collision_shape_3d_box(aabb_half_extents(hull)),center,orientation,material))return false;*out=result;return true;}
bool ball_rigid3d_convex_body_validate(const BallRigid3DConvexBody* body){return body!=NULL&&ball_collision_convex_hull_3d_validate(body->hull)&&ball_rigid_body_validate_3d(&body->body);}
bool ball_rigid3d_body_gjk_shape(
    const BallRigidBody3D* body,
    const BallCollisionConvexHull3D* optional_hull,
    BallGjkShape3D* out) {
    if (out == NULL || !ball_rigid_body_validate_3d(body) ||
        body->shape.kind == BALL_COLLISION_SHAPE_3D_PLANE ||
        (optional_hull != NULL &&
         (body->shape.kind != BALL_COLLISION_SHAPE_3D_BOX ||
          !ball_collision_convex_hull_3d_validate(optional_hull)))) return false;
    if (optional_hull != NULL) {
        const BallCollisionVec3 origin = ball_collision_geometry_vec3_sub(
            body->position_m,
            quat_rotate(body->orientation, optional_hull->local_centroid_m));
        *out = ball_gjk_shape_3d_hull(
            optional_hull, origin, body->orientation);
    } else if (body->shape.kind == BALL_COLLISION_SHAPE_3D_SPHERE) {
        *out = ball_gjk_shape_3d_sphere(
            body->position_m, body->shape.data.sphere.radius_m);
    } else if (body->shape.kind == BALL_COLLISION_SHAPE_3D_BOX) {
        *out = ball_gjk_shape_3d_box(
            body->position_m, body->orientation,
            body->shape.data.box.half_extents_m);
    } else return false;
    return ball_gjk_shape_3d_validate(out);
}
bool ball_rigid3d_convex_body_gjk_shape(const BallRigid3DConvexBody* body,BallGjkShape3D* out){return body!=NULL&&ball_rigid3d_convex_body_validate(body)&&ball_rigid3d_body_gjk_shape(&body->body,body->hull,out);}
