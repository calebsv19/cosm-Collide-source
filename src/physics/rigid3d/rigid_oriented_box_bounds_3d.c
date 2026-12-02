#include "physics/rigid3d/rigid_oriented_box_bounds_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) { return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w}; }
static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) { const double l=sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z); const BallCollisionQuat3D n=l>0.0?(BallCollisionQuat3D){q.w/l,q.x/l,q.y/l,q.z/l}:ball_collision_quat3d_identity(); const BallCollisionQuat3D p={0.0,v.x,v.y,v.z}; const BallCollisionQuat3D c={n.w,-n.x,-n.y,-n.z}; const BallCollisionQuat3D r=quat_mul(quat_mul(n,p),c); return ball_collision_vec3(r.x,r.y,r.z); }
static void box_corners(const BallRigidBody3D* body, BallCollisionVec3 out[8]) { const BallCollisionVec3 h=body->shape.data.box.half_extents_m; int index=0; for(int x=-1;x<=1;x+=2) for(int y=-1;y<=1;y+=2) for(int z=-1;z<=1;z+=2) out[index++]=ball_collision_geometry_vec3_add(body->position_m,quat_rotate(body->orientation,ball_collision_vec3(x*h.x,y*h.y,z*h.z))); }

bool ball_rigid3d_oriented_box_inside_bounds(const BallRigidBody3D* body, BallCollisionVec3 lo, BallCollisionVec3 hi) {
    if (body == NULL || body->shape.kind != BALL_COLLISION_SHAPE_3D_BOX) return false;
    BallCollisionVec3 corners[8]; box_corners(body, corners);
    for (int i=0;i<8;++i) if (corners[i].x < lo.x-1e-7 || corners[i].x > hi.x+1e-7 || corners[i].y < lo.y-1e-7 || corners[i].y > hi.y+1e-7 || corners[i].z < lo.z-1e-7 || corners[i].z > hi.z+1e-7) return false;
    return true;
}

bool ball_rigid3d_resolve_oriented_box_bounds(BallRigidBody3D* body, BallCollisionVec3 lo, BallCollisionVec3 hi, double restitution, BallRigid3DOrientedBoundsResult* out) {
    if (body==NULL || out==NULL || body->shape.kind!=BALL_COLLISION_SHAPE_3D_BOX) return false;
    memset(out,0,sizeof(*out));
    /* One selected worst corner per face per simulation step. Re-solving the
       same face after rotating contact impulses turns this bounded support
       helper into an uncontrolled micro-iteration loop and can inject energy.
       The correction slightly clears the plane, so the next fixed step can
       choose a newly exposed corner deterministically. */
    for (int face=0; face<6; ++face) {
        BallCollisionVec3 corners[8]; box_corners(body,corners); const int axis=face/2; const bool maximum=(face%2)!=0; const double bound=axis==0?(maximum?hi.x:lo.x):axis==1?(maximum?hi.y:lo.y):(maximum?hi.z:lo.z);
        double worst=0.0; BallCollisionVec3 point=corners[0];
        for(int i=0;i<8;++i){ const double value=axis==0?corners[i].x:axis==1?corners[i].y:corners[i].z; const double penetration=maximum?value-bound:bound-value; if(penetration>worst){worst=penetration;point=corners[i];} }
        if(!(worst>0.0)) continue;
        BallCollisionVec3 normal=ball_collision_vec3(0.0,0.0,0.0); if(axis==0) normal.x=maximum?1.0:-1.0; if(axis==1) normal.y=maximum?1.0:-1.0; if(axis==2) normal.z=maximum?1.0:-1.0;
        BallRigid3DStaticContactResult result;
        if(!ball_rigid3d_solve_static_contact_point(body,&(BallRigid3DStaticContact){point,normal,(worst / 0.92) * 1.001,restitution},&result)) return false;
        ++out->contact_count; if(result.response_applied)++out->response_count; if(result.correction_applied)++out->correction_count;
    }
    out->inside_bounds_after=ball_rigid3d_oriented_box_inside_bounds(body,lo,hi);
    return true;
}
