#include "physics/rigid3d/rigid_compound_body_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include <math.h>
#include "physics/collision3d/collision_convex_broadphase_3d.h"
static BallCollisionQuat3D mul(BallCollisionQuat3D a,BallCollisionQuat3D b){return(BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v){BallCollisionVec3 u={q.x,q.y,q.z};BallCollisionVec3 uv=ball_collision_geometry_vec3_cross(u,v),uuv=ball_collision_geometry_vec3_cross(u,uv);return ball_collision_geometry_vec3_add(v,ball_collision_geometry_vec3_add(ball_collision_geometry_vec3_scale(uv,2*q.w),ball_collision_geometry_vec3_scale(uuv,2)));}
static bool diagonal(const BallCollisionCompoundAsset3D*c){if(!ball_collision_compound_asset_3d_validate(c))return false;for(int i=0;i<3;++i)for(int j=0;j<3;++j)if(i!=j&&fabs(c->unit_mass_inertia_center_m2.m[i][j])>1e-8)return false;return true;}
static BallCollisionVec3 proxy(const BallCollisionCompoundAsset3D*c){BallCollisionVec3 lo=ball_collision_geometry_vec3_sub(c->local_aabb.min_m,c->local_center_of_mass_m),hi=ball_collision_geometry_vec3_sub(c->local_aabb.max_m,c->local_center_of_mass_m);return ball_collision_vec3(fmax(fabs(lo.x),fabs(hi.x)),fmax(fabs(lo.y),fabs(hi.y)),fmax(fabs(lo.z),fabs(hi.z)));}
bool ball_rigid3d_compound_body_init_dynamic(BallRigid3DCompoundBody*out,int id,const BallCollisionCompoundAsset3D*c,BallCollisionVec3 center,BallCollisionVec3 velocity,double mass,BallRigidBodyMaterial3D material){if(!out||!diagonal(c)||!(mass>0))return false;BallRigid3DCompoundBody r={.compound=c};if(!ball_rigid_body_init_dynamic_3d(&r.body,id,ball_collision_shape_3d_box(proxy(c)),center,velocity,mass,material))return false;r.body.inertia_kg_m2=ball_collision_vec3(mass*c->unit_mass_inertia_center_m2.m[0][0],mass*c->unit_mass_inertia_center_m2.m[1][1],mass*c->unit_mass_inertia_center_m2.m[2][2]);r.body.inverse_inertia=ball_collision_vec3(1/r.body.inertia_kg_m2.x,1/r.body.inertia_kg_m2.y,1/r.body.inertia_kg_m2.z);if(!ball_rigid_body_validate_3d(&r.body))return false;*out=r;return true;}
bool ball_rigid3d_compound_body_init_static(BallRigid3DCompoundBody*out,int id,const BallCollisionCompoundAsset3D*c,BallCollisionVec3 center,BallCollisionQuat3D orientation,BallRigidBodyMaterial3D material){if(!out||!diagonal(c))return false;BallRigid3DCompoundBody r={.compound=c};if(!ball_rigid_body_init_static_3d(&r.body,id,ball_collision_shape_3d_box(proxy(c)),center,orientation,material))return false;*out=r;return true;}
bool ball_rigid3d_compound_body_validate(const BallRigid3DCompoundBody*b){return b&&(!b->static_surface||(b->body.is_static&&b->analytic_sphere_radius_m==0&&ball_collision_static_mesh_3d_validate(b->static_surface)))&&diagonal(b->compound)&&isfinite(b->analytic_sphere_radius_m)&&b->analytic_sphere_radius_m>=0&&(b->analytic_sphere_radius_m==0||b->compound->child_count==1&&b->body.shape.kind==BALL_COLLISION_SHAPE_3D_SPHERE&&b->body.shape.data.sphere.radius_m==b->analytic_sphere_radius_m)&&ball_rigid_body_validate_3d(&b->body);}
bool ball_rigid3d_compound_body_child_shape_after_validation(const BallRigid3DCompoundBody*b,size_t i,BallGjkShape3D*out){if(!out||!b||!b->compound)return false;
if(b->static_surface){BallCollisionStaticMesh3D mesh=*b->static_surface;mesh.position_m=b->body.position_m;mesh.orientation=b->body.orientation;BallCollisionVec3 v[3],normal;if(!ball_collision_static_mesh_3d_triangle_world(&mesh,i,v,&normal))return false;*out=ball_gjk_shape_3d_triangle(v[0],v[1],v[2]);return ball_gjk_shape_3d_validate(out);}
if(i>=b->compound->child_count)return false;if(b->analytic_sphere_radius_m>0){*out=ball_gjk_shape_3d_sphere(b->body.position_m,b->analytic_sphere_radius_m);return ball_gjk_shape_3d_validate(out);}const BallCollisionCompoundChild3D*c=&b->compound->children[i];BallCollisionVec3 local=ball_collision_geometry_vec3_sub(c->local_position_m,b->compound->local_center_of_mass_m);BallCollisionVec3 world=ball_collision_geometry_vec3_add(b->body.position_m,rotate(b->body.orientation,local));*out=ball_gjk_shape_3d_convex_asset(c->asset,world,mul(b->body.orientation,c->local_orientation));return ball_gjk_shape_3d_validate(out);}

bool ball_rigid3d_compound_body_child_shape(const BallRigid3DCompoundBody*b,size_t i,BallGjkShape3D*out){
 if(!out||!ball_rigid3d_compound_body_validate(b))return false;
 return ball_rigid3d_compound_body_child_shape_after_validation(b,i,out);
}

bool ball_rigid3d_compound_body_broad_bounds(const BallRigid3DCompoundBody *b,double padding,BallCollisionAabb3D *out) {
 if(!b||!b->compound||!out||!isfinite(padding)||padding<0)return false;
 BallCollisionVec3 lo=ball_collision_geometry_vec3_sub(b->compound->local_aabb.min_m,b->compound->local_center_of_mass_m),hi=ball_collision_geometry_vec3_sub(b->compound->local_aabb.max_m,b->compound->local_center_of_mass_m);
 if(b->static_surface){lo=b->static_surface->source->local_bounds.min_m;hi=b->static_surface->source->local_bounds.max_m;}
 BallCollisionVec3 half=ball_collision_vec3(fmax(fabs(lo.x),fabs(hi.x)),fmax(fabs(lo.y),fabs(hi.y)),fmax(fabs(lo.z),fabs(hi.z)));
 if(b->analytic_sphere_radius_m>0)half=(BallCollisionVec3){b->analytic_sphere_radius_m,b->analytic_sphere_radius_m,b->analytic_sphere_radius_m};
 BallGjkShape3D carrier=ball_gjk_shape_3d_box(b->body.position_m,b->body.orientation,half);
 return ball_collision_convex_broadphase_3d_shape_aabb(&carrier,padding,out);
}
