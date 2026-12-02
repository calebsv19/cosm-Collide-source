#include "physics/rigid3d/rigid_compound_contact_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include "physics/rigid3d/rigid_compound_queries_validated_3d.h"
#include <math.h>
#include "physics/rigid3d/rigid_static_surface_pair_3d.h"
#include <stdlib.h>
#include <string.h>
enum { RAW_CAPACITY = BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS*BALL_CONVEX_MANIFOLD_3D_MAX_POINTS };
static uint64_t hash_bytes(uint64_t h,const char*s){for(;*s;++s){h^=(unsigned char)*s;h*=UINT64_C(1099511628211);}return h;}
static uint64_t key(const BallRigid3DCompoundBody*a,const BallRigid3DCompoundBody*b,size_t ia,size_t ib,unsigned int feature){uint64_t h=UINT64_C(1469598103934665603);h=hash_bytes(h,a->compound->children[ia].child_id);h^=0xff;h*=UINT64_C(1099511628211);h=hash_bytes(h,b->compound->children[ib].child_id);for(int i=0;i<4;++i){h^=(feature>>(i*8))&0xff;h*=UINT64_C(1099511628211);}return h?h:1;}
#include "physics/rigid3d/rigid_compound_planar_contacts_3d.inc"
static bool precedes(const BallRigidCompoundContactPoint3D*a,const BallRigidCompoundContactPoint3D*b){if(a->penetration_depth_m!=b->penetration_depth_m)return a->penetration_depth_m>b->penetration_depth_m;return a->feature_key<b->feature_key;}
bool ball_rigid3d_compound_contacts_3d_after_validation(const BallRigid3DCompoundBody*a,const BallRigid3DCompoundBody*b,const BallRigidCompoundCandidateSet3D*c,BallRigidCompoundContactSet3D*out){if(!out)return false;memset(out,0,sizeof(*out));if(!a||!b||!a->compound||!b->compound||!c||c->pair_count>BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS)return false;if(a->static_surface||b->static_surface)return ball_rigid3d_static_surface_contacts_after_validation(a,b,c,out);BallRigidCompoundContactPoint3D*raw=calloc(RAW_CAPACITY,sizeof(*raw));if(!raw)return false;size_t raw_count=0;for(size_t p=0;p<c->pair_count;++p){size_t ia=c->pairs[p].child_a,ib=c->pairs[p].child_b;if(ia>=a->compound->child_count||ib>=b->compound->child_count){free(raw);return false;}BallGjkShape3D sa,sb;BallConvexPenetrationResult3D penetration;BallConvexSupportManifold3D manifold;++out->child_pairs_tested;if(!ball_rigid3d_compound_body_child_shape_after_validation(a,ia,&sa)||!ball_rigid3d_compound_body_child_shape_after_validation(b,ib,&sb)||!ball_convex_penetration_3d(&sa,&sb,0,&penetration)){free(raw);return false;}if(penetration.kind!=BALL_CONVEX_PENETRATION_3D_OVERLAP)continue;if(!ball_convex_support_manifold_3d(&sa,&sb,&penetration,&manifold)){free(raw);return false;}++out->overlapping_child_pairs;for(int i=0;i<manifold.point_count;++i){if(raw_count>=RAW_CAPACITY){free(raw);return false;}raw[raw_count++]=(BallRigidCompoundContactPoint3D){.feature_key=key(a,b,ia,ib,manifold.points[i].feature_id),.child_a=ia,.child_b=ib,.point_m=manifold.points[i].point_m,.normal_from_a_to_b=manifold.normal_from_a_to_b,.penetration_depth_m=manifold.points[i].penetration_depth_m};}}
out->raw_points=raw_count;for(size_t i=0;i<raw_count;++i){bool duplicate=false;for(size_t j=0;j<i;++j){double distance=ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(raw[i].point_m,raw[j].point_m));double alignment=ball_collision_geometry_vec3_dot(raw[i].normal_from_a_to_b,raw[j].normal_from_a_to_b);if(distance<=1e-6&&alignment>=1-1e-7){duplicate=true;if(precedes(&raw[i],&raw[j]))raw[j]=raw[i];break;}}if(duplicate){++out->merged_points;raw[i].feature_key=0;}}
out->unique_points=out->raw_points-out->merged_points;if(out->unique_points>BALL_RIGID_COMPOUND_3D_MAX_CONTACTS && ball_rigid3d_compound_planar_contacts_3d(a,b,raw,raw_count,out)){free(raw);return true;}for(size_t i=1;i<raw_count;++i){BallRigidCompoundContactPoint3D v=raw[i];size_t j=i;while(j>0&&precedes(&v,&raw[j-1])){raw[j]=raw[j-1];--j;}raw[j]=v;}for(size_t i=0;i<raw_count&&out->contact_count<BALL_RIGID_COMPOUND_3D_MAX_CONTACTS;++i)if(raw[i].feature_key)out->contacts[out->contact_count++]=raw[i];out->dropped_points=out->unique_points-out->contact_count;out->capacity_pressure=out->dropped_points>0;free(raw);return true;}

bool ball_rigid3d_compound_contacts_3d(const BallRigid3DCompoundBody*a,
 const BallRigid3DCompoundBody*b,const BallRigidCompoundCandidateSet3D*c,
 BallRigidCompoundContactSet3D*out){
 if(!out)return false;
 if(!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b)){
  memset(out,0,sizeof(*out));return false;
 }
 return ball_rigid3d_compound_contacts_3d_after_validation(a,b,c,out);
}
