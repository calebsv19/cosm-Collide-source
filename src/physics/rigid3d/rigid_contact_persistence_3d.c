#include "physics/rigid3d/rigid_contact_persistence_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

bool ball_rigid3d_contact_persistence_select_normal(BallRigid3DContactPersistence* cache,int a,int b,BallCollisionVec3 generated,double minimum_alignment,BallCollisionVec3* out,bool* reused){
    BallCollisionVec3 normal;
    if(cache==NULL||out==NULL||reused==NULL||a==b||!isfinite(minimum_alignment)||minimum_alignment<0.0||minimum_alignment>1.0||!ball_collision_geometry_vec3_normalize(generated,&normal))return false;
    *reused=false;
    if(cache->active&&cache->body_a_id==a&&cache->body_b_id==b&&ball_collision_geometry_vec3_dot(cache->normal_from_a_to_b,normal)>=minimum_alignment){
        ++cache->consecutive_frames;++cache->reused_normal_frames;*out=cache->normal_from_a_to_b;*reused=true;return true;
    }
    *cache=(BallRigid3DContactPersistence){.active=true,.body_a_id=a,.body_b_id=b,.normal_from_a_to_b=normal,.consecutive_frames=1};*out=normal;return true;
}
void ball_rigid3d_contact_persistence_clear(BallRigid3DContactPersistence* cache){if(cache!=NULL)memset(cache,0,sizeof(*cache));}
