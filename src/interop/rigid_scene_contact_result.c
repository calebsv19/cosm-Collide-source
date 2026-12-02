#include "interop/rigid_scene_contact_advance.h"
#include <math.h>
#include <string.h>
typedef struct ChildPairs {
    bool bits[BALL_RIGID_SCENE_RUNTIME_CHILDREN * BALL_RIGID_SCENE_RUNTIME_CHILDREN];
    bool valid;
} ChildPairs;
static ChildPairs child_pairs(const BallRigidCompoundContactSet3D *c) {
    ChildPairs result={0};
    for(size_t i=0;i<c->contact_count;++i) {
        size_t a=c->contacts[i].child_a,b=c->contacts[i].child_b;
        if(a>=BALL_RIGID_SCENE_RUNTIME_CHILDREN||b>=BALL_RIGID_SCENE_RUNTIME_CHILDREN)
            return (ChildPairs){0};
        result.bits[a*BALL_RIGID_SCENE_RUNTIME_CHILDREN+b]=true;
        result.valid=true;
    }
    return result;
}
static bool same_child_pairs(const BallRigidCompoundContactSet3D *c,
                             const ChildPairs *signature,bool connected) {
    ChildPairs other=child_pairs(c);
    if(!other.valid)return false;
    if(!connected)return !memcmp(other.bits,signature->bits,sizeof(other.bits));
    for(size_t i=0;i<sizeof(other.bits)/sizeof(other.bits[0]);i++)if(other.bits[i]&&signature->bits[i])return true;
    return false;
}
/* Preserve complete first-seen witness groups for every newly linked child
 * pair. These are output-history representatives, never solver/cache input.
 * A continuous source manifold may change child membership at a seam. */
static bool append_lineage(BallRigidCompoundContactSet3D *to,const BallRigidCompoundContactSet3D *from) {
 size_t original=to->contact_count,needed=0;
 for(size_t i=0;i<from->contact_count;i++) {
  bool known=false;for(size_t j=0;j<original;j++)if(to->contacts[j].child_a==from->contacts[i].child_a&&to->contacts[j].child_b==from->contacts[i].child_b){known=true;break;}
  if(!known)needed++;
 }
 if(needed>BALL_RIGID_COMPOUND_3D_MAX_CONTACTS-original)return false;
 for(size_t i=0;i<from->contact_count;i++) {
  bool known=false;for(size_t j=0;j<original;j++)if(to->contacts[j].child_a==from->contacts[i].child_a&&to->contacts[j].child_b==from->contacts[i].child_b){known=true;break;}
  if(!known)to->contacts[to->contact_count++]=from->contacts[i];
 }
 to->raw_points+=needed;to->unique_points+=needed;
 size_t pairs=0;
 for(size_t i=0;i<to->contact_count;i++) {
  bool first=true;for(size_t j=0;j<i;j++)if(to->contacts[j].child_a==to->contacts[i].child_a&&to->contacts[j].child_b==to->contacts[i].child_b){first=false;break;}
  pairs+=first;
 }
 if(to->overlapping_child_pairs<pairs)to->overlapping_child_pairs=pairs;
 if(to->child_pairs_tested<pairs)to->child_pairs_tested=pairs;
 return true;
}
/* Union contacts across internal solves so exact-tick consumers still observe
 * impacts that occur before the final free segment. Capacity is unchanged. */
static bool append_result(BallRigid3DCompoundWorldStepResult *total,
    const BallRigid3DCompoundWorldStepResult *part,bool connected) {
    total->maximum_penetration_m=fmax(total->maximum_penetration_m,part->maximum_penetration_m);
    total->solved_impulse_kg_mps+=part->solved_impulse_kg_mps;
    total->solved_tangent_impulse_kg_mps+=part->solved_tangent_impulse_kg_mps;
    for(size_t i=0;i<part->constraints_solved;i++) {
        const BallRigid3DCompoundWorldConstraintResult *c=&part->constraints[i];
        size_t at=0;
        bool compound=c->candidates.possible_pairs>1;
        ChildPairs signature=child_pairs(&c->contacts);
        if(compound && !signature.valid)return false;
        bool occupied[4]={false};
        for(;at<total->constraints_solved;at++) {
            BallRigid3DCompoundWorldConstraintResult *t=&total->constraints[at];
            if(t->body_a_id!=c->body_a_id || t->body_b_id!=c->body_b_id)continue;
            if(t->manifold_cluster_index>=4)return false;
            occupied[t->manifold_cluster_index]=true;
            if(compound ? (same_child_pairs(&t->contacts,&signature,connected) &&
                ball_collision_geometry_vec3_dot(t->manifold.normal_from_a_to_b,c->manifold.normal_from_a_to_b)>=.95)
                : t->manifold_cluster_index==c->manifold_cluster_index)break;
        }
        if(at==total->constraints_solved) {
            if(at==BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS) return false;
            total->constraints[at]=*c;
            if(compound) {
                size_t cluster=0;while(cluster<4&&occupied[cluster])++cluster;
                if(cluster==4)return false; /* Preserve the existing sealed contact budget. */
                total->constraints[at].manifold_cluster_index=cluster;
            }
            total->constraints_solved++;
        } else {
            BallRigid3DCompoundWorldConstraintResult *t=&total->constraints[at];
            if(connected&&compound&&!append_lineage(&t->contacts,&c->contacts))return false;
            t->normal_load_impulse_kg_mps+=c->normal_load_impulse_kg_mps;
            t->solver.solved_impulse_kg_mps+=c->solver.solved_impulse_kg_mps;
            t->solver.solved_tangent_impulse_kg_mps+=c->solver.solved_tangent_impulse_kg_mps;
            ball_rigid3d_merge_contact_normal_release(&t->solver.normal_release,c->solver.normal_release);
            t->solver.max_penetration_depth_m=fmax(t->solver.max_penetration_depth_m,
                c->solver.max_penetration_depth_m);
        }
    }
    total->constraints_prepared=total->constraints_solved;
    return true;
}
bool ball_rigid_scene_contact_result_append(BallRigid3DCompoundWorldStepResult *total,const BallRigid3DCompoundWorldStepResult *part){return append_result(total,part,false);}
bool ball_rigid_scene_contact_result_append_connected(BallRigid3DCompoundWorldStepResult *total,const BallRigid3DCompoundWorldStepResult *part){return append_result(total,part,true);}
