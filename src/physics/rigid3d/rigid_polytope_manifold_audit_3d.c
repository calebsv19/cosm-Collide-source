#include "physics/rigid3d/rigid_polytope_manifold_audit_3d.h"

#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_polytope_manifold_oracle_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    AUDIT_SHAPE_COUNT = 3,
    AUDIT_PAIR_COUNT = 6,
    AUDIT_SAMPLES_PER_PAIR = 12,
    AUDIT_VARIANT_COUNT = 6,
    AUDIT_TEMPORAL_FRAMES = 25
};

static const uint64_t AUDIT_MASTER_SEED = UINT64_C(0x5032385335340001);

typedef enum AuditShapeKind { AUDIT_BOX=0, AUDIT_WEDGE, AUDIT_BEVELED } AuditShapeKind;
typedef enum AuditVariant {
    AUDIT_BASELINE=0, AUDIT_SWAPPED, AUDIT_TRANSLATED,
    AUDIT_SCALE_SMALL, AUDIT_SCALE_LARGE, AUDIT_QUATERNION_SIGN
} AuditVariant;

typedef struct AuditPair { AuditShapeKind a, b; } AuditPair;
typedef struct AuditParameters {
    AuditPair pair;
    uint64_t seed;
    BallCollisionQuat3D qa, qb;
    BallCollisionVec3 direction;
    BallCollisionVec3 half_a, half_b;
    BallCollisionVec3 translation;
    double shallow_depth_m;
} AuditParameters;
typedef struct AuditFixture {
    BallCollisionConvexHull3D wedge, beveled;
    BallGjkShape3D a, b;
    double scale;
} AuditFixture;

static const AuditPair PAIRS[AUDIT_PAIR_COUNT] = {
    {AUDIT_BOX,AUDIT_BOX}, {AUDIT_BOX,AUDIT_WEDGE},
    {AUDIT_BOX,AUDIT_BEVELED}, {AUDIT_WEDGE,AUDIT_WEDGE},
    {AUDIT_WEDGE,AUDIT_BEVELED}, {AUDIT_BEVELED,AUDIT_BEVELED}
};

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a,b);
}
static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a,b);
}
static BallCollisionVec3 scale_vec(BallCollisionVec3 v,double s) {
    return ball_collision_geometry_vec3_scale(v,s);
}
static double length(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_length(v);
}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a,b);
}
static void update_max(double* value,double candidate) {
    if(candidate>*value)*value=candidate;
}
static uint64_t rng_next(uint64_t* state) {
    *state=*state*UINT64_C(6364136223846793005)+UINT64_C(1442695040888963407);
    return *state;
}
static double rng_unit(uint64_t* state) {
    return (double)(rng_next(state)>>11)*(1.0/9007199254740992.0);
}
static double rng_range(uint64_t* state,double low,double high) {
    return low+(high-low)*rng_unit(state);
}
static BallCollisionVec3 rng_direction(uint64_t* state) {
    for(int i=0;i<16;++i){
        BallCollisionVec3 v={rng_range(state,-1,1),rng_range(state,-1,1),rng_range(state,-1,1)};
        BallCollisionVec3 n;
        if(ball_collision_geometry_vec3_normalize(v,&n))return n;
    }
    return ball_collision_vec3(1,0,0);
}
static BallCollisionQuat3D rng_orientation(uint64_t* state) {
    const BallCollisionVec3 axis=rng_direction(state);
    const double half=0.5*rng_range(state,-2.6,2.6),s=sin(half);
    return (BallCollisionQuat3D){cos(half),axis.x*s,axis.y*s,axis.z*s};
}
static BallCollisionQuat3D quat_negate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){-q.w,-q.x,-q.y,-q.z};
}
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v) {
    const BallCollisionVec3 u={q.x,q.y,q.z};
    const BallCollisionVec3 uv=ball_collision_geometry_vec3_cross(u,v);
    const BallCollisionVec3 uuv=ball_collision_geometry_vec3_cross(u,uv);
    return add(v,add(scale_vec(uv,2*q.w),scale_vec(uuv,2)));
}
static bool scale_hull(const BallCollisionConvexHull3D* source,double factor,
    BallCollisionConvexHull3D* out) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    for(int i=0;i<source->vertex_count;++i)vertices[i]=scale_vec(source->local_vertices[i],factor);
    return ball_collision_convex_hull_3d_init(out,source->name,vertices,
        source->vertex_count,source->faces,source->face_count);
}
static BallCollisionVec3 local_centroid(AuditShapeKind kind,const AuditFixture* f) {
    if(kind==AUDIT_WEDGE)return f->wedge.local_centroid_m;
    if(kind==AUDIT_BEVELED)return f->beveled.local_centroid_m;
    return ball_collision_vec3(0,0,0);
}
static BallGjkShape3D make_shape(AuditShapeKind kind,bool first,
    const AuditParameters* p, BallCollisionQuat3D q,const AuditFixture* f) {
    if(kind==AUDIT_BOX)return ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),q,
        scale_vec(first?p->half_a:p->half_b,f->scale));
    return ball_gjk_shape_3d_hull(kind==AUDIT_WEDGE?&f->wedge:&f->beveled,
        ball_collision_vec3(0,0,0),q);
}
static bool set_centroid(BallGjkShape3D* shape,AuditShapeKind kind,
    const AuditFixture* f,BallCollisionVec3 centroid) {
    shape->position_m=sub(centroid,rotate(shape->orientation,local_centroid(kind,f)));
    return ball_gjk_shape_3d_validate(shape);
}
static bool build_fixture(const AuditParameters* p,double factor,
    BallCollisionVec3 translation,bool antipodal,AuditFixture* f) {
    BallCollisionConvexHull3D base_wedge,base_beveled;
    if(!ball_collision_convex_hull_3d_wedge_fixture(&base_wedge)||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&base_beveled))return false;
    memset(f,0,sizeof(*f)); f->scale=factor;
    if(!scale_hull(&base_wedge,factor,&f->wedge)||
        !scale_hull(&base_beveled,factor,&f->beveled))return false;
    BallCollisionQuat3D qa=antipodal?quat_negate(p->qa):p->qa;
    BallCollisionQuat3D qb=antipodal?quat_negate(p->qb):p->qb;
    f->a=make_shape(p->pair.a,true,p,qa,f); f->b=make_shape(p->pair.b,false,p,qb,f);
    if(!set_centroid(&f->a,p->pair.a,f,translation)||
        !set_centroid(&f->b,p->pair.b,f,translation))return false;
    /* Keep the centroids close enough to guarantee a robust overlap. The
     * randomized orientations still exercise both face and edge limiting
     * axes, without selecting a placement direction that can separate first
     * on an unrelated SAT axis. */
    const double distance=(0.04+p->shallow_depth_m)*factor;
    const BallCollisionVec3 half_offset=scale_vec(p->direction,0.5*distance);
    return set_centroid(&f->a,p->pair.a,f,sub(translation,half_offset))&&
        set_centroid(&f->b,p->pair.b,f,add(translation,half_offset));
}
static AuditParameters make_parameters(int pair,int sample) {
    uint64_t state=AUDIT_MASTER_SEED^
        ((uint64_t)(pair+1)*UINT64_C(0x9e3779b97f4a7c15))^
        ((uint64_t)(sample+1)*UINT64_C(0xd1b54a32d192ed03));
    AuditParameters p={0}; p.pair=PAIRS[pair]; p.seed=state;
    p.qa=rng_orientation(&state); p.qb=rng_orientation(&state);
    p.direction=rng_direction(&state);
    p.half_a=ball_collision_vec3(rng_range(&state,.3,.7),rng_range(&state,.3,.7),rng_range(&state,.3,.7));
    p.half_b=ball_collision_vec3(rng_range(&state,.3,.7),rng_range(&state,.3,.7),rng_range(&state,.3,.7));
    p.translation=ball_collision_vec3(rng_range(&state,-80000,80000),
        rng_range(&state,-80000,80000),rng_range(&state,-80000,80000));
    p.shallow_depth_m=rng_range(&state,.01,.035);
    return p;
}

static BallConvexManifoldFeatureKind3D expected_feature(
    BallPolytopeManifoldOracleKind3D kind) {
    if(kind==BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_A)return BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A;
    if(kind==BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_B)return BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B;
    return BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE;
}
static double nearest_candidate(const BallPolytopeManifoldOracleResult3D* oracle,
    BallCollisionVec3 point) {
    double best=DBL_MAX;
    for(int i=0;i<oracle->candidate_count;++i){
        const double error=length(sub(point,oracle->candidates[i].point_m));
        if(error<best)best=error;
    }
    return best;
}
static double nearest_manifold(const BallConvexSupportManifold3D* manifold,
    BallCollisionVec3 point) {
    double best=DBL_MAX;
    for(int i=0;i<manifold->point_count;++i){
        const double error=length(sub(point,manifold->points[i].point_m));
        if(error<best)best=error;
    }
    return best;
}
static BallCollisionVec3 manifold_centroid(const BallConvexSupportManifold3D* m) {
    BallCollisionVec3 sum=ball_collision_vec3(0,0,0);
    for(int i=0;i<m->point_count;++i)sum=add(sum,m->points[i].point_m);
    return scale_vec(sum,1.0/m->point_count);
}
static double projected_area(const BallConvexSupportManifold3D* m,
    BallCollisionVec3 normal) {
    if(m->point_count<3)return 0.0;
    BallCollisionVec3 axis=fabs(normal.x)<.8?ball_collision_vec3(1,0,0):ball_collision_vec3(0,1,0);
    BallCollisionVec3 u=ball_collision_geometry_vec3_cross(normal,axis),v;
    if(!ball_collision_geometry_vec3_normalize(u,&u))return 0.0;
    v=ball_collision_geometry_vec3_cross(normal,u);
    typedef struct P2{double x,y,angle;}P2; P2 p[4]; double cx=0,cy=0;
    for(int i=0;i<m->point_count;++i){p[i].x=dot(m->points[i].point_m,u);p[i].y=dot(m->points[i].point_m,v);cx+=p[i].x;cy+=p[i].y;}
    cx/=m->point_count;cy/=m->point_count;
    for(int i=0;i<m->point_count;++i)p[i].angle=atan2(p[i].y-cy,p[i].x-cx);
    for(int i=1;i<m->point_count;++i){P2 key=p[i];int j=i-1;while(j>=0&&p[j].angle>key.angle){p[j+1]=p[j];--j;}p[j+1]=key;}
    double twice=0;for(int i=0;i<m->point_count;++i){int j=(i+1)%m->point_count;twice+=p[i].x*p[j].y-p[i].y*p[j].x;}
    return .5*fabs(twice);
}
static BallCollisionVec3 world_inverse_inertia_mul(const BallRigidBody3D* body,
    BallCollisionVec3 world) {
    const BallCollisionQuat3D q=body->orientation,inv={q.w,-q.x,-q.y,-q.z};
    const BallCollisionVec3 local=rotate(inv,world);
    return rotate(q,ball_collision_vec3(local.x*body->inverse_inertia.x,
        local.y*body->inverse_inertia.y,local.z*body->inverse_inertia.z));
}
static bool check_aggregate_torque(const BallGjkShape3D* a,const BallGjkShape3D* b,
    const BallConvexSupportManifold3D* manifold,double scale,
    BallRigid3DPolytopeManifoldAuditSummary* summary) {
    const BallCollisionShape3D carrier=ball_collision_shape_3d_box(
        scale_vec(ball_collision_vec3(.55,.48,.51),scale));
    BallRigidBody3D ba,bb;
    if(!ball_rigid_body_init_dynamic_3d(&ba,5401,carrier,a->position_m,
            manifold->normal_from_a_to_b,1.7,ball_rigid_body_material_3d(0,0))||
        !ball_rigid_body_init_dynamic_3d(&bb,5402,carrier,b->position_m,
            ball_collision_vec3(0,0,0),2.1,ball_rigid_body_material_3d(0,0)))return false;
    ba.orientation=a->orientation;bb.orientation=b->orientation;
    BallRigid3DContactCache cache;ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexManifoldSolverConfig config=ball_rigid3d_convex_manifold_solver_default_config();
    config.velocity_iterations=1;config.restitution=0;config.warm_start_factor=0;
    config.enable_friction=false;config.position_correction_fraction=0;
    BallRigid3DConvexPreparedManifold prepared;
    if(!ball_rigid3d_convex_manifold_solver_prepare(&ba,&bb,manifold,&cache,0,&config,&prepared)||
        !ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared)||
        !ball_rigid3d_convex_manifold_solver_iterate(&prepared))return false;
    BallCollisionVec3 expected_a=ball_collision_vec3(0,0,0),expected_b=expected_a;
    for(int i=0;i<prepared.result.point_count;++i){
        const double impulse=prepared.points[i].accumulated_impulse;
        expected_a=add(expected_a,world_inverse_inertia_mul(&ba,
            ball_collision_geometry_vec3_cross(prepared.points[i].r_a,
                scale_vec(prepared.normal_from_a_to_b,-impulse))));
        expected_b=add(expected_b,world_inverse_inertia_mul(&bb,
            ball_collision_geometry_vec3_cross(prepared.points[i].r_b,
                scale_vec(prepared.normal_from_a_to_b,impulse))));
    }
    const double error=fmax(length(sub(ba.angular_velocity_radps,expected_a)),
        length(sub(bb.angular_velocity_radps,expected_b)));
    update_max(&summary->maximum_aggregate_torque_error_radps,error);
    ++summary->solver_checks;
    if(error>1.0e-10)return false;
    ++summary->aggregate_torque_checks;
    return true;
}

static BallRigid3DPolytopeManifoldAuditFailureStage observe(
    const BallGjkShape3D* a,const BallGjkShape3D* b,double scale,
    BallRigid3DPolytopeManifoldAuditSummary* summary,
    BallConvexSupportManifold3D* out_manifold,
    BallCollisionVec3* out_oracle_centroid) {
    BallPolytopeSatOracleResult3D sat;
    if(!ball_polytope_sat_oracle_3d(a,b,&sat)||sat.kind!=BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP)
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_SAT;
    BallPolytopeManifoldOracleResult3D oracle;
    if(!ball_polytope_manifold_oracle_3d(a,b,&sat,&oracle))
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_ORACLE;
    BallConvexPenetrationResult3D penetration;
    if(!ball_convex_penetration_3d(a,b,0,&penetration)||
        penetration.kind!=BALL_CONVEX_PENETRATION_3D_OVERLAP)
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PENETRATION;
    BallConvexSupportManifold3D manifold;
    if(!ball_convex_support_manifold_3d(a,b,&penetration,&manifold))
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_MANIFOLD;
    const double depth_error=fabs(penetration.penetration_depth_m-sat.penetration_depth_m);
    update_max(&summary->maximum_depth_error_m,depth_error);
    if(depth_error>1.0e-6*scale)return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PENETRATION;
    const bool unique=sat.limiting_axis_tie_count==1&&sat.limiting_axis_gap_m>1.0e-4*scale;
    if(!unique)++summary->ambiguous_axis_queries;
    if(unique&&manifold.feature_kind!=expected_feature(oracle.kind)) {
        fprintf(stderr,
            "polytope manifold feature mismatch oracle=%s production=%s sat_axis=%s ties=%d gap=%.12gm normal_dot=%.12g\n",
            ball_polytope_manifold_oracle_kind_3d_name(oracle.kind),
            ball_convex_manifold_feature_kind_3d_name(manifold.feature_kind),
            ball_polytope_sat_oracle_axis_kind_3d_name(sat.limiting_axis_kind),
            sat.limiting_axis_tie_count, sat.limiting_axis_gap_m,
            dot(sat.normal_from_a_to_b, penetration.normal_from_a_to_b));
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FEATURE;
    }
    if(!unique&&manifold.feature_kind!=expected_feature(oracle.kind)) {
        BallPolytopeSatOracleResult3D selected_sat=sat;
        if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A)
            selected_sat.limiting_axis_kind=BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A;
        else if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B)
            selected_sat.limiting_axis_kind=BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_B;
        else if(manifold.feature_kind==BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            selected_sat.limiting_axis_kind=BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE;
        else return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FEATURE;
        if(!ball_polytope_manifold_oracle_3d(a,b,&selected_sat,&oracle))
            return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_ORACLE;
    }
    if(oracle.kind==BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE)++summary->edge_edge_queries;
    else ++summary->face_queries;
    const double tolerance=3.0e-6*scale;
    for(int i=0;i<manifold.point_count;++i){
        const double error=nearest_candidate(&oracle,manifold.points[i].point_m);
        update_max(&summary->maximum_point_error_m,error);
        if(error>tolerance)return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_POINT_SET;
        ++summary->point_membership_checks;
    }
    if(oracle.candidate_count<=4){
        if(manifold.point_count!=oracle.candidate_count)
            return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_POINT_SET;
        for(int i=0;i<oracle.candidate_count;++i)
            if(nearest_manifold(&manifold,oracle.candidates[i].point_m)>tolerance)
                return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_POINT_SET;
        ++summary->exact_point_set_checks;
    }else{
        if(manifold.point_count!=4)return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_REDUCTION;
        const double area=projected_area(&manifold,manifold.normal_from_a_to_b);
        const double ratio=oracle.reduced_area_m2>1.0e-14?area/oracle.reduced_area_m2:1.0;
        if(ratio<summary->minimum_reduced_area_ratio)summary->minimum_reduced_area_ratio=ratio;
        if(ratio<0.95){
            fprintf(stderr,"polytope manifold reduction area production=%.12g oracle=%.12g ratio=%.12g candidates=%d\n",
                area,oracle.reduced_area_m2,ratio,oracle.candidate_count);
            return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_REDUCTION;
        }
        ++summary->reduced_point_set_checks;++summary->area_coverage_checks;
    }
    const double centroid_error=length(sub(manifold_centroid(&manifold),
        oracle.reduced_centroid_m));
    update_max(&summary->maximum_centroid_error_m,centroid_error);
    if(centroid_error>0.75*scale){
        fprintf(stderr,"polytope manifold reduction centroid_error=%.12g scale=%.12g candidates=%d points=%d\n",
            centroid_error,scale,oracle.candidate_count,manifold.point_count);
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_REDUCTION;
    }
    ++summary->centroid_coverage_checks;
    if(!check_aggregate_torque(a,b,&manifold,scale,summary))
        return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TORQUE;
    *out_manifold=manifold;
    if(out_oracle_centroid)*out_oracle_centroid=oracle.reduced_centroid_m;
    return BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE;
}

static void record_failure(BallRigid3DPolytopeManifoldAuditSummary* s,
    BallRigid3DPolytopeManifoldAuditFailureStage stage,const AuditParameters* p,
    int pair,int sample,int variant,int frame) {
    ++s->failures;++s->replay_records;
    if(s->first_failure_stage!=BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE)return;
    s->first_failure_stage=stage;s->first_failure_seed=p?p->seed:0;
    s->first_failure_pair=pair;s->first_failure_sample=sample;
    s->first_failure_variant=variant;s->first_failure_frame=frame;
    fprintf(stderr,"polytope manifold replay profile=polytope_manifold_differential_v1 seed=0x%016llx pair=%d sample=%d variant=%d frame=%d stage=%s\n",
        (unsigned long long)s->first_failure_seed,pair,sample,variant,frame,
        ball_rigid3d_polytope_manifold_audit_failure_stage_name(stage));
}
static bool run_matrix(BallRigid3DPolytopeManifoldAuditSummary* s) {
    for(int pair=0;pair<AUDIT_PAIR_COUNT;++pair)for(int sample=0;sample<AUDIT_SAMPLES_PER_PAIR;++sample){
        const AuditParameters p=make_parameters(pair,sample);
        for(int variant=0;variant<AUDIT_VARIANT_COUNT;++variant){
            const double factor=variant==AUDIT_SCALE_SMALL?.25:(variant==AUDIT_SCALE_LARGE?4.0:1.0);
            const BallCollisionVec3 translation=variant==AUDIT_TRANSLATED?p.translation:ball_collision_vec3(0,0,0);
            AuditFixture f;
            if(!build_fixture(&p,factor,translation,variant==AUDIT_QUATERNION_SIGN,&f)){
                record_failure(s,BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FIXTURE,&p,pair,sample,variant,-1);return false;
            }
            const BallGjkShape3D* a=variant==AUDIT_SWAPPED?&f.b:&f.a;
            const BallGjkShape3D* b=variant==AUDIT_SWAPPED?&f.a:&f.b;
            BallConvexSupportManifold3D manifold;
            const BallRigid3DPolytopeManifoldAuditFailureStage stage=observe(a,b,factor,s,&manifold,NULL);
            if(stage!=BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE){record_failure(s,stage,&p,pair,sample,variant,-1);return false;}
            if(variant==AUDIT_SWAPPED)++s->swap_checks;
            else if(variant==AUDIT_TRANSLATED)++s->translation_checks;
            else if(variant==AUDIT_SCALE_SMALL||variant==AUDIT_SCALE_LARGE)++s->scale_checks;
            else if(variant==AUDIT_QUATERNION_SIGN)++s->quaternion_sign_checks;
            ++s->matrix_queries;
        }
        ++s->base_cases;
    }
    return true;
}
static bool run_temporal(BallRigid3DPolytopeManifoldAuditSummary* s) {
    BallConvexManifoldFeatureKind3D previous=BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID;
    BallCollisionVec3 previous_centroid=ball_collision_vec3(0,0,0);
    BallCollisionVec3 previous_oracle_centroid=ball_collision_vec3(0,0,0);
    for(int frame=0;frame<AUDIT_TEMPORAL_FRAMES;++frame){
        const double t=(double)frame/(AUDIT_TEMPORAL_FRAMES-1);
        const double half_angle=.5*(-.7+1.4*t),sn=sin(half_angle);
        BallCollisionVec3 rotation_axis;
        if(!ball_collision_geometry_vec3_normalize(
                ball_collision_vec3(.35,.82,.45),&rotation_axis))return false;
        const BallGjkShape3D a=ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),
            ball_collision_quat3d_identity(),ball_collision_vec3(.7,.45,.55));
        const BallGjkShape3D b=ball_gjk_shape_3d_box(
            ball_collision_vec3(.86,.20*(t-.5),.22*(t-.5)),
            (BallCollisionQuat3D){cos(half_angle),rotation_axis.x*sn,
                rotation_axis.y*sn,rotation_axis.z*sn},
            ball_collision_vec3(.55,.52,.42));
        BallConvexSupportManifold3D manifold;
        BallCollisionVec3 oracle_centroid;
        const BallRigid3DPolytopeManifoldAuditFailureStage stage=observe(&a,&b,1.0,s,&manifold,&oracle_centroid);
        if(stage!=BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE){
            fprintf(stderr,"polytope manifold temporal underlying_stage=%s frame=%d\n",
                ball_rigid3d_polytope_manifold_audit_failure_stage_name(stage),frame);
            record_failure(s,BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TEMPORAL,NULL,-1,-1,-1,frame);return false;}
        const BallCollisionVec3 centroid=manifold_centroid(&manifold);
        if(frame>0){
            const BallCollisionVec3 production_delta=sub(centroid,previous_centroid);
            const BallCollisionVec3 oracle_delta=sub(oracle_centroid,previous_oracle_centroid);
            const double delta_error=length(sub(production_delta,oracle_delta));
            update_max(&s->maximum_temporal_point_delta_m,delta_error);
            if(delta_error>3.0e-6){
                fprintf(stderr,"polytope manifold temporal centroid_delta_error=%.12g frame=%d previous_feature=%s feature=%s\n",
                    delta_error,frame,ball_convex_manifold_feature_kind_3d_name(previous),
                    ball_convex_manifold_feature_kind_3d_name(manifold.feature_kind));
                record_failure(s,BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TEMPORAL,NULL,-1,-1,-1,frame);return false;}
            if(manifold.feature_kind!=previous)++s->temporal_feature_transitions;
        }
        previous=manifold.feature_kind;previous_centroid=centroid;
        previous_oracle_centroid=oracle_centroid;++s->temporal_queries;
    }
    return true;
}

const char* ball_rigid3d_polytope_manifold_audit_failure_stage_name(
    BallRigid3DPolytopeManifoldAuditFailureStage stage){
    switch(stage){
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE:return "none";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PROFILE:return "profile";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FIXTURE:return "fixture";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_SAT:return "sat";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_ORACLE:return "oracle";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PENETRATION:return "penetration";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_MANIFOLD:return "manifold";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FEATURE:return "feature";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_POINT_SET:return "point_set";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_REDUCTION:return "reduction";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_SOLVER:return "solver";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TORQUE:return "torque";
        case BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TEMPORAL:return "temporal";
    }return "unknown";
}
bool ball_rigid3d_polytope_manifold_audit_summary_validate(
    const BallRigid3DPolytopeManifoldAuditSummary* s){
    return s&&s->profile_name&&s->master_seed==AUDIT_MASTER_SEED&&
        s->pair_families==AUDIT_PAIR_COUNT&&s->samples_per_pair==AUDIT_SAMPLES_PER_PAIR&&
        s->variants_per_sample==AUDIT_VARIANT_COUNT&&s->base_cases==AUDIT_PAIR_COUNT*AUDIT_SAMPLES_PER_PAIR&&
        s->matrix_queries==AUDIT_PAIR_COUNT*AUDIT_SAMPLES_PER_PAIR*AUDIT_VARIANT_COUNT&&
        s->temporal_queries==AUDIT_TEMPORAL_FRAMES&&s->total_queries==s->matrix_queries+s->temporal_queries&&
        s->face_queries>0&&s->edge_edge_queries>0&&s->swap_checks==72&&s->translation_checks==72&&
        s->scale_checks==144&&s->quaternion_sign_checks==72&&
        s->point_membership_checks>=s->total_queries&&s->centroid_coverage_checks==s->total_queries&&
        s->solver_checks==s->total_queries&&s->aggregate_torque_checks==s->total_queries&&
        isfinite(s->minimum_reduced_area_ratio)&&s->minimum_reduced_area_ratio>=.95&&
        isfinite(s->maximum_point_error_m)&&isfinite(s->maximum_centroid_error_m)&&
        isfinite(s->maximum_depth_error_m)&&isfinite(s->maximum_aggregate_torque_error_radps)&&
        isfinite(s->maximum_temporal_point_delta_m)&&s->temporal_feature_transitions>0&&
        s->failures==0&&s->replay_records==0&&
        s->first_failure_stage==BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE;
}
bool ball_rigid3d_polytope_manifold_audit_run(const char* profile,
    BallRigid3DPolytopeManifoldAuditSummary* out){
    if(!out)return false;memset(out,0,sizeof(*out));out->profile_name=profile?profile:"none";
    out->master_seed=AUDIT_MASTER_SEED;out->pair_families=AUDIT_PAIR_COUNT;
    out->samples_per_pair=AUDIT_SAMPLES_PER_PAIR;out->variants_per_sample=AUDIT_VARIANT_COUNT;
    out->minimum_reduced_area_ratio=1.0;out->first_failure_pair=-1;out->first_failure_sample=-1;
    out->first_failure_variant=-1;out->first_failure_frame=-1;
    if(!profile||strcmp(profile,"polytope_manifold_differential_v1")!=0){
        record_failure(out,BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PROFILE,NULL,-1,-1,-1,-1);return true;}
    if(!run_matrix(out)||!run_temporal(out))return false;
    out->total_queries=out->matrix_queries+out->temporal_queries;return true;
}
bool ball_rigid3d_polytope_manifold_audit_summary_write(
    const BallRigid3DPolytopeManifoldAuditSummary* s,char* buffer,size_t size){
    if(!s||!buffer||size==0)return false;
    const int n=snprintf(buffer,size,
        "polytope_manifold_audit profile=%s seed=0x%016llx pairs=%d samples=%d variants=%d base=%d matrix=%d temporal=%d total=%d face=%d edge_edge=%d ambiguous=%d swap=%d translation=%d scale=%d quaternion_sign=%d exact_sets=%d reduced_sets=%d memberships=%d centroid=%d area=%d solver=%d torque=%d transitions=%d min_area_ratio=%.12g max_point_error=%.12gm max_centroid_error=%.12gm max_depth_error=%.12gm max_torque_error=%.12gradps max_temporal_delta=%.12gm failures=%d first_stage=%s first_seed=0x%016llx first_pair=%d first_sample=%d first_variant=%d first_frame=%d\n",
        s->profile_name,(unsigned long long)s->master_seed,s->pair_families,s->samples_per_pair,
        s->variants_per_sample,s->base_cases,s->matrix_queries,s->temporal_queries,s->total_queries,
        s->face_queries,s->edge_edge_queries,s->ambiguous_axis_queries,s->swap_checks,
        s->translation_checks,s->scale_checks,s->quaternion_sign_checks,s->exact_point_set_checks,
        s->reduced_point_set_checks,s->point_membership_checks,s->centroid_coverage_checks,
        s->area_coverage_checks,s->solver_checks,s->aggregate_torque_checks,s->temporal_feature_transitions,
        s->minimum_reduced_area_ratio,s->maximum_point_error_m,s->maximum_centroid_error_m,
        s->maximum_depth_error_m,s->maximum_aggregate_torque_error_radps,
        s->maximum_temporal_point_delta_m,s->failures,
        ball_rigid3d_polytope_manifold_audit_failure_stage_name(s->first_failure_stage),
        (unsigned long long)s->first_failure_seed,s->first_failure_pair,s->first_failure_sample,
        s->first_failure_variant,s->first_failure_frame);
    return n>=0&&(size_t)n<size;
}
