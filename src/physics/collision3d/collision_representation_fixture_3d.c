#include "physics/collision3d/collision_representation_fixture_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef BallCollisionRepresentationPoint2D P2;

static const P2 C0[] = {{-1,-.7},{1,-.7},{1,.7},{-1,.7}};
static const P2 C1[] = {{-1,-1},{1,-1},{1,-.35},{-.35,-.35},{-.35,1},{-1,1}};
static const P2 C2[] = {{-1.2,-1},{1.2,-1},{1.2,1.2},{.8,1.2},{.8,-.6},{-.8,-.6},{-.8,1.2},{-1.2,1.2}};
static const P2 C3[] = {{-.4,-1.2},{.4,-1.2},{.4,-.4},{1.2,-.4},{1.2,.4},{.4,.4},{.4,1.2},{-.4,1.2},{-.4,.4},{-1.2,.4},{-1.2,-.4},{-.4,-.4}};
static const P2 C4[] = {
    {-.4592,-1.1087},{.0523,-1.1989},{.5541,-1.0644},{.9520,-.7305},{1.1715,-.2597},
    {1.1715,.2597},{.9520,.7305},{.5541,1.0644},{.0523,1.1989},{-.4592,1.1087},
    {-.2487,.6005},{.0284,.6494},{.3001,.5766},{.5157,.3957},{.6346,.1407},
    {.6346,-.1407},{.5157,-.3957},{.3001,-.5766},{.0284,-.6494},{-.2487,-.6005}};
static const P2 C5[] = {
    {-.95,0},{-.90,-.12},{-.75,-.20},{-.55,-.18},{-.45,-.11},{.45,-.11},
    {.55,-.22},{.72,-.34},{.90,-.30},{.68,-.05},{.56,0},{.68,.05},{.90,.30},
    {.72,.34},{.55,.22},{.45,.11},{-.45,.11},{-.55,.18},{-.75,.20},{-.90,.12}};

static const BallCollisionRepresentationFixture3D FIXTURES[] = {
 {0,"C0","c0_box_v1","assets/collision3d/compound_calibration_stl/curated/c0_box_v1/source/c0_box_v1.stl","ee123beedda982fd08995e31c138eeae1cef1ac34ad29aefd5351e10f90f7501",4,C0,.60,1,1,1,0,.002,0,.002,.002,1,0,false,{0,0}},
 {1,"C1","c1_l_bracket_v1","assets/collision3d/compound_calibration_stl/curated/c1_l_bracket_v1/source/c1_l_bracket_v1.stl","1be7be9153ecce8d681dff00dd320b22bb316f75d5defb660c2984381d2867d9",6,C1,.60,2,2,12,.03,.06,.02,.04,.002,1,.05,true,{.35,.35}},
 {2,"C2","c2_u_channel_v1","assets/collision3d/compound_calibration_stl/curated/c2_u_channel_v1/source/c2_u_channel_v1.stl","0da0eacd10e7197c77923c29bcb6fcb0325616e9c21f7f18e2523a7440057aac",8,C2,.70,3,2,12,.03,.06,.02,.04,.002,1,.05,true,{0,.40}},
 {3,"C3","c3_stepped_cross_v1","assets/collision3d/compound_calibration_stl/curated/c3_stepped_cross_v1/source/c3_stepped_cross_v1.stl","d55fc796f8a94c9c25d13cfd83e77039556f96f9b1ee39e598dcdcea314f6ddf",12,C3,.64,5,2,12,.035,.07,.025,.05,.003,.98,.25,true,{.85,.85}},
 {4,"C4","c4_faceted_crescent_v1","assets/collision3d/compound_calibration_stl/curated/c4_faceted_crescent_v1/source/c4_faceted_crescent_v1.stl","02926dcf9a984f1705117772e35ac6c83f1e231e751d265a5592b04ad00b1383",20,C4,.58,9,2,12,.05,.08,.03,.06,.004,.85,.20,true,{0,0}},
 {5,"C5","c5_open_end_wrench_v1","assets/collision3d/compound_calibration_stl/curated/c5_open_end_wrench_v1/source/c5_open_end_wrench_v1.stl","b6cd529603bec16accd3013705475f4f074f89d40ce63bee41864101667eafe2",20,C5,.16,18,2,12,.06,.10,.04,.08,.006,.80,.15,true,{.76,0}}
};

static double orient(P2 a,P2 b,P2 c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
static bool point_in_triangle(P2 p,P2 a,P2 b,P2 c){return orient(a,b,p)>=-1e-12&&orient(b,c,p)>=-1e-12&&orient(c,a,p)>=-1e-12;}

static bool triangulate(const P2* p,size_t n,size_t out[][3]) {
    size_t remaining[20]; for(size_t i=0;i<n;++i)remaining[i]=i;
    size_t count=n, written=0;
    while(count>3){bool clipped=false;for(size_t k=0;k<count;++k){
        size_t a=remaining[(k+count-1)%count],b=remaining[k],c=remaining[(k+1)%count];
        if(orient(p[a],p[b],p[c])<=1e-12)continue;
        bool contains=false;for(size_t j=0;j<count;++j){size_t q=remaining[j];if(q!=a&&q!=b&&q!=c&&point_in_triangle(p[q],p[a],p[b],p[c])){contains=true;break;}}
        if(contains)continue;out[written][0]=a;out[written][1]=b;out[written][2]=c;++written;
        memmove(&remaining[k],&remaining[k+1],(count-k-1)*sizeof(remaining[0]));--count;clipped=true;break;
    }if(!clipped)return false;}
    out[written][0]=remaining[0];out[written][1]=remaining[1];out[written][2]=remaining[2];return true;
}

const BallCollisionRepresentationFixture3D* ball_collision_representation_fixture_3d_get(BallCollisionRepresentationFixtureId3D id){return id>=0&&id<BALL_COLLISION_REPRESENTATION_FIXTURE_3D_COUNT?&FIXTURES[id]:NULL;}

static bool build_source_document(const BallCollisionRepresentationFixture3D*f,BallCollisionRepresentationSourceDocument3D*out,bool z_up){
    if(!f||!out||f->outline_count>20)return false;memset(out,0,sizeof(*out));size_t caps[18][3];if(!triangulate(f->outline,f->outline_count,caps))return false;
    const size_t n=f->outline_count;for(size_t i=0;i<n;++i){out->vertices[i].position=z_up?(CoreObjectVec3){f->outline[i].x,f->outline[i].y,-.5*f->thickness_m}:(CoreObjectVec3){f->outline[i].x,-.5*f->thickness_m,-f->outline[i].y};out->vertices[n+i].position=z_up?(CoreObjectVec3){f->outline[i].x,f->outline[i].y,.5*f->thickness_m}:(CoreObjectVec3){f->outline[i].x,.5*f->thickness_m,-f->outline[i].y};}
    size_t t=0;for(size_t i=0;i<n-2;++i){size_t a=caps[i][0],b=caps[i][1],c=caps[i][2];out->triangles[t++]=(CoreMeshAssetRuntimeTriangle){c,b,a,"source"};out->triangles[t++]=(CoreMeshAssetRuntimeTriangle){n+a,n+b,n+c,"source"};}
    for(size_t i=0;i<n;++i){size_t j=(i+1)%n;out->triangles[t++]=(CoreMeshAssetRuntimeTriangle){i,j,n+j,"source"};out->triangles[t++]=(CoreMeshAssetRuntimeTriangle){i,n+j,n+i,"source"};}
    BallCollisionAabb3D bounds={{INFINITY,INFINITY,INFINITY},{-INFINITY,-INFINITY,-INFINITY}};for(size_t i=0;i<2*n;++i){CoreObjectVec3 p=out->vertices[i].position;bounds.min_m.x=fmin(bounds.min_m.x,p.x);bounds.min_m.y=fmin(bounds.min_m.y,p.y);bounds.min_m.z=fmin(bounds.min_m.z,p.z);bounds.max_m.x=fmax(bounds.max_m.x,p.x);bounds.max_m.y=fmax(bounds.max_m.y,p.y);bounds.max_m.z=fmax(bounds.max_m.z,p.z);}
    snprintf(out->document.contract.asset_id,sizeof(out->document.contract.asset_id),z_up?"phase44_%s_source_z_up":"phase39a_%s_source",f->asset_id);out->document.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;out->document.contract.vertex_count=out->document.vertex_count=2*n;out->document.contract.triangle_count=out->document.triangle_count=t;out->document.contract.local_bounds=(CoreMeshAssetBounds3){.min={bounds.min_m.x,bounds.min_m.y,bounds.min_m.z},.max={bounds.max_m.x,bounds.max_m.y,bounds.max_m.z}};out->document.vertices=out->vertices;out->document.triangles=out->triangles;return true;
}

bool ball_collision_representation_fixture_3d_build_source_document(const BallCollisionRepresentationFixture3D*f,BallCollisionRepresentationSourceDocument3D*out){return build_source_document(f,out,false);}
bool ball_collision_representation_fixture_3d_build_source_document_z_up(const BallCollisionRepresentationFixture3D*f,BallCollisionRepresentationSourceDocument3D*out){return build_source_document(f,out,true);}

static bool rect(P2*out,size_t cap,size_t*n,double x0,double y0,double x1,double y1){if(cap<4)return false;out[0]=(P2){x0,y0};out[1]=(P2){x1,y0};out[2]=(P2){x1,y1};out[3]=(P2){x0,y1};*n=4;return true;}

bool ball_collision_representation_fixture_3d_reference_polygon(const BallCollisionRepresentationFixture3D*f,size_t child,P2*out,size_t cap,size_t*n){
    if(!f||!out||!n||child>=f->reference_child_count)return false;
    if(f->id==0)return rect(out,cap,n,-1,-.7,1,.7);
    if(f->id==1)return child==0?rect(out,cap,n,-1,-1,1,-.35):rect(out,cap,n,-1,-.35,-.35,1);
    if(f->id==2){if(child==0)return rect(out,cap,n,-1.2,-1,1.2,-.6);return child==1?rect(out,cap,n,-1.2,-.6,-.8,1.2):rect(out,cap,n,.8,-.6,1.2,1.2);}
    if(f->id==3){static const double r[5][4]={{-.4,-.4,.4,.4},{-.4,-1.2,.4,-.4},{-.4,.4,.4,1.2},{-1.2,-.4,-.4,.4},{.4,-.4,1.2,.4}};return rect(out,cap,n,r[child][0],r[child][1],r[child][2],r[child][3]);}
    if(f->id==4){if(cap<4)return false;out[0]=C4[child];out[1]=C4[child+1];out[2]=C4[18-child];out[3]=C4[19-child];*n=4;return true;}
    size_t triangles[18][3];if(!triangulate(C5,20,triangles)||cap<3)return false;for(size_t i=0;i<3;++i)out[i]=C5[triangles[child][i]];*n=3;return true;
}

bool ball_collision_representation_fixture_3d_point_inside_source(const BallCollisionRepresentationFixture3D*f,P2 p){if(!f)return false;bool inside=false;for(size_t i=0,j=f->outline_count-1;i<f->outline_count;j=i++){P2 a=f->outline[i],b=f->outline[j];if(((a.y>p.y)!=(b.y>p.y))&&(p.x<(b.x-a.x)*(p.y-a.y)/(b.y-a.y)+a.x))inside=!inside;}return inside;}
