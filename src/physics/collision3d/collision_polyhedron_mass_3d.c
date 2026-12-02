#include "physics/collision3d/collision_polyhedron_mass_3d.h"
#include <math.h>
#include <stdlib.h>

static BallCollisionVec3 vertex(const BallCollisionMeshSource3D* source, size_t i) {
    const CoreObjectVec3 p = source->vertices[i].position; return ball_collision_vec3(p.x, p.y, p.z);
}
static double square_integral(double a, double b, double c) { return (a*a+b*b+c*c+a*b+a*c+b*c)/10.0; }
static double product_integral(double ax,double ay,double bx,double by,double cx,double cy) {
    return (2.0*(ax*ay+bx*by+cx*cy)+ax*by+ay*bx+ax*cy+ay*cx+bx*cy+by*cx)/20.0;
}
static bool finite_matrix(BallCollisionMat3D value) {
    for (int r=0;r<3;++r) for (int c=0;c<3;++c) if (!isfinite(value.m[r][c])) return false; return true;
}
typedef struct TriangleIntegral {
    double key[9];
    double volume, first_x, first_y, first_z;
    double x2, y2, z2, xy, xz, yz;
} TriangleIntegral;
static int compare_integral(const void* lhs,const void* rhs){
    const TriangleIntegral*a=lhs,*b=rhs;
    for(size_t i=0;i<9;++i)if(a->key[i]!=b->key[i])return a->key[i]<b->key[i]?-1:1;
    return 0;
}
static int compare_vertex(BallCollisionVec3 a,BallCollisionVec3 b){
    if(a.x!=b.x)return a.x<b.x?-1:1;if(a.y!=b.y)return a.y<b.y?-1:1;if(a.z!=b.z)return a.z<b.z?-1:1;return 0;
}
bool ball_collision_polyhedron_mass_3d_compute(const BallCollisionMeshSource3D* source,double mass_kg,BallCollisionPolyhedronMass3D* out) {
    if (!ball_collision_mesh_source_3d_validate_for_decomposition(source)||out==NULL||!isfinite(mass_kg)||!(mass_kg>0.0)) return false;
    TriangleIntegral*integrals=calloc(source->triangle_count,sizeof(*integrals));if(!integrals)return false;
    for(size_t i=0;i<source->triangle_count;++i){
        const CoreMeshAssetRuntimeTriangle t=source->triangles[i];BallCollisionVec3 p[3]={vertex(source,t.a),vertex(source,t.b),vertex(source,t.c)};
        size_t first=0;if(compare_vertex(p[1],p[first])<0)first=1;if(compare_vertex(p[2],p[first])<0)first=2;
        BallCollisionVec3 a=p[first],b=p[(first+1)%3],c=p[(first+2)%3];TriangleIntegral*q=&integrals[i];
        q->key[0]=a.x;q->key[1]=a.y;q->key[2]=a.z;q->key[3]=b.x;q->key[4]=b.y;q->key[5]=b.z;q->key[6]=c.x;q->key[7]=c.y;q->key[8]=c.z;
        q->volume=ball_collision_geometry_vec3_dot(a,ball_collision_geometry_vec3_cross(b,c))/6.0;
        q->first_x=q->volume*(a.x+b.x+c.x)/4.0;q->first_y=q->volume*(a.y+b.y+c.y)/4.0;q->first_z=q->volume*(a.z+b.z+c.z)/4.0;
        q->x2=q->volume*square_integral(a.x,b.x,c.x);q->y2=q->volume*square_integral(a.y,b.y,c.y);q->z2=q->volume*square_integral(a.z,b.z,c.z);
        q->xy=q->volume*product_integral(a.x,a.y,b.x,b.y,c.x,c.y);q->xz=q->volume*product_integral(a.x,a.z,b.x,b.z,c.x,c.z);q->yz=q->volume*product_integral(a.y,a.z,b.y,b.z,c.y,c.z);
    }
    qsort(integrals,source->triangle_count,sizeof(*integrals),compare_integral);
    double volume=0.0,x2=0.0,y2=0.0,z2=0.0,xy=0.0,xz=0.0,yz=0.0;
    BallCollisionVec3 first=ball_collision_vec3(0,0,0);
    for(size_t i=0;i<source->triangle_count;++i){
        const TriangleIntegral*q=&integrals[i];volume+=q->volume;first.x+=q->first_x;first.y+=q->first_y;first.z+=q->first_z;
        x2+=q->x2;y2+=q->y2;z2+=q->z2;xy+=q->xy;xz+=q->xz;yz+=q->yz;
    }
    free(integrals);if(!isfinite(volume)||fabs(volume)<=1e-15)return false;
    const double sign=volume<0?-1.0:1.0,positive_volume=volume*sign,density=mass_kg/positive_volume;
    first=ball_collision_geometry_vec3_scale(first,sign); x2*=sign;y2*=sign;z2*=sign;xy*=sign;xz*=sign;yz*=sign;
    const BallCollisionVec3 center=ball_collision_geometry_vec3_scale(first,1.0/positive_volume);
    BallCollisionMat3D origin={0}; origin.m[0][0]=density*(y2+z2);origin.m[1][1]=density*(x2+z2);origin.m[2][2]=density*(x2+y2);
    origin.m[0][1]=origin.m[1][0]=-density*xy;origin.m[0][2]=origin.m[2][0]=-density*xz;origin.m[1][2]=origin.m[2][1]=-density*yz;
    BallCollisionMat3D centered=origin; const double cv[3]={center.x,center.y,center.z}; const double c2=center.x*center.x+center.y*center.y+center.z*center.z;
    for(int r=0;r<3;++r)for(int c=0;c<3;++c)centered.m[r][c]-=mass_kg*((r==c?c2:0.0)-cv[r]*cv[c]);
    BallCollisionPolyhedronMass3D result={volume,positive_volume,density,mass_kg,center,origin,centered};
    if(!ball_collision_polyhedron_mass_3d_validate(&result))return false;*out=result;return true;
}
bool ball_collision_polyhedron_mass_3d_validate(const BallCollisionPolyhedronMass3D* p){
    if(p==NULL||!isfinite(p->signed_volume_m3)||!isfinite(p->volume_m3)||!(p->volume_m3>0)||!isfinite(p->density_kg_m3)||!(p->density_kg_m3>0)||
       !isfinite(p->mass_kg)||!(p->mass_kg>0)||!isfinite(p->center_of_mass_m.x)||!isfinite(p->center_of_mass_m.y)||!isfinite(p->center_of_mass_m.z)||
       !finite_matrix(p->inertia_origin_kg_m2)||!finite_matrix(p->inertia_center_kg_m2))return false;
    const BallCollisionMat3D i=p->inertia_center_kg_m2;return i.m[0][0]>0&&i.m[1][1]>0&&i.m[2][2]>0&&fabs(i.m[0][1]-i.m[1][0])<=1e-10&&fabs(i.m[0][2]-i.m[2][0])<=1e-10&&fabs(i.m[1][2]-i.m[2][1])<=1e-10;
}
