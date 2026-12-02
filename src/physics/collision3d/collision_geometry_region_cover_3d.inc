/* Proxy faces propose spatial cuts; only original-source clipping and verified
 * kernel witnesses prove coverage. The complete binary tree partitions the
 * original bounding box, even when the proxy hints overlap or have gaps. */
typedef struct RegionPlane {BallCollisionVec3 n;double h;} RegionPlane;
typedef struct RegionTree {RegionPlane cut;BallCollisionChildMask3D children;int left,right;} RegionTree;
typedef struct RegionProof {const BallGeometryOracleSet3D *from,*to;const BallGeometryCertificateConfig3D *config;BallSourceGeometryBudget3D *budget;BallGeometryCertificate3D *result;RegionTree tree[2*BALL_COLLISION_COMPLEX_CHILDREN_3D-1];size_t nodes;} RegionProof;
static double region_dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static bool region_build(RegionProof *p,BallCollisionChildMask3D mask,unsigned depth,int *index) {
 if(p->nodes==2*BALL_COLLISION_COMPLEX_CHILDREN_3D-1||depth>p->config->max_depth)return false;
 int at=(int)p->nodes++;*index=at;p->tree[at]=(RegionTree){.children=mask,.left=-1,.right=-1};
 if(ball_child_mask_count(mask)==1)return true;
 size_t total=0;for(size_t k=0;k<p->to->count;k++)if(ball_child_mask_has(mask,k))total++;
 size_t best_score=0;RegionPlane best={0};BallCollisionChildMask3D best_left={0},best_right={0};
 double slack=p->config->tolerance_m*.01;
 for(size_t child=0;child<p->to->count;child++)if(ball_child_mask_has(mask,child)) {
  const BallCollisionMeshSource3D *s=p->to->children[child].bvh.source;
  size_t faces[8]={0};double areas[8]={0};size_t used=0;
  for(size_t f=0;f<s->triangle_count;f++) {
   if(!union_spend(p->budget))return false;
   CoreMeshAssetRuntimeTriangle t=s->triangles[f];CoreObjectVec3 a=s->vertices[t.a].position,b=s->vertices[t.b].position,c=s->vertices[t.c].position;
   BallCollisionVec3 n=ball_collision_geometry_vec3_cross((BallCollisionVec3){b.x-a.x,b.y-a.y,b.z-a.z},(BallCollisionVec3){c.x-a.x,c.y-a.y,c.z-a.z});double area=length(n);
   size_t j=0;while(j<used&&areas[j]>=area)j++;if(j==8)continue;
   for(size_t k=used<8?used:7;k>j;k--){faces[k]=faces[k-1];areas[k]=areas[k-1];}faces[j]=f;areas[j]=area;if(used<8)used++;
  }
  for(size_t f=0;f<used;f++) {
   CoreMeshAssetRuntimeTriangle t=s->triangles[faces[f]];CoreObjectVec3 a=s->vertices[t.a].position,b=s->vertices[t.b].position,c=s->vertices[t.c].position;
   BallCollisionVec3 n=ball_collision_geometry_vec3_cross((BallCollisionVec3){b.x-a.x,b.y-a.y,b.z-a.z},(BallCollisionVec3){c.x-a.x,c.y-a.y,c.z-a.z});double norm=length(n);if(!(norm>0))continue;n=mul(n,1/norm);double h=region_dot(n,(BallCollisionVec3){a.x,a.y,a.z});
   BallCollisionChildMask3D left={0},right={0};size_t nl=0,nr=0;bool separating=true;
   for(size_t k=0;k<p->to->count;k++)if(ball_child_mask_has(mask,k)) {
    const BallCollisionMeshSource3D *mesh=p->to->children[k].bvh.source;double lo=INFINITY,hi=-INFINITY;
    for(size_t v=0;v<mesh->vertex_count;v++) {
     if(!union_spend(p->budget))return false;CoreObjectVec3 q=mesh->vertices[v].position;double d=region_dot(n,(BallCollisionVec3){q.x,q.y,q.z})-h;lo=fmin(lo,d);hi=fmax(hi,d);
    }
    if(hi<=slack){ball_child_mask_set(&left,k);nl++;}
    else if(lo>=-slack){ball_child_mask_set(&right,k);nr++;}
    else {separating=false;break;}
   }
   size_t score=nl<nr?nl:nr;
   if(separating&&score>best_score){best_score=score;best=(RegionPlane){n,h};best_left=left;best_right=right;}
   if(best_score==total/2)break;
  }
  if(best_score==total/2)break;
 }
 if(!best_score)return false;
 int left,right;if(!region_build(p,best_left,depth+1,&left)||!region_build(p,best_right,depth+1,&right))return false;
 p->tree[at].cut=best;p->tree[at].left=left;p->tree[at].right=right;return true;
}
#include "physics/collision3d/collision_geometry_region_predicates_3d.inc"
/* Expanded halfspaces absorb clipping roundoff. Triple intersections enumerate
 * every cell vertex; ill conditioning refuses this optional proof. */
static bool region_vertices(RegionProof *p,const RegionPlane *planes,size_t count,GeometryPointCloud *cloud) {
 double reserve=64*margin(p->from);
 for(size_t i=0;i<count;i++)for(size_t j=i+1;j<count;j++)for(size_t k=j+1;k<count;k++) {
  if(!union_spend(p->budget))return false;
  BallCollisionVec3 a=planes[i].n,b=planes[j].n,c=planes[k].n;
  long double bc[3]={(long double)b.y*c.z-(long double)b.z*c.y,(long double)b.z*c.x-(long double)b.x*c.z,(long double)b.x*c.y-(long double)b.y*c.x};
  long double ca[3]={(long double)c.y*a.z-(long double)c.z*a.y,(long double)c.z*a.x-(long double)c.x*a.z,(long double)c.x*a.y-(long double)c.y*a.x};
  long double ab[3]={(long double)a.y*b.z-(long double)a.z*b.y,(long double)a.z*b.x-(long double)a.x*b.z,(long double)a.x*b.y-(long double)a.y*b.x};
  long double determinant=(long double)a.x*bc[0]+(long double)a.y*bc[1]+(long double)a.z*bc[2];
  if(determinant==0) {
   /* Skip only symbolic dependencies: exactly parallel input normals or
    * a coordinate identically zero in all three normals. Cancellation in
    * a general determinant is uncertainty, never evidence of dependence. */
   bool pair=region_parallel(a,b)||region_parallel(a,c)||region_parallel(b,c);
   if(pair||(a.x==0&&b.x==0&&c.x==0)||(a.y==0&&b.y==0&&c.y==0)||(a.z==0&&b.z==0&&c.z==0))continue;
   return false;
  }
  long double det_error=32*LDBL_EPSILON,coords[3],error=0;
  if(fabsl(determinant)<=det_error)return false;
  long double h0=(long double)planes[i].h+reserve,h1=(long double)planes[j].h+reserve,h2=(long double)planes[k].h+reserve;
  for(unsigned axis=0;axis<3;axis++) {
   coords[axis]=(bc[axis]*h0+ca[axis]*h1+ab[axis]*h2)/determinant;
   long double numerator_error=64*LDBL_EPSILON*(fabsl(h0)+fabsl(h1)+fabsl(h2));
   long double e=(numerator_error+det_error*fabsl(coords[axis]))/(fabsl(determinant)-det_error)+2*DBL_EPSILON*fabsl(coords[axis]);if(e>error)error=e;
  }
  BallCollisionVec3 x={(double)coords[0],(double)coords[1],(double)coords[2]};
  bool inside=true;
  for(size_t m=0;m<count;m++) {
   if(!union_spend(p->budget))return false;
   RegionPlane q=planes[m];long double d=(long double)q.n.x*coords[0]+(long double)q.n.y*coords[1]+(long double)q.n.z*coords[2]-q.h-reserve;
   long double bound=(fabsl(q.n.x)+fabsl(q.n.y)+fabsl(q.n.z))*error+16*LDBL_EPSILON*(fabsl(coords[0])+fabsl(coords[1])+fabsl(coords[2])+fabsl(q.h));
   if(d>bound){inside=false;break;}
  }
  if(inside&&error>margin(p->from))return false;
  if(inside&&!geometry_cloud_add(cloud,x,p->budget))return false;
 }
 return !cloud->full&&cloud->count>=4;
}
static bool region_leaf(RegionProof *p,BallCollisionChildMask3D mask,const RegionPlane *planes,size_t count) {
 size_t child=ball_child_mask_first(mask);if(child>=p->to->count)return false;
 const BallSourceGeometryOracle3D *target=&p->to->children[child];const BallCollisionMeshSource3D *source=p->from->children[0].bvh.source;
 GeometryPointCloud vertices={0};if(!region_vertices(p,planes,count,&vertices))return false;
 BallCollisionAabb3D bounds={vertices.points[0],vertices.points[0]};double tolerance=p->config->tolerance_m-1024*margin(p->from)-1024*margin(p->to);
 if(!(tolerance>0))return false;
 for(size_t i=0;i<vertices.count;i++) {
  BallCollisionVec3 v=vertices.points[i];bounds.min_m.x=fmin(bounds.min_m.x,v.x);bounds.min_m.y=fmin(bounds.min_m.y,v.y);bounds.min_m.z=fmin(bounds.min_m.z,v.z);bounds.max_m.x=fmax(bounds.max_m.x,v.x);bounds.max_m.y=fmax(bounds.max_m.y,v.y);bounds.max_m.z=fmax(bounds.max_m.z,v.z);
  BallSourceGeometryPoint3D q;if(!ball_source_geometry_oracle_3d_point(&p->from->children[0],v,p->budget,&q))return false;
  if(q.signed_distance_m<=8*margin(p->from)){bool covered=false;if(!ball_source_geometry_oracle_3d_convex_covers(target,&v,1,tolerance,p->budget,&covered)||!covered)return false;}
 }
 double reserve=128*margin(p->from);
 for(size_t f=0;f<source->triangle_count;f++) {
  if(!union_spend(p->budget))return false;
  CoreMeshAssetRuntimeTriangle t=source->triangles[f];size_t ids[]={t.a,t.b,t.c};BallCollisionVec3 polygon[64],next[64];size_t used=3;
  BallCollisionAabb3D box={0};
  for(size_t k=0;k<3;k++){CoreObjectVec3 v=source->vertices[ids[k]].position;polygon[k]=(BallCollisionVec3){v.x,v.y,v.z};if(!k)box.min_m=box.max_m=polygon[k];else {box.min_m.x=fmin(box.min_m.x,v.x);box.min_m.y=fmin(box.min_m.y,v.y);box.min_m.z=fmin(box.min_m.z,v.z);box.max_m.x=fmax(box.max_m.x,v.x);box.max_m.y=fmax(box.max_m.y,v.y);box.max_m.z=fmax(box.max_m.z,v.z);}}
  if(box.max_m.x<bounds.min_m.x-reserve||box.min_m.x>bounds.max_m.x+reserve||box.max_m.y<bounds.min_m.y-reserve||box.min_m.y>bounds.max_m.y+reserve||box.max_m.z<bounds.min_m.z-reserve||box.min_m.z>bounds.max_m.z+reserve)continue;
  for(size_t plane=0;plane<count&&used;plane++) {
   size_t n=0;
   for(size_t k=0;k<used;k++) {
    if(!union_spend(p->budget)||!union_spend(p->budget))return false;
    BallCollisionVec3 a=polygon[k],b=polygon[(k+1)%used];RegionPlane q=planes[plane];long double da=(long double)q.n.x*a.x+(long double)q.n.y*a.y+(long double)q.n.z*a.z-q.h-reserve,db=(long double)q.n.x*b.x+(long double)q.n.y*b.y+(long double)q.n.z*b.z-q.h-reserve;
    if(da<=0){if(n==64)return false;next[n++]=a;}
    if((da<0&&db>0)||(da>0&&db<0)){if(n==64)return false;long double u=da/(da-db);next[n++]=(BallCollisionVec3){a.x+(double)(u*((long double)b.x-a.x)),a.y+(double)(u*((long double)b.y-a.y)),a.z+(double)(u*((long double)b.z-a.z))};}
   }
   used=n;memcpy(polygon,next,used*sizeof(*polygon));
  }
  if(used){++p->result->source_triangles;bool covered=false;if(!ball_source_geometry_oracle_3d_convex_covers(target,polygon,used,tolerance,p->budget,&covered)||!covered)return false;}
 }
 return true;
}
static bool region_traverse(RegionProof *p,int node,RegionPlane *planes,size_t count,unsigned depth) {
 if(!cell(p->result,p->config,depth))return false;
 RegionTree *t=&p->tree[node];if(t->left<0)return region_leaf(p,t->children,planes,count);
 if(count>=46)return false;planes[count]=t->cut;
 if(!region_traverse(p,t->left,planes,count+1,depth+1))return false;
 planes[count]=(RegionPlane){mul(t->cut.n,-1),-t->cut.h};return region_traverse(p,t->right,planes,count+1,depth+1);
}
static bool region_cover(const BallGeometryOracleSet3D *from,const BallGeometryOracleSet3D *to,
 const BallGeometryCertificateConfig3D *config,BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *result,bool *covered) {
 *covered=false;if(from->count!=1||to->count<2||(to->count<=64 && from->children[0].bvh.source->triangle_count<=512))return true;
 RegionProof p={.from=from,.to=to,.config=config,.budget=budget,.result=result};int root;
 BallCollisionChildMask3D mask={0};for(size_t i=0;i<to->count;i++)ball_child_mask_set(&mask,i);
 if(!region_build(&p,mask,0,&root))return !budget->failure;
 BallCollisionAabb3D b=from->bounds;RegionPlane planes[46]={{{1,0,0},b.max_m.x},{{-1,0,0},-b.min_m.x},{{0,1,0},b.max_m.y},{{0,-1,0},-b.min_m.y},{{0,0,1},b.max_m.z},{{0,0,-1},-b.min_m.z}};
 *covered=region_traverse(&p,root,planes,6,0);return !budget->failure;
}
