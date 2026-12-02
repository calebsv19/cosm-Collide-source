#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_owned_quality_3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
typedef struct OwnedView {CoreMeshAssetRuntimeDocument doc;BallCollisionMeshSource3D source;} OwnedView;
static uint64_t owned_hash(uint64_t h,const void *p,size_t n){const unsigned char *v=p;for(size_t i=0;i<n;i++){h^=v[i];h*=UINT64_C(1099511628211);}return h;}
uint64_t ball_collision_owned_geometry_hash_3d(const BallCollisionConvexAsset3D *parts,size_t count){
 uint64_t h=UINT64_C(1469598103934665603),n=count;h=owned_hash(h,&n,sizeof(n));
 for(size_t i=0;i<count;i++){
  const BallCollisionConvexAsset3D *p=&parts[i];n=p->vertex_count;h=owned_hash(h,&n,sizeof(n));
  for(size_t k=0;k<p->vertex_count;k++){double xyz[3]={p->local_vertices[k].x,p->local_vertices[k].y,p->local_vertices[k].z};for(size_t a=0;a<3;a++){double v=xyz[a]==0?0:xyz[a];h=owned_hash(h,&v,sizeof(v));}}
  n=p->face_count;h=owned_hash(h,&n,sizeof(n));
  for(size_t k=0;k<p->face_count;k++)for(size_t a=0;a<3;a++){n=p->faces[k].vertex_indices[a];h=owned_hash(h,&n,sizeof(n));}
 }return h;
}
/* Canonicalize the read-only oracle view, preserving each oriented triangle.
 * Traversal work is serialized, so equivalent source permutations must visit
 * the same primitives in the same order. Original source arrays stay intact. */
typedef struct OwnedVertex { CoreObjectVec3 position; size_t original; } OwnedVertex;
static int owned_vertex_order(const void *aa,const void *bb) {
 const OwnedVertex *a=aa,*b=bb;
 const double av[3]={a->position.x,a->position.y,a->position.z},bv[3]={b->position.x,b->position.y,b->position.z};
 for(size_t i=0;i<3;i++){if(av[i]<bv[i])return -1;if(av[i]>bv[i])return 1;}
 return a->original<b->original?-1:a->original>b->original;
}
static int owned_triangle_order(const void *aa,const void *bb) {
 const CoreMeshAssetRuntimeTriangle *a=aa,*b=bb;
 const size_t av[3]={a->a,a->b,a->c},bv[3]={b->a,b->b,b->c};
 for(size_t i=0;i<3;i++){if(av[i]<bv[i])return -1;if(av[i]>bv[i])return 1;}return 0;
}
static bool owned_canonicalize(CoreMeshAssetRuntimeDocument *doc) {
 OwnedVertex *vertices=calloc(doc->vertex_count,sizeof(*vertices));size_t *map=calloc(doc->vertex_count,sizeof(*map));
 if(!vertices||!map){free(vertices);free(map);return false;}
 for(size_t i=0;i<doc->vertex_count;i++)vertices[i]=(OwnedVertex){doc->vertices[i].position,i};
 qsort(vertices,doc->vertex_count,sizeof(*vertices),owned_vertex_order);
 for(size_t i=0;i<doc->vertex_count;i++){doc->vertices[i].position=vertices[i].position;map[vertices[i].original]=i;}
 for(size_t i=0;i<doc->triangle_count;i++){
  CoreMeshAssetRuntimeTriangle *t=&doc->triangles[i];size_t v[3]={map[t->a],map[t->b],map[t->c]},first=0;
  if(v[1]<v[first])first=1;if(v[2]<v[first])first=2;
  t->a=v[first];t->b=v[(first+1)%3];t->c=v[(first+2)%3];
 }
 qsort(doc->triangles,doc->triangle_count,sizeof(*doc->triangles),owned_triangle_order);
 free(vertices);free(map);return true;
}
static bool owned_view(OwnedView *view,const BallCollisionMeshSource3D *source,
 const BallCollisionConvexAsset3D *part,BallCollisionVec3 origin) {
 size_t nv=source?source->vertex_count:part->vertex_count,nt=source?source->triangle_count:part->face_count;
 view->doc.vertices=calloc(nv,sizeof(*view->doc.vertices));view->doc.triangles=calloc(nt,sizeof(*view->doc.triangles));if(!view->doc.vertices||!view->doc.triangles)return false;
 strcpy(view->doc.contract.asset_id,"owned_quality_view");view->doc.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;
 view->doc.contract.vertex_count=view->doc.vertex_count=nv;view->doc.contract.triangle_count=view->doc.triangle_count=nt;
 CoreMeshAssetBounds3 bounds={.min={INFINITY,INFINITY,INFINITY},.max={-INFINITY,-INFINITY,-INFINITY}};
 for(size_t i=0;i<nv;i++){
  BallCollisionVec3 p=part?part->local_vertices[i]:(BallCollisionVec3){source->vertices[i].position.x,source->vertices[i].position.y,source->vertices[i].position.z};p=ball_collision_geometry_vec3_sub(p,origin);
  view->doc.vertices[i].position=(CoreObjectVec3){p.x,p.y,p.z};bounds.min.x=fmin(bounds.min.x,p.x);bounds.min.y=fmin(bounds.min.y,p.y);bounds.min.z=fmin(bounds.min.z,p.z);bounds.max.x=fmax(bounds.max.x,p.x);bounds.max.y=fmax(bounds.max.y,p.y);bounds.max.z=fmax(bounds.max.z,p.z);
 }
 for(size_t i=0;i<nt;i++)view->doc.triangles[i]=source?source->triangles[i]:(CoreMeshAssetRuntimeTriangle){part->faces[i].vertex_indices[0],part->faces[i].vertex_indices[1],part->faces[i].vertex_indices[2],"owned"};
 view->doc.contract.local_bounds=bounds;if(!owned_canonicalize(&view->doc))return false;BallCollisionMeshSource3DFailure failure;
 return ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(&view->doc,&view->source,&failure);
}
bool ball_collision_owned_quality_3d_measure(const BallCollisionMeshSource3D *source,
 const BallCollisionConvexAsset3D *parts,size_t count,double limit,BallOwnedQuality3D *out) {
 if(!out||!source||!parts||count<2||count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN||!isfinite(limit)||limit<0||limit>.05||!ball_collision_mesh_source_3d_validate_for_decomposition(source))return false;
 BallOwnedQuality3D result={.tolerance_m=.002,.maximum_overlap_ratio=limit};
 if(!ball_collision_convex_overlap_3d_measure(parts,count,UINT64_C(100000000),&result.overlap))return false;
 result.geometry_hash=ball_collision_owned_geometry_hash_3d(parts,count);
 OwnedView *views=calloc(count+1,sizeof(*views));BallSourceGeometryOracle3D *oracles=calloc(count+1,sizeof(*oracles));if(!views||!oracles){free(views);free(oracles);return false;}
 BallCollisionVec3 origin=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(source->local_bounds.min_m,source->local_bounds.max_m),.5);
 BallCollisionVec3 span=ball_collision_geometry_vec3_sub(source->local_bounds.max_m,source->local_bounds.min_m);double margin=fmax(1.,sqrt(ball_collision_geometry_vec3_dot(span,span)))*1e-11;
 bool ok=false;
 for(size_t i=0;i<=count;i++)if(!owned_view(&views[i],i?NULL:source,i?&parts[i-1]:NULL,origin)||!ball_source_geometry_oracle_3d_build(&views[i].source,margin,&oracles[i]))goto done;
 BallCollisionAabb3D bounds=views[1].source.local_bounds;
 for(size_t i=2;i<=count;i++){BallCollisionAabb3D b=views[i].source.local_bounds;bounds.min_m.x=fmin(bounds.min_m.x,b.min_m.x);bounds.min_m.y=fmin(bounds.min_m.y,b.min_m.y);bounds.min_m.z=fmin(bounds.min_m.z,b.min_m.z);bounds.max_m.x=fmax(bounds.max_m.x,b.max_m.x);bounds.max_m.y=fmax(bounds.max_m.y,b.max_m.y);bounds.max_m.z=fmax(bounds.max_m.z,b.max_m.z);}
 BallGeometryOracleSet3D sets[2]={{&oracles[0],1,views[0].source.local_bounds},{&oracles[1],count,bounds}};
 BallGeometryCertificateConfig3D config={.tolerance_m=.002,.max_depth=40,.max_cells=1048576};
 for(size_t i=0;i<4;i++){
  const BallGeometryOracleSet3D *from=&sets[i%2],*to=&sets[1-i%2];BallSourceGeometryBudget3D budget={.remaining=1000000000};
  bool measured=i<2?ball_geometry_certificate_3d_surface(from,to,&config,&budget,&result.direction[i]):ball_geometry_certificate_3d_volume(from,to,&config,&budget,&result.direction[i]);
  if(!measured)goto done;result.work[i]=budget.used;
  result.direction[i].witness_m=ball_collision_geometry_vec3_add(result.direction[i].witness_m,origin);
 }
 result.measured=true;*out=result;ok=true;
 done:
 for(size_t i=0;i<=count;i++){ball_source_geometry_oracle_3d_free(&oracles[i]);free(views[i].doc.vertices);free(views[i].doc.triangles);}free(views);free(oracles);return ok;
}
bool ball_collision_owned_quality_3d_passes(const BallOwnedQuality3D *q,double volume) {
 if(!q||!q->measured||!isfinite(volume)||volume<=0||q->tolerance_m!=.002||!isfinite(q->maximum_overlap_ratio)||q->maximum_overlap_ratio<0||q->maximum_overlap_ratio>.05||!isfinite(q->overlap.pairwise_volume_upper_m3)||q->overlap.pairwise_volume_upper_m3<0||q->overlap.pairwise_volume_upper_m3/volume>q->maximum_overlap_ratio)return false;
 for(size_t i=0;i<4;i++)if(q->direction[i].status!=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND||!isfinite(q->direction[i].certified_upper_m)||q->direction[i].certified_upper_m<0||q->direction[i].certified_upper_m>.002||q->direction[i].witness_lower_m!=0||!isfinite(q->direction[i].witness_m.x)||!isfinite(q->direction[i].witness_m.y)||!isfinite(q->direction[i].witness_m.z)||q->direction[i].cells==0||q->work[i]==0||q->work[i]>1000000000||q->direction[i].cells>1048576)return false;
 return true;
}
