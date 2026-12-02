#include "physics/collision3d/collision_source_capacity_3d.h"
/* Source ownership is unique and based on actual convex distance. The old
 * expanded half-space masks remain separate proximity metadata. */
static bool build_owned_provenance(const BallCollisionMeshSource3D *source,
                                   BallCollisionVhacdAsset3D *asset) {
 BallCollisionVhacdProvenance3D *p=&asset->provenance;
 CanonicalTriangle *canonical=malloc(source->triangle_count*sizeof(*canonical));BallCollisionChildMask3D *owners=calloc(source->triangle_count,sizeof(*owners));
 if(!canonical||!owners){free(canonical);free(owners);return false;}
 for(size_t i=0;i<source->triangle_count;i++){
  CoreMeshAssetRuntimeTriangle t=source->triangles[i];size_t ids[3]={t.a,t.b,t.c};for(size_t k=0;k<3;k++)canonical[i].points[k]=source_vertex(source,ids[k]);qsort(canonical[i].points,3,sizeof(BallCollisionVec3),compare_point);
 }
 qsort(canonical,source->triangle_count,sizeof(*canonical),compare_triangle);
 p->proximity_mask_by_triangle=p->child_mask_by_triangle;p->child_mask_by_triangle=owners;
 p->proximity_multiply_assigned_triangle_count=p->multiply_assigned_triangle_count;
 p->assigned_triangle_count=p->unassigned_triangle_count=p->multiply_assigned_triangle_count=0;
 p->maximum_centroid_distance_m=0;
 for(size_t i=0;i<source->triangle_count;i++){
  BallCollisionVec3 center=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(canonical[i].points[0],ball_collision_geometry_vec3_add(canonical[i].points[1],canonical[i].points[2])),1./3);
  double best=INFINITY;size_t owner=SIZE_MAX;
  for(size_t j=0;j<asset->part_count;j++){
   double distance=0;
   if(point_plane_error(&asset->parts[j],center)>0){
    BallGjkShape3D shape={.kind=BALL_GJK_SHAPE_3D_CONVEX_ASSET,.orientation={1,0,0,0},.data.convex_asset=&asset->parts[j]};BallPolytopeClosestPointResult3D q;
    if(!ball_polytope_closest_point_3d(&shape,center,&q)){free(canonical);return false;}distance=q.distance_m;
   }
   if(distance<best){best=distance;owner=j;}
  }
  if(!isfinite(best)){free(canonical);return false;}
  p->maximum_centroid_distance_m=fmax(p->maximum_centroid_distance_m,best);
  if(best<=.002){p->primary_child_by_triangle[i]=owner;ball_child_mask_set(&p->child_mask_by_triangle[i],owner);p->assigned_triangle_count++;}
  else {p->primary_child_by_triangle[i]=SIZE_MAX;p->unassigned_triangle_count++;}
 }
 p->coverage_ratio=(double)p->assigned_triangle_count/source->triangle_count;free(canonical);return true;
}
static bool owned_record_valid(const BallCollisionVhacdAsset3D *a) {
 const BallOwnedQuality3D *q=&a->quality;
 if(a->provenance.source_triangle_count>BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES)return false;
 if(!q->measured||q->geometry_hash!=ball_collision_owned_geometry_hash_3d(a->parts,a->part_count)||q->source_hash!=a->source_hash||q->settings_hash!=a->settings_hash||q->tolerance_m!=.002||q->maximum_overlap_ratio!=a->config.maximum_aggregate_hull_volume_bias||!isfinite(q->overlap.pairwise_volume_upper_m3)||q->overlap.pairwise_volume_upper_m3<0||!isfinite(q->overlap.numeric_margin_m)||q->overlap.numeric_margin_m<=0||q->overlap.work>100000000||q->overlap.tested_pairs!=a->part_count*(a->part_count-1)/2||q->overlap.positive_aabb_pairs>q->overlap.tested_pairs||!a->provenance.proximity_mask_by_triangle||!isfinite(a->provenance.maximum_centroid_distance_m)||a->provenance.maximum_centroid_distance_m<0)return false;
 size_t near=0;
 for(size_t i=0;i<a->provenance.source_triangle_count;i++){
  BallCollisionChildMask3D owner=a->provenance.child_mask_by_triangle[i],proximity=a->provenance.proximity_mask_by_triangle[i];
  if(ball_child_mask_count(owner)>1||!ball_child_mask_valid(proximity,a->part_count))return false;
  near+=ball_child_mask_count(proximity)>1;
 }
 if(near!=a->provenance.proximity_multiply_assigned_triangle_count||a->provenance.multiply_assigned_triangle_count!=0)return false;
 for(size_t i=0;i<4;i++){
  const BallGeometryCertificate3D *d=&q->direction[i];
  if((d->status==BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND && (d->witness_lower_m!=0 || d->certified_upper_m>.002)) || (d->status==BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE && d->witness_lower_m<=.002))return false;
  if(d->status<BALL_GEOMETRY_CERTIFICATE_UNRESOLVED||d->status>BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE||d->cells==0||d->cells>1048576||d->source_triangles>BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES||q->work[i]==0||q->work[i]>1000000000||!isfinite(d->witness_m.x)||!isfinite(d->witness_m.y)||!isfinite(d->witness_m.z)||!isfinite(d->certified_upper_m)||d->certified_upper_m<0||!isfinite(d->witness_lower_m)||d->witness_lower_m<0)return false;
 }
 return true;
}
