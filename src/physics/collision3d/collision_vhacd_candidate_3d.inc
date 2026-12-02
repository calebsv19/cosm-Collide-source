#include "physics/collision3d/collision_source_capacity_3d.h"
/* External proposal construction is separated from native physical admission.
 * Original source identity, mass/frame, coverage, overlap and all four complete
 * geometry certificates remain owned by this module. */
static bool candidate_refuse(BallCollisionVhacdAssetFailure3D *failure,BallCollisionVhacdAssetFailure3D reason){if(failure)*failure=reason;return false;}
static bool build_candidate_parts(const BallCollisionMeshSource3D *source,const BallCollisionVhacdCandidate3D *candidate,BallCollisionVhacdAsset3D *asset,BallCollisionVhacdAssetFailure3D *failure){
 if(candidate->source_hash!=asset->source_hash||!candidate->parts||!candidate->part_count||candidate->part_count>asset->config.backend.maximum_hulls||candidate->part_count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN||candidate->construction_work>UINT64_C(1000000000)||source->connected_component_count!=1||source->vertex_count>BALL_COLLISION_SOURCE_PROFILE_MAX_VERTICES||source->triangle_count>BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT);
 asset->part_count=candidate->part_count;asset->parts=calloc(asset->part_count,sizeof(*asset->parts));if(!asset->parts)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT);
 for(size_t i=0;i<asset->part_count;i++){
  const BallCollisionVhacdHull3D *input=&candidate->parts[i];if(!input->points_xyz||input->point_count<4||input->point_count>256)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT);
  BallCollisionVec3 cloud[256];
  for(size_t j=0;j<input->point_count;j++){
   cloud[j]=(BallCollisionVec3){input->points_xyz[3*j],input->points_xyz[3*j+1],input->points_xyz[3*j+2]};
   if(!isfinite(cloud[j].x)||!isfinite(cloud[j].y)||!isfinite(cloud[j].z))return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT);
   if(cloud[j].x<source->local_bounds.min_m.x-.002||cloud[j].x>source->local_bounds.max_m.x+.002||cloud[j].y<source->local_bounds.min_m.y-.002||cloud[j].y>source->local_bounds.max_m.y+.002||cloud[j].z<source->local_bounds.min_m.z-.002||cloud[j].z>source->local_bounds.max_m.z+.002)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT);
  }
  qsort(cloud,input->point_count,sizeof(*cloud),compare_point);
  if(!source_partition_feature_hull(source->asset_id,cloud,input->point_count,asset->config.backend.maximum_vertices_per_hull,&asset->parts[i],NULL)||!ball_collision_convex_asset_3d_validate(&asset->parts[i]))return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_HULL);
  BallGjkShape3D shape={.kind=BALL_GJK_SHAPE_3D_CONVEX_ASSET,.orientation={1,0,0,0},.data.convex_asset=&asset->parts[i]};
  for(size_t j=0;j<input->point_count;j++)if(point_plane_error(&asset->parts[i],cloud[j])>1e-9){BallPolytopeClosestPointResult3D q;if(!ball_polytope_closest_point_3d(&shape,cloud[j],&q)||q.distance_m+1e-8>.001)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_PATCH);}
 }
 /* Retain original source vertices within the existing 1 mm patch budget,
  * independently of the later continuous 2 mm coverage certificates. */
 for(size_t v=0;v<source->vertex_count;v++){
  CoreObjectVec3 original=source->vertices[v].position;BallCollisionVec3 p={original.x,original.y,original.z};double best=INFINITY;
  for(size_t i=0;i<asset->part_count;i++){
   if(point_plane_error(&asset->parts[i],p)<=1e-9){best=0;break;}
   BallGjkShape3D shape={.kind=BALL_GJK_SHAPE_3D_CONVEX_ASSET,.orientation={1,0,0,0},.data.convex_asset=&asset->parts[i]};BallPolytopeClosestPointResult3D q;
   if(ball_polytope_closest_point_3d(&shape,p,&q))best=fmin(best,q.distance_m);
  }
  if(best+1e-8>.001)return candidate_refuse(failure,BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_SOURCE_VERTICES);
 }
 asset->output_hash=ball_collision_owned_geometry_hash_3d(asset->parts,asset->part_count);
 const unsigned char *tag=(const unsigned char*)BALL_COLLISION_SOURCE_PATCH_VERSION;
 for(size_t i=0;i<=strlen((const char*)tag);i++){asset->settings_hash^=tag[i];asset->settings_hash*=UINT64_C(1099511628211);}
 const unsigned char *geometry=(const unsigned char*)&asset->output_hash;for(size_t i=0;i<sizeof(asset->output_hash);i++){asset->settings_hash^=geometry[i];asset->settings_hash*=UINT64_C(1099511628211);}
 return true;
}
