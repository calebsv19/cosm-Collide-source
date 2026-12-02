/* A minimum-size offending region cannot be bisected on its own. Pool its
 * original source regions with a neighbour and repartition the joint material
 * into two children; the child count and minimum material stay unchanged. */
static bool feature_pair(Context *c,Cell **cells,size_t count,size_t index,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle) {
 Cell *parent=cells[index];double total=0;for(size_t i=0;i<count;i++)total+=cells[i]->part.volume_m3;
 size_t neighbors[3]={SIZE_MAX,SIZE_MAX,SIZE_MAX};double distances[3]={INFINITY,INFINITY,INFINITY};
 BallCollisionVec3 pc=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(parent->part.local_aabb.min_m,parent->part.local_aabb.max_m),.5);
 for(size_t i=0;i<count;i++)if(i!=index&&parent->region_count+cells[i]->region_count<=128){
  BallCollisionVec3 center=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(cells[i]->part.local_aabb.min_m,cells[i]->part.local_aabb.max_m),.5);double d=dot(subtract(center,pc),subtract(center,pc));
  for(size_t k=0;k<3;k++)if(d<distances[k]){for(size_t j=2;j>k;j--){distances[j]=distances[j-1];neighbors[j]=neighbors[j-1];}distances[k]=d;neighbors[k]=i;break;}
 }
 BallCollisionVec3 normals[12];size_t nn=0;feature_add_normal(normals,&nn,subtract(parent->witness,parent->nearest));
 /* The closest original triangle plane supplies the second feature direction. */
 double nearest=INFINITY;BallCollisionVec3 source_normal={0};
 for(size_t t=0;t<c->source->triangle_count;t++)if(parent->covered[t]){
  if(!spend(c,1))return false;CoreMeshAssetRuntimeTriangle tri=c->source->triangles[t];BallCollisionVec3 a=vertex(c,tri.a),b=vertex(c,tri.b),d=vertex(c,tri.c),normal;
  if(!feature_unit(ball_collision_geometry_vec3_cross(subtract(b,a),subtract(d,a)),&normal))continue;
  BallCollisionVec3 center=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(a,ball_collision_geometry_vec3_add(b,d)),1./3);double distance=dot(subtract(center,parent->nearest),subtract(center,parent->nearest));
  if(distance<nearest || (distance==nearest&&point_order(&normal,&source_normal)<0)){nearest=distance;source_normal=normal;}
 }
 feature_add_normal(normals,&nn,source_normal);
 for(size_t n=0;n<3;n++)if(neighbors[n]!=SIZE_MAX){
  size_t other=neighbors[n];Cell group={0};group.region_count=parent->region_count+cells[other]->region_count;memcpy(group.regions,parent->regions,parent->region_count*sizeof(SourceRegion));memcpy(group.regions+parent->region_count,cells[other]->regions,cells[other]->region_count*sizeof(SourceRegion));
  double old=fmax(parent->intrusion,cells[other]->intrusion);
  for(size_t axis=0;axis<nn;axis++)for(size_t k=0;k<3;k++){
   if(c->config->maximum_work-c->stats.work<3000000 || c->stats.feature_trials>=192)return false;c->stats.feature_trials++;
   double a=dot(normals[axis],parent->nearest),b=dot(normals[axis],parent->witness);Plane cut={normals[axis],k==0?a:k==1?(a+b)/2:dot(normals[axis],pc)};
   Cell *parts[2]={feature_piece(c,&group,cut,false),NULL};if(!c->failure)parts[1]=feature_piece(c,&group,cut,true);
   bool valid=parts[0]&&parts[1]&&!c->failure;double volume=0,intrusion=0;
   if(valid)for(size_t j=0;j<2;j++){volume+=parts[j]->part.volume_m3;valid &= parts[j]->part.volume_m3>=minimum&&parts[j]->patch_error<=c->config->maximum_patch_distance_m;}
   if(valid)valid=fabs(total-parent->part.volume_m3-cells[other]->part.volume_m3+volume-source_volume)/source_volume<=c->config->target_relative_volume_error;
   if(valid)valid=fabs(total-parent->part.volume_m3-cells[other]->part.volume_m3+volume-source_volume)<=fabs(total-source_volume)+source_volume*1e-10;
   size_t removed[2]={index,other};if(valid)valid=feature_coverage(c,cells,count,removed,2,parts,2);
   if(valid)for(size_t j=0;j<2;j++){if(!boundary_quality(c,parts[j],oracle)){valid=false;break;}intrusion=fmax(intrusion,parts[j]->intrusion);}
   if(valid&&intrusion<old-1e-6){cell_free(parent);cell_free(cells[other]);cells[index]=parts[0];cells[other]=parts[1];c->stats.feature_joint_repartitions++;return true;}
   cell_free(parts[0]);cell_free(parts[1]);if(c->failure)return false;
  }
 }
 return false;
}
