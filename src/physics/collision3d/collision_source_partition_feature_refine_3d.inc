/* Bounded source-feature cuts and global capacity recycling. Sampling only
 * guides proposals; unchanged complete geometry certificates decide admission. */
static Cell *feature_piece(Context *c,const Cell *parent,Plane cut,bool opposite) {
 SourceRegion regions[128];
 if(opposite){cut.normal=ball_collision_geometry_vec3_scale(cut.normal,-1);cut.offset=-cut.offset;}
 for(size_t i=0;i<parent->region_count;i++){regions[i]=parent->regions[i];if(regions[i].plane_count==6)return NULL;regions[i].planes[regions[i].plane_count++]=cut;}
 Context trial=*c;trial.regularized_contacts=true;Cell *out=build_regions(&trial,regions,parent->region_count);c->stats=trial.stats;c->failure=trial.failure;return out;
}
static bool feature_coverage(Context *c,Cell **cells,size_t count,const size_t *removed,size_t nr,Cell **replacement,size_t nn) {
 if(!spend(c,(uint64_t)(count+nn)*c->source->triangle_count))return false;
 for(size_t t=0;t<c->source->triangle_count;t++){
  bool lost=false,covered=false;for(size_t k=0;k<nr;k++)lost |= cells[removed[k]]->covered[t];if(!lost)continue;
  for(size_t k=0;k<nn;k++)covered |= replacement[k]->covered[t];
  for(size_t k=0;k<count&&!covered;k++){bool old=false;for(size_t j=0;j<nr;j++)old |= removed[j]==k;if(!old)covered |= cells[k]->covered[t];}
  if(!covered)return false;
 }return true;
}
static bool feature_unit(BallCollisionVec3 input,BallCollisionVec3 *out) {
 double length=sqrt(dot(input,input));if(length<1e-10)return false;*out=ball_collision_geometry_vec3_scale(input,1/length);
 for(size_t i=0;i<3;i++)if(fabs(coordinate(*out,i))>1e-10){if(coordinate(*out,i)<0)*out=ball_collision_geometry_vec3_scale(*out,-1);break;}return true;
}
static void feature_add_normal(BallCollisionVec3 *normals,size_t *count,BallCollisionVec3 input) {
 BallCollisionVec3 normal;if(!feature_unit(input,&normal))return;
 for(size_t i=0;i<*count;i++)if(fabs(dot(normal,normals[i]))>1-1e-6)return;
 if(*count<12)normals[(*count)++]=normal;
}
static bool feature_merge_capacity(Context *c,Cell **cells,size_t *count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle) {
 (void)minimum;size_t best_a=SIZE_MAX,best_b=SIZE_MAX;double closest=INFINITY,total=0;
 for(size_t i=0;i<*count;i++)total+=cells[i]->part.volume_m3;
 /* Prefer nearby safe regions; never merge the offending high-intrusion cell. */
 for(size_t i=0;i<*count;i++)if(cells[i]->intrusion<=.0015)for(size_t j=i+1;j<*count;j++)if(cells[j]->intrusion<=.0015 && cells[i]->region_count+cells[j]->region_count<=128){
  BallCollisionVec3 a=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(cells[i]->part.local_aabb.min_m,cells[i]->part.local_aabb.max_m),.5),b=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(cells[j]->part.local_aabb.min_m,cells[j]->part.local_aabb.max_m),.5);
  double distance=dot(subtract(a,b),subtract(a,b));if(distance<closest){closest=distance;best_a=i;best_b=j;}
 }
 if(best_a==SIZE_MAX)return false;SourceRegion regions[128];size_t n=0;for(size_t k=0;k<cells[best_a]->region_count;k++)regions[n++]=cells[best_a]->regions[k];for(size_t k=0;k<cells[best_b]->region_count;k++)regions[n++]=cells[best_b]->regions[k];
 Context trial=*c;trial.regularized_contacts=true;Cell *merged=build_regions(&trial,regions,n);c->stats=trial.stats;c->failure=trial.failure;
 bool valid=merged&&!c->failure && merged->patch_error<=c->config->maximum_patch_distance_m && fabs(total-cells[best_a]->part.volume_m3-cells[best_b]->part.volume_m3+merged->part.volume_m3-source_volume)/source_volume<=c->config->target_relative_volume_error;
 if(valid)valid=fabs(total-cells[best_a]->part.volume_m3-cells[best_b]->part.volume_m3+merged->part.volume_m3-source_volume)<=fabs(total-source_volume)+source_volume*1e-10;
 size_t removed[2]={best_a,best_b};Cell *replacement[1]={merged};
 if(valid)valid=feature_coverage(c,cells,*count,removed,2,replacement,1) && boundary_quality(c,merged,oracle) && merged->intrusion<=.0015;
 if(!valid){cell_free(merged);return false;}
 cell_free(cells[best_a]);cell_free(cells[best_b]);cells[best_a]=merged;cells[best_b]=cells[--(*count)];c->stats.feature_capacity_merges++;return true;
}
#include "collision_source_partition_feature_pair_3d.inc"
static bool feature_refine_search(Context *c,Cell **cells,size_t *count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle) {
 bool tried[64]={0};
 for(size_t round=0;round<24;round++){
  if(c->config->maximum_work-c->stats.work<10000000)break;
  size_t index=SIZE_MAX;double worst=.0019,total=0;
  for(size_t i=0;i<*count;i++){total+=cells[i]->part.volume_m3;if(!tried[i]&&cells[i]->intrusion>worst){worst=cells[i]->intrusion;index=i;}}
  if(index==SIZE_MAX)break;
  if(*count==c->config->maximum_parts){if(!feature_merge_capacity(c,cells,count,source_volume,minimum,oracle))break;memset(tried,0,sizeof(tried));continue;}
  {
   bool changed=feature_pair(c,cells,*count,index,source_volume,minimum,oracle);if(c->failure)return false;
   if(changed)continue;
   if(cells[index]->part.volume_m3<2*minimum){tried[index]=true;continue;}
  }
  Cell *parent=cells[index];BallCollisionVec3 normals[12];size_t nn=0;
  feature_add_normal(normals,&nn,subtract(parent->witness,parent->nearest));
  /* Nearest source features, sorted independently of source triangle order. */
  double distances[12];BallCollisionVec3 candidates[12];for(size_t k=0;k<12;k++)distances[k]=INFINITY;
  for(size_t t=0;t<c->source->triangle_count;t++)if(parent->covered[t]){
   if(!spend(c,1))return false;CoreMeshAssetRuntimeTriangle tri=c->source->triangles[t];BallCollisionVec3 a=vertex(c,tri.a),b=vertex(c,tri.b),d=vertex(c,tri.c),normal;
   if(!feature_unit(ball_collision_geometry_vec3_cross(subtract(b,a),subtract(d,a)),&normal))continue;
   BallCollisionVec3 center=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(a,ball_collision_geometry_vec3_add(b,d)),1./3);
   double distance=dot(subtract(center,parent->nearest),subtract(center,parent->nearest));
   for(size_t k=0;k<12;k++)if(distance<distances[k] || (distance==distances[k]&&point_order(&normal,&candidates[k])<0)){for(size_t j=11;j>k;j--){distances[j]=distances[j-1];candidates[j]=candidates[j-1];}distances[k]=distance;candidates[k]=normal;break;}
  }
  for(size_t k=0;k<12;k++)if(isfinite(distances[k]))feature_add_normal(normals,&nn,candidates[k]);
  Cell *best[2]={0};double best_gain=0;bool exhausted=false;
  for(size_t axis=0;axis<nn&&!exhausted;axis++){
   double nearest=dot(normals[axis],parent->nearest),witness=dot(normals[axis],parent->witness);
   double cuts[4]={nearest,(nearest+witness)/2,nearest-.001,nearest+.001};
   for(size_t k=0;k<4;k++){
    if(c->stats.feature_trials>=128 || c->config->maximum_work-c->stats.work<10000000){exhausted=true;break;}c->stats.feature_trials++;
    Plane cut={normals[axis],cuts[k]};Cell *candidate[2]={feature_piece(c,parent,cut,false),NULL};if(!c->failure)candidate[1]=feature_piece(c,parent,cut,true);
    bool valid=candidate[0]&&candidate[1]&&!c->failure;double replacement=0,intrusion=0;
    if(valid)for(size_t j=0;j<2;j++){replacement+=candidate[j]->part.volume_m3;valid &= candidate[j]->part.volume_m3>=minimum && candidate[j]->patch_error<=c->config->maximum_patch_distance_m;}
    if(valid)valid=fabs(total-parent->part.volume_m3+replacement-source_volume)/source_volume<=c->config->target_relative_volume_error;
    if(valid)valid=fabs(total-parent->part.volume_m3+replacement-source_volume)<=fabs(total-source_volume)+source_volume*1e-10;
    if(valid)valid=feature_coverage(c,cells,*count,&index,1,candidate,2);
    if(valid)for(size_t j=0;j<2;j++){if(!boundary_quality(c,candidate[j],oracle)){valid=false;break;}intrusion=fmax(intrusion,candidate[j]->intrusion);}
    double gain=parent->intrusion-intrusion;
    if(valid && gain>best_gain+1e-6){for(size_t j=0;j<2;j++){cell_free(best[j]);best[j]=candidate[j];}best_gain=gain;}
    else for(size_t j=0;j<2;j++)cell_free(candidate[j]);
    if(c->failure){if(c->failure==BALL_SOURCE_PARTITION_3D_WORK){c->failure=BALL_SOURCE_PARTITION_3D_NONE;exhausted=true;break;}for(size_t j=0;j<2;j++)cell_free(best[j]);return false;}
   }
  }
  if(best[0]){cell_free(parent);cells[index]=best[0];cells[(*count)++]=best[1];c->stats.feature_splits++;}else tried[index]=true;
  if(exhausted)break;
 }
 return true;
}
static bool feature_refine(Context *c,Cell **cells,size_t *count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle) {
 BallCollisionSourcePartitionConfig3D config=*c->config;uint64_t available=config.maximum_work-c->stats.work;
 if(available<20000000)return true;
 config.maximum_work=c->stats.work+(available<250000000?available:250000000);Context search=*c;search.config=&config;
 bool ok=feature_refine_search(&search,cells,count,source_volume,minimum,oracle);c->stats=search.stats;if(search.failure==BALL_SOURCE_PARTITION_3D_WORK)return true;c->failure=search.failure;return ok;
}
