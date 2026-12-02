/* Reallocate three source-region parents without increasing child count.
 * This stage is scored by geometric intrusion, never expanded proximity. */
static bool owned_joint_refine(Context *c,Cell **cells,size_t count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle) {
 size_t trials=0;
 for(size_t round=0;round<4;round++){
  if(c->config->maximum_work-c->stats.work<10000000)break;
  size_t target=SIZE_MAX;double worst=.0019,total=0;
  for(size_t i=0;i<count;i++){total+=cells[i]->part.volume_m3;if(!cells[i]->merged && cells[i]->intrusion>worst){worst=cells[i]->intrusion;target=i;}}
  if(target==SIZE_MAX)break;
  size_t indices[3]={target,SIZE_MAX,SIZE_MAX};
  for(size_t slot=1;slot<3;slot++){
   size_t rank=0;
   for(size_t j=0;j<count;j++){
    if(j==indices[0]||j==indices[1])continue;
    if(!spend(c,c->source->triangle_count))return false;
    size_t common=0;
    for(size_t k=0;k<c->source->triangle_count;k++)common+=cells[j]->covered[k] && (cells[target]->covered[k] || (slot==2 && cells[indices[1]]->covered[k]));
    if(common>rank){rank=common;indices[slot]=j;}
   }
   if(indices[slot]==SIZE_MAX)break;
  }
  if(indices[2]==SIZE_MAX){cells[target]->merged=true;continue;}
  const Cell *parents[3]={cells[indices[0]],cells[indices[1]],cells[indices[2]]};
  if(parents[0]->region_count+parents[1]->region_count+parents[2]->region_count>128){cells[target]->merged=true;continue;}
  double old=0,old_volume=0;BallCollisionVec3 lo=parents[0]->part.local_aabb.min_m,hi=parents[0]->part.local_aabb.max_m;
  for(size_t k=0;k<3;k++){old=fmax(old,parents[k]->intrusion);old_volume+=parents[k]->part.volume_m3;for(size_t axis=0;axis<3;axis++){set_coordinate(&lo,axis,fmin(coordinate(lo,axis),coordinate(parents[k]->part.local_aabb.min_m,axis)));set_coordinate(&hi,axis,fmax(coordinate(hi,axis),coordinate(parents[k]->part.local_aabb.max_m,axis)));}}
  Cell *best[3]={0};double best_gain=0;bool exhausted=false;
  for(size_t axis=0;axis<3 && !exhausted;axis++)for(size_t second=0;second<3 && !exhausted;second++)if(axis!=second)
   for(size_t kind=0;kind<8;kind++){
    if(trials==48||c->config->maximum_work-c->stats.work<10000000){exhausted=true;break;}trials++;
    double cut=kind<4?coordinate(parents[0]->nearest,axis):(coordinate(lo,axis)+coordinate(hi,axis))/2;
    double cut2=kind%2?coordinate(parents[0]->nearest,second):(coordinate(lo,second)+coordinate(hi,second))/2;
    BallCollisionVec3 low[3],high[3];joint_tree_boxes(axis,cut,second,cut2,(kind/2)%2,low,high);
    Cell *candidate[3]={0};double replacement=0,intrusion=0;bool valid=true;
    for(size_t k=0;k<3;k++){
     candidate[k]=joint_box_group(c,parents,3,low[k],high[k]);
     if(!candidate[k]||c->failure||candidate[k]->part.volume_m3<minimum||candidate[k]->patch_error>c->config->maximum_patch_distance_m){valid=false;break;}
     replacement+=candidate[k]->part.volume_m3;
    }
    if(valid)valid=fabs(total-old_volume+replacement-source_volume)/source_volume<=c->config->target_relative_volume_error;
    if(valid){
     if(!spend(c,(uint64_t)(count+1)*c->source->triangle_count))valid=false;
     else for(size_t t=0;t<c->source->triangle_count;t++)if((parents[0]->covered[t]||parents[1]->covered[t]||parents[2]->covered[t]) && !candidate[0]->covered[t] && !candidate[1]->covered[t] && !candidate[2]->covered[t]){
      bool retained=false;for(size_t k=0;k<count;k++)if(k!=indices[0]&&k!=indices[1]&&k!=indices[2]&&cells[k]->covered[t]){retained=true;break;}if(!retained){valid=false;break;}
     }
    }
    if(valid)for(size_t k=0;k<3;k++){if(!boundary_quality(c,candidate[k],oracle)){valid=false;break;}intrusion=fmax(intrusion,candidate[k]->intrusion);}
    if(c->failure){for(size_t k=0;k<3;k++)cell_free(candidate[k]);if(c->failure==BALL_SOURCE_PARTITION_3D_WORK){c->failure=BALL_SOURCE_PARTITION_3D_NONE;exhausted=true;break;}for(size_t k=0;k<3;k++)cell_free(best[k]);return false;}
    double gain=old-intrusion;
    if(valid && gain>best_gain+1e-6){for(size_t k=0;k<3;k++){cell_free(best[k]);best[k]=candidate[k];}best_gain=gain;}
    else for(size_t k=0;k<3;k++)cell_free(candidate[k]);
   }
  if(best[0]){for(size_t k=0;k<3;k++){cell_free(cells[indices[k]]);cells[indices[k]]=best[k];}c->stats.quality_joint_count++;}
  else cells[target]->merged=true;
  if(exhausted)break;
 }
 return true;
}
