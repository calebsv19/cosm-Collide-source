#include "collision_source_partition_owned_volume_3d.inc"
#include "collision_source_partition_owned_joint_3d.inc"
#include "collision_source_partition_feature_refine_3d.inc"
#include "collision_source_partition_outline_3d.inc"
#include "collision_source_partition_outline_joint_3d.inc"
/* Quality-driven source-region splitting. Proximity does not score candidates.
 * Samples guide the search; the four complete certificates gate owned output. */
static Cell *owned_piece(Context *c,Cell *parent,size_t axis,double low,double high) {
 SourceRegion regions[128];size_t n=0;
 for(size_t i=0;i<parent->region_count;i++){
  SourceRegion r=parent->regions[i];set_coordinate(&r.low,axis,fmax(low,coordinate(r.low,axis)));set_coordinate(&r.high,axis,fmin(high,coordinate(r.high,axis)));
  if(coordinate(r.high,axis)-coordinate(r.low,axis)>1e-12)regions[n++]=r;
 }
 Context trial=*c;trial.regularized_contacts=true;Cell *out=build_regions(&trial,regions,n);c->stats=trial.stats;c->failure=trial.failure;return out;
}
static bool owned_refine_search(Context *c,Cell **cells,size_t *count,double source_volume,double minimum) {
 BallSourceGeometryOracle3D oracle={0};if(!ball_source_geometry_oracle_3d_build(c->source,1e-10,&oracle))return false;
 bool ok=false;size_t trials=0;
 for(size_t i=0;i<*count;i++){
  cell_free(cells[i]->first);cell_free(cells[i]->second);cells[i]->first=cells[i]->second=NULL;
  if(!boundary_quality(c,cells[i],&oracle))goto done;
 }
 c->stats.quality_refinement_attempted=true;
 if(c->config->outline_refinement&&!outline_refine(c,cells,count,source_volume,minimum,&oracle))goto done;
 for(size_t round=0;round<64 && *count<c->config->maximum_parts;round++){
  if(c->config->maximum_work-c->stats.work<10000000)break;
  size_t index=SIZE_MAX;double worst=.0015,total=0;
  for(size_t i=0;i<*count;i++){total+=cells[i]->part.volume_m3;if(!cells[i]->blocked && cells[i]->intrusion>worst){worst=cells[i]->intrusion;index=i;}}
  if(index==SIZE_MAX)break;
  Cell *parent=cells[index],*best[2]={0};double gain=0;bool exhausted=false;
  for(size_t axis=0;axis<3 && !exhausted;axis++){
   double lo=INFINITY,hi=-INFINITY;
   for(size_t i=0;i<parent->region_count;i++){lo=fmin(lo,coordinate(parent->regions[i].low,axis));hi=fmax(hi,coordinate(parent->regions[i].high,axis));}
   double witness=coordinate(parent->witness,axis),near=coordinate(parent->nearest,axis);
   double cuts[10]={(lo+hi)/2,witness,near,witness-.002,witness+.002,lo+(hi-lo)/3,lo+2*(hi-lo)/3,lo+(hi-lo)/4,lo+3*(hi-lo)/4,(witness+near)/2};
   for(size_t k=0;k<10;k++){
    if(cuts[k]<=lo+1e-9||cuts[k]>=hi-1e-9)continue;
    bool duplicate=false;for(size_t j=0;j<k;j++)duplicate |= cuts[j]==cuts[k];if(duplicate)continue;
    if(trials==768||c->config->maximum_work-c->stats.work<10000000){exhausted=true;break;}trials++;
    Cell *candidate[2]={owned_piece(c,parent,axis,-INFINITY,cuts[k]),NULL};
    if(!c->failure)candidate[1]=owned_piece(c,parent,axis,cuts[k],INFINITY);
    bool valid=candidate[0]&&candidate[1]&&!c->failure;
    if(valid)for(size_t j=0;j<2;j++)valid &= candidate[j]->part.volume_m3>=minimum && candidate[j]->patch_error<=c->config->maximum_patch_distance_m;
    if(valid)valid=fabs(total-parent->part.volume_m3+candidate[0]->part.volume_m3+candidate[1]->part.volume_m3-source_volume)/source_volume<=c->config->target_relative_volume_error;
    if(valid){
     if(!spend(c,(uint64_t)(*count+1)*c->source->triangle_count))valid=false;
     else for(size_t t=0;t<c->source->triangle_count;t++)if(parent->covered[t] && !candidate[0]->covered[t] && !candidate[1]->covered[t]){
      bool retained=false;for(size_t j=0;j<*count;j++)if(j!=index && cells[j]->covered[t]){retained=true;break;}
      if(!retained){valid=false;break;}
     }
    }
    if(valid)for(size_t j=0;j<2;j++)if(!boundary_quality(c,candidate[j],&oracle)){valid=false;break;}
    if(c->failure){for(size_t j=0;j<2;j++)cell_free(candidate[j]);if(c->failure==BALL_SOURCE_PARTITION_3D_WORK){c->failure=BALL_SOURCE_PARTITION_3D_NONE;exhausted=true;break;}for(size_t j=0;j<2;j++)cell_free(best[j]);goto done;}
    double improvement=valid?parent->intrusion-fmax(candidate[0]->intrusion,candidate[1]->intrusion):0;
    if(valid && improvement>gain+1e-6){for(size_t j=0;j<2;j++){cell_free(best[j]);best[j]=candidate[j];}gain=improvement;}
    else for(size_t j=0;j<2;j++)cell_free(candidate[j]);
   }
  }
  if(best[0]){cell_free(parent);cells[index]=best[0];cells[(*count)++]=best[1];c->stats.quality_split_count++;}
  else parent->blocked=true;
  if(exhausted)break;
 }
 if(!owned_joint_refine(c,cells,*count,source_volume,minimum,&oracle))goto done;
 if(c->config->feature_refinement && !feature_refine(c,cells,count,source_volume,minimum,&oracle))goto done;
 if(c->config->outline_joint_repartition&&!outline_joint_refine(c,cells,*count,source_volume,minimum,&oracle))goto done;
 c->stats.maximum_sampled_intrusion_m=0;
 for(size_t i=0;i<*count;i++)c->stats.maximum_sampled_intrusion_m=fmax(c->stats.maximum_sampled_intrusion_m,cells[i]->intrusion);
 ok=true;
 done:ball_source_geometry_oracle_3d_free(&oracle);return ok;
}
static bool owned_refine(Context *c,Cell **cells,size_t *count,double source_volume,double minimum) {
 uint64_t reserve=(*count+65)*c->source->triangle_count;
 if(c->config->maximum_work-c->stats.work<=reserve)return true;
 BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work-=reserve;Context search=*c;search.config=&config;
 bool ok=owned_refine_search(&search,cells,count,source_volume,minimum);c->stats=search.stats;
 if(search.failure==BALL_SOURCE_PARTITION_3D_WORK)return true;c->failure=search.failure;return ok;
}
