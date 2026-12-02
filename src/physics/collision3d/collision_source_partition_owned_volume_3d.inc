/* Try source-interior contact ownership when a box partition stalls above the
 * volume target. Retain every source triangle before accepting a replacement. */
static bool owned_volume_repair(Context *c,Cell **cells,size_t *count_pointer,double source_volume,double minimum) {
 size_t count=*count_pointer;
 double total=0;for(size_t i=0;i<count;i++)total+=cells[i]->part.volume_m3;
 if(fabs(total-source_volume)/source_volume<=c->config->target_relative_volume_error)return true;
 uint64_t reserve=(count+2)*c->source->triangle_count;
 for(size_t i=0;i<count;i++){
  if(c->config->maximum_work-c->stats.work<=reserve+1000000)break;
  BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work-=reserve;Context trial=*c;trial.config=&config;trial.regularized_contacts=true;
  Cell *p=build_regions(&trial,cells[i]->regions,cells[i]->region_count);c->stats=trial.stats;
  if(trial.failure){cell_free(p);if(trial.failure==BALL_SOURCE_PARTITION_3D_WORK)break;c->failure=trial.failure;return false;}
  if(!p)continue;
  bool valid=p->part.volume_m3>=minimum && p->patch_error<=c->config->maximum_patch_distance_m;
  double next=total-cells[i]->part.volume_m3+p->part.volume_m3;
  valid &= fabs(next-source_volume)+source_volume*1e-10<fabs(total-source_volume);
  if(valid){
   if(!spend(c,(uint64_t)(count+1)*c->source->triangle_count)){cell_free(p);return false;}
   for(size_t t=0;t<c->source->triangle_count;t++)if(cells[i]->covered[t] && !p->covered[t]){
    bool covered=false;for(size_t k=0;k<count;k++)if(k!=i && cells[k]->covered[t]){covered=true;break;}if(!covered){valid=false;break;}
   }
  }
  if(valid){cell_free(cells[i]);cells[i]=p;total=next;c->stats.quality_volume_repair_count++;}else cell_free(p);
 }
 /* Inclusive box contacts can also stall a nonconvex cell's volume search.
  * Re-evaluate source splits with interior-contact ownership, rather than
  * loosening the global volume or minimum-child requirements. */
 for(size_t round=0;round<64 && count<c->config->maximum_parts && fabs(total-source_volume)/source_volume>c->config->target_relative_volume_error;round++){
  if(c->config->maximum_work-c->stats.work<=reserve+1000000)break;
  Cell *best[2]={0};size_t index=SIZE_MAX;double gain=source_volume*1e-10;bool exhausted=false;
  for(size_t i=0;i<count;i++){
   if(cells[i]->region_count!=1)continue;
   BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work-=reserve;Context trial=*c;trial.config=&config;trial.regularized_contacts=true;
   Cell probe=*cells[i];probe.first=probe.second=NULL;probe.evaluated=false;evaluate_cell(&trial,&probe,minimum);c->stats=trial.stats;
   if(trial.failure){cell_free(probe.first);cell_free(probe.second);if(trial.failure==BALL_SOURCE_PARTITION_3D_WORK){exhausted=true;break;}for(size_t k=0;k<2;k++)cell_free(best[k]);c->failure=trial.failure;return false;}
   Cell *a=probe.first,*b=probe.second;bool valid=a&&b;
   if(valid)valid=a->part.volume_m3>=minimum && b->part.volume_m3>=minimum && a->patch_error<=c->config->maximum_patch_distance_m && b->patch_error<=c->config->maximum_patch_distance_m;
   double next=valid?total-cells[i]->part.volume_m3+a->part.volume_m3+b->part.volume_m3:total;
   double improvement=fabs(total-source_volume)-fabs(next-source_volume);
   if(valid && improvement>gain){
    if(!spend(c,(uint64_t)(count+1)*c->source->triangle_count)){cell_free(a);cell_free(b);for(size_t k=0;k<2;k++)cell_free(best[k]);return false;}
    for(size_t t=0;t<c->source->triangle_count;t++)if(cells[i]->covered[t]&&!a->covered[t]&&!b->covered[t]){
     bool covered=false;for(size_t k=0;k<count;k++)if(k!=i&&cells[k]->covered[t]){covered=true;break;}if(!covered){valid=false;break;}
    }
   }else valid=false;
   if(valid){cell_free(best[0]);cell_free(best[1]);best[0]=a;best[1]=b;index=i;gain=improvement;}else{cell_free(a);cell_free(b);}
  }
  if(!best[0])break;
  total=total-cells[index]->part.volume_m3+best[0]->part.volume_m3+best[1]->part.volume_m3;
  cell_free(cells[index]);cells[index]=best[0];cells[count++]=best[1];*count_pointer=count;c->stats.quality_volume_repair_count++;
  if(exhausted)break;
 }
 return true;
}
