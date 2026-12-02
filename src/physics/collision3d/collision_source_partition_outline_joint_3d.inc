/* Count-preserving source-region recuts run even at full child capacity.
 * No hull union or proxy samples substitute for original-source construction. */
static double outline_box_gap(const Cell *a,const Cell *b){
 double gap=0;for(size_t k=0;k<3;k++){double d=fmax(0,fmax(coordinate(a->part.local_aabb.min_m,k)-coordinate(b->part.local_aabb.max_m,k),coordinate(b->part.local_aabb.min_m,k)-coordinate(a->part.local_aabb.max_m,k)));gap+=d*d;}return gap;
}
/* Exact outline planes alone can strand sub-minimum slivers. Add offsets
 * through pooled material centers without relaxing the minimum-child gate. */
static bool outline_joint_planes(Context *c,const Cell *group,const Cell **parents,size_t n,OutlinePlane out[24],size_t *count){
 OutlinePlane source[24];size_t ns=0;*count=0;if(!outline_planes(c,group,source,&ns))return false;
 for(size_t k=0;k<ns&&*count<24;k++){
  BallCollisionVec3 normal=source[k].plane.normal;double low=INFINITY,high=-INFINITY,center=0,volume=0;
  for(size_t j=0;j<n;j++){
   if(!spend(c,parents[j]->part.vertex_count+1))return false;
   center+=dot(normal,parents[j]->part.local_centroid_m)*parents[j]->part.volume_m3;volume+=parents[j]->part.volume_m3;
   for(size_t v=0;v<parents[j]->part.vertex_count;v++){double x=dot(normal,parents[j]->part.local_vertices[v]);low=fmin(low,x);high=fmax(high,x);}
  }
  center/=volume;double offsets[4]={source[k].plane.offset,center,(low+high)/2,(source[k].plane.offset+center)/2};
  for(size_t j=0;j<4&&*count<24;j++){
   if(offsets[j]<=low+1e-10||offsets[j]>=high-1e-10)continue;bool duplicate=false;
   for(size_t v=0;v<*count;v++)duplicate |= dot(out[v].plane.normal,normal)>1-1e-8&&fabs(out[v].plane.offset-offsets[j])<1e-9;
   if(!duplicate)out[(*count)++]=(OutlinePlane){{normal,offsets[j]},source[k].distance};
  }
 }
 return true;
}
static bool outline_joint_candidate(Context *c,Cell **cells,size_t count,const size_t *removed,size_t nr,Cell **parts,size_t np,double total,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle,double *intrusion){
 double replacement=0,old_volume=0;*intrusion=0;
 for(size_t j=0;j<np;j++)if(!parts[j]||c->failure){c->stats.outline_joint_hull_refusals++;return false;}
 for(size_t j=0;j<np;j++)if(parts[j]->part.volume_m3<minimum){c->stats.outline_joint_small_refusals++;return false;}
 for(size_t j=0;j<np;j++)if(parts[j]->patch_error>c->config->maximum_patch_distance_m){c->stats.outline_joint_patch_refusals++;return false;}
 for(size_t j=0;j<np;j++)replacement+=parts[j]->part.volume_m3;
 for(size_t j=0;j<nr;j++)old_volume+=cells[removed[j]]->part.volume_m3;
 if(fabs(total-old_volume+replacement-source_volume)>c->config->target_relative_volume_error*source_volume){c->stats.outline_joint_volume_refusals++;return false;}
 if(!feature_coverage(c,cells,count,removed,nr,parts,np)){c->stats.outline_joint_coverage_refusals++;return false;}
 for(size_t j=0;j<np;j++){if(!boundary_quality(c,parts[j],oracle))return false;*intrusion=fmax(*intrusion,parts[j]->intrusion);}
 return true;
}
static bool outline_joint_search(Context *c,Cell **cells,size_t count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle){
 bool tried[64]={0};size_t trials=0;
 for(size_t round=0;round<16;round++){
  if(c->config->maximum_work-c->stats.work<3000000)break;
  size_t index=SIZE_MAX;double worst=.0019,total=0;
  for(size_t i=0;i<count;i++){total+=cells[i]->part.volume_m3;if(!tried[i]&&cells[i]->intrusion>worst){worst=cells[i]->intrusion;index=i;}}
  if(index==SIZE_MAX)break;Cell *parent=cells[index];size_t neighbors[4]={SIZE_MAX,SIZE_MAX,SIZE_MAX,SIZE_MAX};double distances[4]={INFINITY,INFINITY,INFINITY,INFINITY};
  for(size_t i=0;i<count;i++)if(i!=index&&parent->region_count+cells[i]->region_count<=128){
   if(!spend(c,1))return false;
   double distance=outline_box_gap(parent,cells[i]);
   BallCollisionVec3 delta=subtract(parent->part.local_centroid_m,cells[i]->part.local_centroid_m);distance+=dot(delta,delta)*1e-6;
   if(cells[i]->part.volume_m3<2*minimum)distance+=dot(subtract(parent->part.local_aabb.max_m,parent->part.local_aabb.min_m),subtract(parent->part.local_aabb.max_m,parent->part.local_aabb.min_m))*1e-4;
   for(size_t k=0;k<4;k++)if(distance<distances[k]){for(size_t j=3;j>k;j--){distances[j]=distances[j-1];neighbors[j]=neighbors[j-1];}distances[k]=distance;neighbors[k]=i;break;}
  }
  Cell *best[3]={0};size_t best_other=SIZE_MAX,best_third=SIZE_MAX;double best_gain=0;
  for(size_t n=0;n<4&&neighbors[n]!=SIZE_MAX;n++){
   size_t other=neighbors[n];Cell group={0};group.region_count=parent->region_count+cells[other]->region_count;
   memcpy(group.regions,parent->regions,parent->region_count*sizeof(SourceRegion));memcpy(group.regions+parent->region_count,cells[other]->regions,cells[other]->region_count*sizeof(SourceRegion));
   group.covered=calloc(c->source->triangle_count,1);if(!group.covered){c->failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;goto fail;}
   if(!spend(c,c->source->triangle_count)){free(group.covered);goto fail;}
   for(size_t t=0;t<c->source->triangle_count;t++)group.covered[t]=parent->covered[t]||cells[other]->covered[t];group.nearest=parent->nearest;group.witness=parent->witness;
   const Cell *pair_parents[2]={parent,cells[other]};OutlinePlane planes[24];size_t np=0;if(!outline_joint_planes(c,&group,pair_parents,2,planes,&np)){free(group.covered);goto fail;}
   double old=fmax(parent->intrusion,cells[other]->intrusion);
   for(size_t k=0;k<np;k++){
    if(trials>=128||c->config->maximum_work-c->stats.work<3000000)break;trials++;c->stats.outline_joint_trials++;
    Cell *parts[2]={outline_piece(c,&group,planes[k].plane,false),NULL};if(!c->failure)parts[1]=outline_piece(c,&group,planes[k].plane,true);
    size_t removed[2]={index,other};double intrusion=0;bool valid=outline_joint_candidate(c,cells,count,removed,2,parts,2,total,source_volume,minimum,oracle,&intrusion);
    double gain=old-intrusion;if(valid&&gain<=1e-6)c->stats.outline_joint_gain_refusals++;
    if(valid&&gain>best_gain+1e-6){for(size_t j=0;j<3;j++){cell_free(best[j]);best[j]=j<2?parts[j]:NULL;}best_other=other;best_third=SIZE_MAX;best_gain=gain;}else{cell_free(parts[0]);cell_free(parts[1]);}
    if(c->failure){free(group.covered);goto fail;}
   }
   /* Borrow a third neighboring source region and recut a two-plane tree. */
   if(n+1<4&&neighbors[n+1]!=SIZE_MAX&&group.region_count+cells[neighbors[n+1]]->region_count<=128){
    size_t third=neighbors[n+1];Cell trio=group;memcpy(trio.regions+trio.region_count,cells[third]->regions,cells[third]->region_count*sizeof(SourceRegion));trio.region_count+=cells[third]->region_count;
    for(size_t t=0;t<c->source->triangle_count;t++)trio.covered[t] |= cells[third]->covered[t];
    if(!spend(c,c->source->triangle_count)){free(group.covered);goto fail;}
    OutlinePlane tree[24];size_t nplanes=0;if(!outline_planes(c,&trio,tree,&nplanes)){free(group.covered);goto fail;}
    for(size_t first=0;first<nplanes&&first<6;first++)for(size_t second=0;second<nplanes&&second<6;second++)if(first!=second){
     if(trials>=128||c->config->maximum_work-c->stats.work<3000000)break;trials++;c->stats.outline_joint_trials++;
     Plane split=tree[first].plane;Cell branch=trio;bool room=true;
     for(size_t r=0;r<branch.region_count;r++){if(branch.regions[r].plane_count>=5){room=false;break;}Plane opposite={ball_collision_geometry_vec3_scale(split.normal,-1),-split.offset};branch.regions[r].planes[branch.regions[r].plane_count++]=opposite;}
     if(!room)continue;
     Cell *parts[3]={outline_piece(c,&trio,split,false),NULL,NULL};if(!c->failure)parts[1]=outline_piece(c,&branch,tree[second].plane,false);if(!c->failure)parts[2]=outline_piece(c,&branch,tree[second].plane,true);
     size_t removed[3]={index,other,third};double intrusion=0;bool valid=outline_joint_candidate(c,cells,count,removed,3,parts,3,total,source_volume,minimum,oracle,&intrusion);
     double gain=fmax(old,cells[third]->intrusion)-intrusion;if(valid&&gain<=1e-6)c->stats.outline_joint_gain_refusals++;
     if(valid&&gain>best_gain+1e-6){for(size_t j=0;j<3;j++){cell_free(best[j]);best[j]=parts[j];}best_other=other;best_third=third;best_gain=gain;}else for(size_t j=0;j<3;j++)cell_free(parts[j]);
     if(c->failure){free(group.covered);goto fail;}
    }
   }
   free(group.covered);
  }
  if(best[0]){cell_free(parent);cell_free(cells[best_other]);cells[index]=best[0];cells[best_other]=best[1];if(best_third!=SIZE_MAX){cell_free(cells[best_third]);cells[best_third]=best[2];}memset(tried,0,sizeof(tried));c->stats.outline_joint_commits++;}else tried[index]=true;
  if(trials>=128)break;continue;
 fail:cell_free(best[0]);cell_free(best[1]);cell_free(best[2]);return false;
 }
 return true;
}
static bool outline_joint_refine(Context *c,Cell **cells,size_t count,double source_volume,double minimum,BallSourceGeometryOracle3D *oracle){
 uint64_t available=c->config->maximum_work-c->stats.work;if(available<5000000)return true;
 BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work=c->stats.work+(available<50000000?available:50000000);Context search=*c;search.config=&config;uint64_t before=c->stats.work;
 bool ok=outline_joint_search(&search,cells,count,source_volume,minimum,oracle);c->stats=search.stats;c->stats.outline_joint_work+=search.stats.work-before;
 if(search.failure==BALL_SOURCE_PARTITION_3D_WORK)return true;c->failure=search.failure;return ok;
}
