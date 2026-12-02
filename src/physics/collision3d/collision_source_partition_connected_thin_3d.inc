/* Connected original-surface support is a proposal hint, not a solid-component
 * certificate. Every proposed child is rebuilt from the whole clipped parent. */
typedef struct ConnectedEdge {size_t a,b,triangle;} ConnectedEdge;
static int connected_edge_order(const void *aa,const void *bb){
 const ConnectedEdge *a=aa,*b=bb;
 if(a->a!=b->a)return a->a<b->a?-1:1;
 if(a->b!=b->b)return a->b<b->b?-1:1;
 return a->triangle<b->triangle?-1:a->triangle>b->triangle;
}
static size_t connected_root(size_t *roots,size_t i){
 while(roots[i]!=i){roots[i]=roots[roots[i]];i=roots[i];}return i;
}
static bool connected_edge_support(Context *c,const Cell *cell,BallCollisionVec3 a,BallCollisionVec3 b){
 for(size_t r=0;r<cell->region_count;r++){
  const SourceRegion *region=&cell->regions[r];double lo=0,hi=1;
  for(size_t k=0;k<6+region->plane_count&&lo<=hi;k++){
   if(!spend(c,1))return false;Plane p={{0,0,0},0};
   if(k<6){size_t axis=k/2,side=k%2;set_coordinate(&p.normal,axis,side?1:-1);p.offset=side?coordinate(region->high,axis):-coordinate(region->low,axis);}
   else p=region->planes[k-6];
   double da=dot(p.normal,a)-p.offset,db=dot(p.normal,b)-p.offset;
   if(da>0&&db>0){lo=1;hi=0;break;}
   if(da>0)lo=fmax(lo,da/(da-db));
   if(db>0)hi=fmin(hi,da/(da-db));
  }
  if(hi>lo+1e-12)return true;
 }
 return false;
}
static bool connected_labels(Context *c,const Cell *cell,size_t *labels,size_t *groups){
 size_t nt=c->source->triangle_count;*groups=0;
 if(!spend(c,(uint64_t)nt*32))return false;
 ConnectedEdge *edges=calloc(3*nt,sizeof(*edges));size_t *roots=malloc(nt*sizeof(*roots)),*ids=malloc(nt*sizeof(*ids));
 if(!edges||!roots||!ids){free(edges);free(roots);free(ids);c->failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;return false;}
 size_t ne=0;
 for(size_t i=0;i<nt;i++){
  roots[i]=i;ids[i]=labels[i]=SIZE_MAX;if(!cell->covered[i])continue;
  CoreMeshAssetRuntimeTriangle t=c->source->triangles[i];size_t v[3]={t.a,t.b,t.c};
  for(size_t k=0;k<3;k++){size_t a=v[k],b=v[(k+1)%3];if(a>b){size_t swap=a;a=b;b=swap;}edges[ne++]=(ConnectedEdge){a,b,i};}
 }
 qsort(edges,ne,sizeof(*edges),connected_edge_order);
 for(size_t i=0;i<ne;){size_t end=i+1;while(end<ne&&edges[end].a==edges[i].a&&edges[end].b==edges[i].b)end++;
  if(end-i==2&&connected_edge_support(c,cell,vertex(c,edges[i].a),vertex(c,edges[i].b))){
   size_t a=connected_root(roots,edges[i].triangle),b=connected_root(roots,edges[i+1].triangle);if(a>b){size_t swap=a;a=b;b=swap;}roots[b]=a;
  }
  if(c->failure){free(edges);free(roots);free(ids);return false;}i=end;
 }
 for(size_t i=0;i<nt;i++)if(cell->covered[i]){size_t root=connected_root(roots,i);if(ids[root]==SIZE_MAX)ids[root]=(*groups)++;labels[i]=ids[root];}
 free(edges);free(roots);free(ids);return true;
}
static int connected_plane_order(const void *aa,const void *bb){
 const Plane *a=aa,*b=bb;int order=point_order(&a->normal,&b->normal);if(order)return order;
 return a->offset<b->offset?-1:a->offset>b->offset;
}
static Cell *connected_piece(Context *c,const Cell *parent,Plane plane,bool upper){
 SourceRegion regions[128];
 if(upper){plane.normal=ball_collision_geometry_vec3_scale(plane.normal,-1);plane.offset=-plane.offset;}
 BallCollisionVec3 span=subtract(c->source->local_bounds.max_m,c->source->local_bounds.min_m);double tolerance=fmax(1.,sqrt(dot(span,span)))*1e-12;
 for(size_t i=0;i<parent->region_count;i++){
  regions[i]=parent->regions[i];if(regions[i].plane_count==6)return NULL;
  regions[i].planes[regions[i].plane_count++]=plane;regions[i].plane_contact_tolerance=tolerance;
 }
 Context trial=*c;trial.regularized_contacts=true;trial.triangle_subset=parent->covered;
 Cell *out=build_regions(&trial,regions,parent->region_count);c->stats=trial.stats;c->failure=trial.failure;return out;
}
static bool connected_thin_search(Context *c,Cell **cells,size_t *count,double source_volume,double minimum){
 const size_t initial=*count,nt=c->source->triangle_count;
 size_t *labels=malloc(nt*sizeof(*labels));unsigned char *mask=calloc(nt,1);Plane *planes=calloc(nt*4,sizeof(*planes));
 if(!labels||!mask||!planes){free(labels);free(mask);free(planes);c->failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;return false;}
 bool ok=false;c->stats.thin_grouping_attempted=true;c->stats.connected_stage_calls++;
 for(size_t index=0;index<initial&&*count<c->config->maximum_parts;index++){
  Cell *parent=cells[index];if(parent->regions[0].plane_contact_tolerance>0)continue;
  if(c->config->maximum_work-c->stats.work<1000000)break;
  size_t ng=0;if(!connected_labels(c,parent,labels,&ng))goto done;
  c->stats.connected_surface_groups+=ng;size_t np=0;
  for(size_t group=0;group<ng;group++){
   if(!spend(c,nt))goto done;
   size_t members=0;for(size_t t=0;t<nt;t++){mask[t]=labels[t]==group;members+=mask[t]!=0;}if(members<4)continue;
   BallCollisionVec3 normal={0};ThinLevel cuts[4]={{0}};size_t nc=0;
   if(!thin_discover_view(c,parent,mask,&normal,cuts,&nc))goto done;if(!nc)continue;
   double lo=INFINITY,hi=-INFINITY;
   for(size_t v=0;v<parent->part.vertex_count;v++){double x=dot(normal,parent->part.local_vertices[v]);lo=fmin(lo,x);hi=fmax(hi,x);}
   /* Very different thicknesses in one spatial cell call for coarse spatial
    * separation first. This dimensionless test is discovery, not acceptance. */
   double margin=fmin(cuts[0].offset-lo,hi-cuts[nc-1].offset);
   if(margin<=0||(hi-lo)>8*margin){c->stats.connected_mixed_skips++;continue;}
   for(size_t k=0;k<nc;k++)planes[np++]=(Plane){normal,cuts[k].offset};
  }
  if(!np)continue;qsort(planes,np,sizeof(*planes),connected_plane_order);
  Plane unique[32];size_t nu=0;
  for(size_t i=0;i<np&&nu<32;i++){
   bool duplicate=false;for(size_t k=0;k<nu;k++)duplicate |= dot(unique[k].normal,planes[i].normal)>1-1e-8&&fabs(unique[k].offset-planes[i].offset)<1e-9;
   if(!duplicate)unique[nu++]=planes[i];
  }
  c->stats.connected_plane_candidates+=nu;
  double total=0;for(size_t i=0;i<*count;i++)total+=cells[i]->part.volume_m3;
  Cell *best[2]={0};double best_gain=source_volume*1e-10;
  for(size_t k=0;k<nu;k++){
   Cell *parts[2]={connected_piece(c,parent,unique[k],false),NULL};if(!c->failure)parts[1]=connected_piece(c,parent,unique[k],true);
   bool valid=parts[0]&&parts[1]&&!c->failure;double replacement=0;
   if(valid)for(size_t j=0;j<2;j++){replacement+=parts[j]->part.volume_m3;valid &= parts[j]->part.volume_m3>=minimum&&parts[j]->patch_error<=c->config->maximum_patch_distance_m;}
   double gain=valid?fabs(total-source_volume)-fabs(total-parent->part.volume_m3+replacement-source_volume):0;
   if(valid&&gain>best_gain)valid=feature_coverage(c,cells,*count,&index,1,parts,2);else valid=false;
   if(valid){cell_free(best[0]);cell_free(best[1]);best[0]=parts[0];best[1]=parts[1];best_gain=gain;}else{cell_free(parts[0]);cell_free(parts[1]);}
   if(c->failure){cell_free(best[0]);cell_free(best[1]);goto done;}
  }
  if(best[0]){cell_free(parent);cells[index]=best[0];cells[(*count)++]=best[1];c->stats.connected_layer_splits++;c->stats.thin_grouping_accepted=true;c->stats.thin_seed_parts=*count;}
 }
 ok=true;
 done:free(labels);free(mask);free(planes);return ok;
}
static bool connected_thin_refine(Context *c,Cell **cells,size_t *count,double source_volume,double minimum){
 const uint64_t limit=100000000;uint64_t available=c->config->maximum_work-c->stats.work;
 if(c->stats.connected_work>=limit||available<2000000)return true;
 uint64_t budget=limit-c->stats.connected_work;if(budget>available-1000000)budget=available-1000000;
 BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work=c->stats.work+budget;Context trial=*c;trial.config=&config;uint64_t before=c->stats.work;
 bool ok=connected_thin_search(&trial,cells,count,source_volume,minimum);c->stats=trial.stats;c->stats.connected_work+=trial.stats.work-before;
 if(trial.failure==BALL_SOURCE_PARTITION_3D_WORK||trial.failure==BALL_SOURCE_PARTITION_3D_CAPACITY)return true;
 c->failure=trial.failure;return ok;
}
