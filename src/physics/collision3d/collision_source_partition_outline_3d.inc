/* Original sharp edges supply outline planes; samples guide proposals only.
 * Both children retain the whole original-source region and physical gates. */
typedef struct OutlineEdge {size_t a,b,triangle;} OutlineEdge;
typedef struct OutlinePlane {Plane plane;double distance;} OutlinePlane;
static int outline_edge_order(const void *aa,const void *bb){
 const OutlineEdge *a=aa,*b=bb;if(a->a!=b->a)return a->a<b->a?-1:1;if(a->b!=b->b)return a->b<b->b?-1:1;return a->triangle<b->triangle?-1:a->triangle>b->triangle;
}
static int outline_plane_order(const void *aa,const void *bb){
 const OutlinePlane *a=aa,*b=bb;if(a->distance!=b->distance)return a->distance<b->distance?-1:1;int n=point_order(&a->plane.normal,&b->plane.normal);return n?n:a->plane.offset<b->plane.offset?-1:a->plane.offset>b->plane.offset;
}
static BallCollisionVec3 outline_face_normal(Context *c,size_t i){
 CoreMeshAssetRuntimeTriangle t=c->source->triangles[i];BallCollisionVec3 n={0};feature_unit(ball_collision_geometry_vec3_cross(subtract(vertex(c,t.b),vertex(c,t.a)),subtract(vertex(c,t.c),vertex(c,t.a))),&n);return n;
}
static bool outline_planes(Context *c,const Cell *parent,OutlinePlane out[24],size_t *count){
 size_t nt=c->source->triangle_count,ne=0,np=0;*count=0;
 if(!spend(c,(uint64_t)nt*40))return false;
 OutlineEdge *edges=calloc(3*nt,sizeof(*edges));OutlinePlane *planes=calloc(12*nt,sizeof(*planes));
 if(!edges||!planes){free(edges);free(planes);c->failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;return false;}
 for(size_t i=0;i<nt;i++){CoreMeshAssetRuntimeTriangle t=c->source->triangles[i];size_t v[3]={t.a,t.b,t.c};for(size_t k=0;k<3;k++){size_t a=v[k],b=v[(k+1)%3];if(a>b){size_t swap=a;a=b;b=swap;}edges[ne++]=(OutlineEdge){a,b,i};}}
 qsort(edges,ne,sizeof(*edges),outline_edge_order);
 for(size_t i=0;i<ne;){size_t end=i+1;while(end<ne&&edges[end].a==edges[i].a&&edges[end].b==edges[i].b)end++;
  if(end-i==2&&(parent->covered[edges[i].triangle]||parent->covered[edges[i+1].triangle])){
   BallCollisionVec3 normals[2]={outline_face_normal(c,edges[i].triangle),outline_face_normal(c,edges[i+1].triangle)};
   if(fabs(dot(normals[0],normals[1]))<.995){
    BallCollisionVec3 a=vertex(c,edges[i].a),b=vertex(c,edges[i].b),tangent;
    if(feature_unit(subtract(b,a),&tangent)){
     BallCollisionVec3 delta=subtract(b,a);double length2=dot(delta,delta),u=fmax(0,fmin(1,dot(subtract(parent->nearest,a),delta)/length2));BallCollisionVec3 near=interpolate(a,b,u);
     double distance=dot(subtract(near,parent->nearest),subtract(near,parent->nearest));
     for(size_t k=0;k<4;k++){
      BallCollisionVec3 normal=tangent;BallCollisionVec3 point=k==3?b:a;
      if(k<2&&!feature_unit(ball_collision_geometry_vec3_cross(tangent,normals[k]),&normal))continue;
      planes[np++]=(OutlinePlane){{normal,dot(normal,point)},distance};
     }
    }
   }
  }i=end;
 }
 qsort(planes,np,sizeof(*planes),outline_plane_order);
 for(size_t i=0;i<np&&*count<24;i++){
  bool duplicate=false;for(size_t k=0;k<*count;k++)duplicate |= dot(out[k].plane.normal,planes[i].plane.normal)>1-1e-8&&fabs(out[k].plane.offset-planes[i].plane.offset)<1e-9;
  if(!duplicate)out[(*count)++]=planes[i];
 }
 free(edges);free(planes);return true;
}
static Cell *outline_piece(Context *c,const Cell *parent,Plane plane,bool opposite){
 SourceRegion regions[128];if(opposite){plane.normal=ball_collision_geometry_vec3_scale(plane.normal,-1);plane.offset=-plane.offset;}
 BallCollisionVec3 span=subtract(c->source->local_bounds.max_m,c->source->local_bounds.min_m);double tolerance=fmax(1.,sqrt(dot(span,span)))*1e-12;
 for(size_t i=0;i<parent->region_count;i++){regions[i]=parent->regions[i];if(regions[i].plane_count==6)return NULL;regions[i].planes[regions[i].plane_count++]=plane;regions[i].plane_contact_tolerance=tolerance;}
 Context trial=*c;trial.regularized_contacts=true;trial.triangle_subset=parent->covered;Cell *out=build_regions(&trial,regions,parent->region_count);c->stats=trial.stats;c->failure=trial.failure;return out;
}
static bool outline_search(Context *c,Cell **cells,size_t *count,double volume,double minimum,BallSourceGeometryOracle3D *oracle){
 bool tried[64]={0};
 for(size_t round=0;round<32&&*count<c->config->maximum_parts;round++){
  if(c->config->maximum_work-c->stats.work<10000000)break;
  size_t index=SIZE_MAX;double worst=.0015,total=0;
  for(size_t i=0;i<*count;i++){total+=cells[i]->part.volume_m3;if(!tried[i]&&cells[i]->part.volume_m3>=2*minimum&&cells[i]->intrusion>worst){worst=cells[i]->intrusion;index=i;}}
  if(index==SIZE_MAX)break;Cell *parent=cells[index],*best[2]={0};double gain=0;OutlinePlane planes[24];size_t np=0;
  if(!outline_planes(c,parent,planes,&np))return false;
  for(size_t k=0;k<np;k++){
   if(c->config->maximum_work-c->stats.work<10000000)break;c->stats.outline_trials++;
   Cell *candidate[2]={outline_piece(c,parent,planes[k].plane,false),NULL};if(!c->failure)candidate[1]=outline_piece(c,parent,planes[k].plane,true);
   bool valid=candidate[0]&&candidate[1]&&!c->failure;double replacement=0,intrusion=0;
   if(valid)for(size_t j=0;j<2;j++){replacement+=candidate[j]->part.volume_m3;valid &= candidate[j]->part.volume_m3>=minimum&&candidate[j]->patch_error<=c->config->maximum_patch_distance_m;}
   if(valid)valid=fabs(total-parent->part.volume_m3+replacement-volume)<=fmin(c->config->target_relative_volume_error*volume,fabs(total-volume)+volume*1e-10);
   if(valid)valid=feature_coverage(c,cells,*count,&index,1,candidate,2);
   if(valid)for(size_t j=0;j<2;j++){if(!boundary_quality(c,candidate[j],oracle)){valid=false;break;}intrusion=fmax(intrusion,candidate[j]->intrusion);}
   if(valid&&parent->intrusion-intrusion>gain+1e-6){for(size_t j=0;j<2;j++){cell_free(best[j]);best[j]=candidate[j];}gain=parent->intrusion-intrusion;}else{cell_free(candidate[0]);cell_free(candidate[1]);}
   if(c->failure){cell_free(best[0]);cell_free(best[1]);return false;}
  }
  if(best[0]){cell_free(parent);cells[index]=best[0];cells[(*count)++]=best[1];c->stats.outline_splits++;}else tried[index]=true;
 }
 return true;
}
static bool outline_refine(Context *c,Cell **cells,size_t *count,double volume,double minimum,BallSourceGeometryOracle3D *oracle){
 uint64_t available=c->config->maximum_work-c->stats.work;if(available<30000000)return true;
 BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work=c->stats.work+(available<180000000?available:180000000);Context search=*c;search.config=&config;uint64_t before=c->stats.work;
 bool ok=outline_search(&search,cells,count,volume,minimum,oracle);c->stats=search.stats;c->stats.outline_work+=search.stats.work-before;
 if(search.failure==BALL_SOURCE_PARTITION_3D_WORK)return true;c->failure=search.failure;return ok;
}
