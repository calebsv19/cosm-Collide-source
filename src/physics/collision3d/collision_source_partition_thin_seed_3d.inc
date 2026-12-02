/* Geometry-discovered thin layers. Quantized normals are candidate keys only;
 * every point and clip plane is derived from the unmodified source geometry. */
typedef struct ThinFace {
    int64_t key[3];
    BallCollisionVec3 normal, center;
    double area;
} ThinFace;
typedef struct ThinLevel { double offset, area; } ThinLevel;
static int thin_face_order(const void *aa,const void *bb) {
    const ThinFace *a=aa,*b=bb;
    for(size_t k=0;k<3;k++)if(a->key[k]!=b->key[k])return a->key[k]<b->key[k]?-1:1;
    int order=point_order(&a->center,&b->center);if(order)return order;
    return a->area<b->area?-1:a->area>b->area;
}
static int thin_level_order(const void *aa,const void *bb) {
    const ThinLevel *a=aa,*b=bb;return a->offset<b->offset?-1:a->offset>b->offset;
}
static bool thin_discover_view(Context *c,const Cell *cell,const unsigned char *mask,BallCollisionVec3 *normal,ThinLevel *cuts,size_t *cut_count) {
    *cut_count=0;size_t nt=c->source->triangle_count;
    if(!spend(c,(uint64_t)nt*32))return false;
    ThinFace *faces=calloc(nt,sizeof(*faces));ThinLevel *levels=calloc(nt,sizeof(*levels));
    if(!faces||!levels){free(faces);free(levels);c->failure=BALL_SOURCE_PARTITION_3D_ALLOCATION;return false;}
    double total_area=0;size_t nf=0;
    for(size_t i=0;i<nt;i++){
        if(mask&&!mask[i])continue;
        CoreMeshAssetRuntimeTriangle t=c->source->triangles[i];BallCollisionVec3 a=vertex(c,t.a),b=vertex(c,t.b),d=vertex(c,t.c);
        BallCollisionVec3 n=ball_collision_geometry_vec3_cross(subtract(b,a),subtract(d,a));double length=sqrt(dot(n,n));
        if(!isfinite(length)||length<=0){free(faces);free(levels);return true;}
        n=ball_collision_geometry_vec3_scale(n,1/length);
        for(size_t k=0;k<3;k++)if(fabs(coordinate(n,k))>1e-10){if(coordinate(n,k)<0)n=ball_collision_geometry_vec3_scale(n,-1);break;}
        faces[nf].normal=n;faces[nf].area=length/2;total_area+=length/2;
        faces[nf].center=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(a,ball_collision_geometry_vec3_add(b,d)),1./3);
        for(size_t k=0;k<3;k++)faces[nf].key[k]=(int64_t)llround(coordinate(n,k)*1e6);
        nf++;
    }
    nt=nf;if(!nt){free(faces);free(levels);return true;}
    qsort(faces,nt,sizeof(*faces),thin_face_order);
    total_area=0;for(size_t i=0;i<nt;i++)total_area+=faces[i].area;
    size_t first=0,last=0;double best_area=0;
    for(size_t i=0;i<nt;){size_t end=i+1;double area=faces[i].area;
        while(end<nt&&memcmp(faces[i].key,faces[end].key,sizeof(faces[i].key))==0)area+=faces[end++].area;
        if(area>best_area){best_area=area;first=i;last=end;}i=end;
    }
    bool ok=true;
    if(best_area<total_area*.25)goto done;
    *normal=faces[first].normal;
    double low=INFINITY,high=-INFINITY;
    size_t nv=cell?cell->part.vertex_count:c->source->vertex_count;
    for(size_t i=0;i<nv;i++){double value=dot(*normal,cell?cell->part.local_vertices[i]:vertex(c,i));low=fmin(low,value);high=fmax(high,value);}
    BallCollisionVec3 span=cell?subtract(cell->part.local_aabb.max_m,cell->part.local_aabb.min_m):subtract(c->source->local_bounds.max_m,c->source->local_bounds.min_m);double diagonal=sqrt(dot(span,span));
    if(high-low>diagonal*.15||high-low<1e-8)goto done;
    size_t nl=last-first;
    for(size_t i=0;i<nl;i++)levels[i]=(ThinLevel){dot(*normal,faces[first+i].center),faces[first+i].area};
    qsort(levels,nl,sizeof(*levels),thin_level_order);
    double tolerance=fmax(1.,diagonal)*1e-9;
    for(size_t i=0;i<nl;){size_t end=i+1;double area=levels[i].area,weighted=levels[i].offset*area;
        while(end<nl&&levels[end].offset-levels[i].offset<=tolerance){area+=levels[end].area;weighted+=levels[end].offset*levels[end].area;end++;}
        double offset=weighted/area;
        if(offset>low+tolerance&&offset<high-tolerance&&area>=best_area*.005){
            size_t index=*cut_count;
            if(index<4)(*cut_count)++;else{index=0;for(size_t k=1;k<4;k++)if(cuts[k].area<cuts[index].area)index=k;}
            if(index<4&&(*cut_count<4||cuts[index].area<area||cuts[index].area==0))cuts[index]=(ThinLevel){offset,area};
        }i=end;
    }
    qsort(cuts,*cut_count,sizeof(*cuts),thin_level_order);
 done:free(faces);free(levels);return ok;
}
static bool thin_discover(Context *c,BallCollisionVec3 *normal,ThinLevel *cuts,size_t *count){return thin_discover_view(c,NULL,NULL,normal,cuts,count);}
static bool thin_seed_search(Context *c,Cell **cells,size_t *count,double source_volume,double minimum) {
    BallCollisionVec3 normal={0};ThinLevel cuts[4]={{0}};size_t nc=0;
    c->stats.thin_grouping_attempted=true;
    if(!thin_discover(c,&normal,cuts,&nc))return false;
    c->stats.thin_levels_discovered=nc;
    double original=0;for(size_t i=0;i<*count;i++)original+=cells[i]->part.volume_m3;
    Cell *best[64]={0};size_t best_count=0;double best_score=0;
    while(nc&&*count*(nc+1)<=c->config->maximum_parts){
        Cell *candidate[64]={0};size_t n=0;double total=0;bool valid=true;
        for(size_t layer=0;layer<=nc&&valid;layer++)for(size_t parent=0;parent<*count;parent++){
            SourceRegion regions[128];Cell *old=cells[parent];
            for(size_t r=0;r<old->region_count;r++){
                regions[r]=old->regions[r];
                /* Numerical coplanarity ownership only: retain original points,
                 * then probe each region interior to select its material side. */
                BallCollisionVec3 span=subtract(c->source->local_bounds.max_m,c->source->local_bounds.min_m);
                regions[r].plane_contact_tolerance=fmax(1.,sqrt(dot(span,span)))*1e-12;
                if(regions[r].plane_count>4){valid=false;break;}
                if(layer)regions[r].planes[regions[r].plane_count++]=(Plane){ball_collision_geometry_vec3_scale(normal,-1),-cuts[layer-1].offset};
                if(layer<nc)regions[r].planes[regions[r].plane_count++]=(Plane){normal,cuts[layer].offset};
            }
            if(!valid)break;
            Context trial=*c;trial.regularized_contacts=true;candidate[n]=build_regions(&trial,regions,old->region_count);c->stats=trial.stats;c->failure=trial.failure;
            if(!candidate[n]||c->failure){c->stats.thin_hull_refusals++;valid=false;break;}
            total+=candidate[n]->part.volume_m3;
            if(candidate[n]->part.volume_m3<minimum){c->stats.thin_small_refusals++;valid=false;}
            if(candidate[n]->patch_error>c->config->maximum_patch_distance_m){c->stats.thin_patch_refusals++;valid=false;}
            n++;
        }
        if(valid)valid=fabs(total-source_volume)+source_volume*1e-10<fabs(original-source_volume);
        if(valid){
            if(!spend(c,(uint64_t)n*c->source->triangle_count))valid=false;
            else for(size_t t=0;t<c->source->triangle_count;t++){
                bool covered=false;for(size_t k=0;k<n;k++)covered |= candidate[k]->covered[t];if(!covered){
#ifdef BALL_THIN_DEBUG
                    CoreMeshAssetRuntimeTriangle f=c->source->triangles[t];fprintf(stderr,"thin coverage triangle=%zu normal=%.17g,%.17g,%.17g cut=%.17g distances=%.17g,%.17g,%.17g\n",t,normal.x,normal.y,normal.z,cuts[0].offset,dot(normal,vertex(c,f.a))-cuts[0].offset,dot(normal,vertex(c,f.b))-cuts[0].offset,dot(normal,vertex(c,f.c))-cuts[0].offset);
#endif
                    c->stats.thin_coverage_refusals++;valid=false;break;}
            }
        }
#ifdef BALL_THIN_DEBUG
        fprintf(stderr,"thin seed cuts=%zu parts=%zu valid=%d hull=%zu small=%zu patch=%zu coverage=%zu work=%llu\n",nc,n,valid,c->stats.thin_hull_refusals,c->stats.thin_small_refusals,c->stats.thin_patch_refusals,c->stats.thin_coverage_refusals,(unsigned long long)c->stats.work);
#endif
        /* Prefer retained material accuracy per additional child, so a weak
         * second layer does not consume capacity needed by a curved outline. */
        double score=valid?(fabs(original-source_volume)-fabs(total-source_volume))/(n-*count):0;
        if(valid&&score>best_score){for(size_t i=0;i<best_count;i++)cell_free(best[i]);for(size_t i=0;i<n;i++){best[i]=candidate[i];candidate[i]=NULL;}best_count=n;best_score=score;}

        for(size_t i=0;i<64;i++)cell_free(candidate[i]);
        if(c->failure==BALL_SOURCE_PARTITION_3D_WORK){c->failure=BALL_SOURCE_PARTITION_3D_NONE;break;}
        if(c->failure==BALL_SOURCE_PARTITION_3D_CAPACITY)c->failure=BALL_SOURCE_PARTITION_3D_NONE;
        if(c->failure){for(size_t i=0;i<best_count;i++)cell_free(best[i]);return false;}
        size_t remove=0;for(size_t i=1;i<nc;i++)if(cuts[i].area<cuts[remove].area)remove=i;
        for(size_t i=remove+1;i<nc;i++)cuts[i-1]=cuts[i];nc--;
    }
    if(best_count){for(size_t i=0;i<*count;i++)cell_free(cells[i]);for(size_t i=0;i<best_count;i++)cells[i]=best[i];*count=best_count;c->stats.thin_seed_parts=best_count;c->stats.thin_grouping_accepted=true;}
    return true;
}
static bool thin_seed(Context *c,Cell **cells,size_t *count,double source_volume,double minimum) {
    uint64_t available=c->config->maximum_work-c->stats.work;if(available<10000000)return true;
    BallCollisionSourcePartitionConfig3D config=*c->config;config.maximum_work=c->stats.work+(available<50000000?available:50000000);
    Context trial=*c;trial.config=&config;bool ok=thin_seed_search(&trial,cells,count,source_volume,minimum);c->stats=trial.stats;
    if(trial.failure==BALL_SOURCE_PARTITION_3D_WORK||trial.failure==BALL_SOURCE_PARTITION_3D_CAPACITY)return true;
    c->failure=trial.failure;return ok;
}
