/* Exact source-region unions for optional joint repartition. Never use old
 * proxy vertices as source geometry. Every replacement retains passing volume,
 * source patch, minimum-child and centroid coverage checks. Sampling is only a
 * search guide; complete external oracle qualification remains mandatory. */
static Cell *joint_piece(Context *c, const Cell *a, const Cell *b, size_t axis,
                         double lower, double upper) {
  SourceRegion regions[128];
  size_t count = 0;
  for (size_t i = 0; i < a->region_count + b->region_count; i++) {
    const Cell *p = i < a->region_count ? a : b;
    size_t j = i < a->region_count ? i : i - a->region_count;
    SourceRegion region = p->regions[j];
    set_coordinate(&region.low, axis,
                   fmax(coordinate(region.low, axis), lower));
    set_coordinate(&region.high, axis,
                   fmin(coordinate(region.high, axis), upper));
    bool empty = false;
    for (size_t k = 0; k < 3; k++)
      empty |= coordinate(region.high, k) - coordinate(region.low, k) <= 1e-12;
    if (empty)
      continue;
    if (count == 128)
      return NULL;
    regions[count++] = region;
  }
  return build_regions(c, regions, count);
}

/* Intersect an exact two-parent source-region union with a complementary box.
 * In contrast to slab-only candidates, these boxes may use different axes. */
static Cell *joint_box_group(Context *c, const Cell *const *parents, size_t parent_count,
                             BallCollisionVec3 low, BallCollisionVec3 high) {
  SourceRegion regions[128];size_t count=0;
  for(size_t pi=0;pi<parent_count;pi++) {
    const Cell *parent=parents[pi];
    for(size_t j=0;j<parent->region_count;j++) {
      SourceRegion region=parent->regions[j];bool empty=false;
      for(size_t k=0;k<3;k++) {
        set_coordinate(&region.low,k,fmax(coordinate(region.low,k),coordinate(low,k)));
        set_coordinate(&region.high,k,fmin(coordinate(region.high,k),coordinate(high,k)));
        empty |= coordinate(region.high,k)-coordinate(region.low,k)<=1e-12;
      }
      if(empty)continue;
      if(count==128)return NULL;
      regions[count++]=region;
    }
  }
  Context construction=*c;construction.regularized_contacts=true;
  Cell *result=build_regions(&construction,regions,count);
  c->stats=construction.stats;c->failure=construction.failure;
  return result;
}
static Cell *joint_box(Context *c,const Cell *a,const Cell *b,
                       BallCollisionVec3 low,BallCollisionVec3 high) {
  const Cell *parents[2]={a,b};return joint_box_group(c,parents,2,low,high);
}
/* Three boxes tile all space: a root half-space and two complementary boxes
 * in the other half. The child with index 0 stays whole; 1/2 split its sibling.
 * No fitted proxy hull participates in the source-region reconstruction. */
static void joint_tree_boxes(size_t axis, double cut, size_t second,
                              double second_cut, bool split_low,
                              BallCollisionVec3 low[3],BallCollisionVec3 high[3]) {
  for(size_t i=0;i<3;i++) {
    low[i]=(BallCollisionVec3){-INFINITY,-INFINITY,-INFINITY};
    high[i]=(BallCollisionVec3){INFINITY,INFINITY,INFINITY};
  }
  if(split_low) {
    set_coordinate(&low[0],axis,cut);
    set_coordinate(&high[1],axis,cut);set_coordinate(&high[2],axis,cut);
  } else {
    set_coordinate(&high[0],axis,cut);
    set_coordinate(&low[1],axis,cut);set_coordinate(&low[2],axis,cut);
  }
  set_coordinate(&high[1],second,second_cut);
  set_coordinate(&low[2],second,second_cut);
}
static bool joint_broaden_search(Context *c,Cell **cells,size_t *count,
                           double source_volume,double minimum,
                           BallSourceGeometryOracle3D *oracle,
                           unsigned char *members,size_t *trials,size_t *commits) {
  size_t attempted=0;
  for(size_t round=0;round<4;round++) {
    if(c->config->maximum_work-c->stats.work<3000000) break;
    size_t ambiguity=boundary_counts(c,cells,*count,members);
    if(c->failure) return false;
    double volume=0;
    for(size_t i=0;i<*count;i++) volume+=cells[i]->part.volume_m3;
    size_t pa[6]={0},pb[6]={0};double ranks[6]={0};
    for(size_t a=0;a<*count;a++) for(size_t b=a+1;b<*count;b++) {
      if(cells[a]->region_count+cells[b]->region_count>128) continue;
      if(!spend(c,c->source->triangle_count)) return false;
      size_t common=0;
      for(size_t k=0;k<c->source->triangle_count;k++)
        common+=cells[a]->band[k] && cells[b]->band[k];
      if(!common) continue;
      double rank=common+200000*fmax(0.,fmax(cells[a]->intrusion,cells[b]->intrusion)-.0015);
      for(size_t k=0;k<6;k++) if(rank>ranks[k]) {
        for(size_t j=5;j>k;j--){pa[j]=pa[j-1];pb[j]=pb[j-1];ranks[j]=ranks[j-1];}
        pa[k]=a;pb[k]=b;ranks[k]=rank;break;
      }
    }
    Cell *best[3]={0};size_t ia=0,ib=0,ic=SIZE_MAX;double best_gain=0;
    bool exhausted=false;
    for(size_t pi=0;pi<6 && ranks[pi] && !exhausted;pi++) {
      Cell *a=cells[pa[pi]],*b=cells[pb[pi]];
      size_t third=SIZE_MAX,shared=0;
      for(size_t i=0;i<*count;i++) {
        if(i==pa[pi] || i==pb[pi] || a->region_count+b->region_count+cells[i]->region_count>128)continue;
        if(!spend(c,c->source->triangle_count)) {
          for(size_t k=0;k<3;k++)cell_free(best[k]);return false;
        }
        size_t common=0;
        for(size_t k=0;k<c->source->triangle_count;k++)common+=cells[i]->band[k] && (a->band[k] || b->band[k]);
        if(common>shared){shared=common;third=i;}
      }
      Cell *worst=a->intrusion>b->intrusion?a:b;
      /* Closest-source and intrusion coordinates follow the geometry, never
       * asset names, input triangle order or a known glider-specific plane. */
      for(size_t axis=0;axis<3 && !exhausted;axis++)
        for(size_t candidate=0;candidate<24 && !exhausted;candidate++) {
          size_t kind=candidate/2;Cell *extra=(candidate%2 && third!=SIZE_MAX)?cells[third]:NULL;
          if(candidate%2 && !extra)continue;
          if(!extra && *count==c->config->maximum_parts)continue;
          if(attempted==96 || c->config->maximum_work-c->stats.work<3000000) {
            exhausted=true;break;
          }
          attempted++;(*trials)++;
          Cell *guide=extra && extra->intrusion>worst->intrusion?extra:worst;
          double root_low=fmin(coordinate(a->part.local_aabb.min_m,axis),coordinate(b->part.local_aabb.min_m,axis));
          double root_high=fmax(coordinate(a->part.local_aabb.max_m,axis),coordinate(b->part.local_aabb.max_m,axis));
          if(extra){root_low=fmin(root_low,coordinate(extra->part.local_aabb.min_m,axis));root_high=fmax(root_high,coordinate(extra->part.local_aabb.max_m,axis));}
          size_t second=(axis+1+kind%2)%3;
          bool split_low=(kind/2)%2!=0;
          double cut=kind<4?coordinate(guide->nearest,axis):kind<8?(coordinate(guide->witness,axis)+coordinate(guide->nearest,axis))/2:(root_low+root_high)/2;
          double second_cut=coordinate(guide->nearest,second);
          if(guide->intrusion<=1e-10) second_cut=
             (fmin(coordinate(a->part.local_aabb.min_m,second),coordinate(b->part.local_aabb.min_m,second))+
              fmax(coordinate(a->part.local_aabb.max_m,second),coordinate(b->part.local_aabb.max_m,second)))/2;
          BallCollisionVec3 low[3],high[3];
          joint_tree_boxes(axis,cut,second,second_cut,split_low,low,high);
          Cell *proposal[3]={0};double replacement=0,intrusion=0;bool valid=true;
          for(size_t k=0;k<3;k++) {
            const Cell *parents[3]={a,b,extra};
            proposal[k]=extra?joint_box_group(c,parents,3,low[k],high[k]):joint_box(c,a,b,low[k],high[k]);
            if(!proposal[k] || c->failure || proposal[k]->part.volume_m3<minimum ||
               proposal[k]->patch_error>c->config->maximum_patch_distance_m){valid=false;break;}
            replacement+=proposal[k]->part.volume_m3;
          }
          if(valid && fabs(volume-a->part.volume_m3-b->part.volume_m3-(extra?extra->part.volume_m3:0)+replacement-source_volume)/source_volume>
             c->config->target_relative_volume_error) valid=false;
          if(valid) for(size_t k=0;k<3;k++) {
            if(!boundary_quality(c,proposal[k],oracle)){valid=false;break;}
            intrusion=fmax(intrusion,proposal[k]->intrusion);
          }
          size_t next=0;
          if(valid) {
            if(!spend(c,c->source->triangle_count)) valid=false;
            else for(size_t k=0;k<c->source->triangle_count;k++) {
              int n=members[k]-a->band[k]-b->band[k]-(extra?extra->band[k]:0);
              for(size_t j=0;j<3;j++) n+=proposal[j]->band[k];
              if(!n){valid=false;break;}
              next+=n>1;
            }
          }
          /* Optional exploration is transactional. Exhaustion discards only
           * this unfinished proposal; already passing cells stay intact.
           * Allocation/predicate failures retain the owning atomic refusal. */
          if(c->failure) {
            for(size_t k=0;k<3;k++)cell_free(proposal[k]);
            if(c->failure==BALL_SOURCE_PARTITION_3D_WORK){c->failure=BALL_SOURCE_PARTITION_3D_NONE;exhausted=true;break;}
            for(size_t k=0;k<3;k++)cell_free(best[k]);
            return false;
          }
          double old=fmax(fmax(a->intrusion,b->intrusion),extra?extra->intrusion:0);
          double gain=fmax(0.,old-.0015)-fmax(0.,intrusion-.0015)+
                      .004*((double)ambiguity-(double)next)/c->source->triangle_count;
          if(valid && next<=ambiguity && intrusion<=fmax(.0015,old)+1e-9 && gain>best_gain+1e-9) {
            for(size_t k=0;k<3;k++){cell_free(best[k]);best[k]=proposal[k];}
            best_gain=gain;ia=pa[pi];ib=pb[pi];ic=extra?third:SIZE_MAX;
          } else for(size_t k=0;k<3;k++)cell_free(proposal[k]);
        }
    }
    if(!best[0])break;
    cell_free(cells[ia]);cell_free(cells[ib]);
    cells[ia]=best[0];cells[ib]=best[1];
    if(ic==SIZE_MAX)cells[(*count)++]=best[2];
    else {cell_free(cells[ic]);cells[ic]=best[2];}
    (*commits)++;
    if(exhausted)break;
  }
  return true;
}
/* Reserve the final provenance recount before spending the optional search
 * budget. The global cap and final result validation remain unchanged. */
static bool joint_broaden(Context *c,Cell **cells,size_t *count,
                           double source_volume,double minimum,
                           BallSourceGeometryOracle3D *oracle,
                           unsigned char *members,size_t *trials,size_t *commits) {
  uint64_t reserve=(*count+5)*c->source->triangle_count;
  if(c->config->maximum_work-c->stats.work<=reserve) return true;
  BallCollisionSourcePartitionConfig3D config=*c->config;
  config.maximum_work-=reserve;
  Context search=*c;search.config=&config;
  bool ok=joint_broaden_search(&search,cells,count,source_volume,minimum,oracle,members,trials,commits);
  c->stats=search.stats;
  if(search.failure==BALL_SOURCE_PARTITION_3D_WORK) return true;
  c->failure=search.failure;
  return ok;
}
static bool joint_refine(Context *c, Cell **cells, size_t *count,
                         double source_volume, double minimum) {
  BallSourceGeometryOracle3D oracle = {0};
  if (!ball_source_geometry_oracle_3d_build(c->source, 1e-10, &oracle))
    return false;
  unsigned char *members = calloc(c->source->triangle_count, 1);
  if (!members) {
    c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
    ball_source_geometry_oracle_3d_free(&oracle);
    return false;
  }
  size_t trials = 0, commits = 0;
  bool ok = false;
  c->stats.joint_refinement_attempted = true;
  for (size_t i = 0; i < *count; i++)
    if (!boundary_quality(c, cells[i], &oracle))
      goto done;
  for (size_t round = 0; round < 4; round++) {
    if (c->config->maximum_work - c->stats.work < 30000000)
      break;
    size_t ambiguity = boundary_counts(c, cells, *count, members);
    if (c->failure)
      goto done;
    double volume = 0;
    for (size_t i = 0; i < *count; i++)
      volume += cells[i]->part.volume_m3;
    size_t pa[4] = {0}, pb[4] = {0};
    double ranks[4] = {0};
    for (size_t a = 0; a < *count; a++)
      for (size_t b = a + 1; b < *count; b++) {
        if (cells[a]->region_count + cells[b]->region_count > 128)
          continue;
        if (!spend(c, c->source->triangle_count))
          goto done;
        size_t common = 0;
        for (size_t k = 0; k < c->source->triangle_count; k++)
          common += cells[a]->band[k] && cells[b]->band[k];
        if (!common)
          continue;
        double rank = common + 200000 * fmax(0., fmax(cells[a]->intrusion,
                                                      cells[b]->intrusion) -
                                                     .0015);
        for (size_t k = 0; k < 4; k++)
          if (rank > ranks[k]) {
            for (size_t j = 3; j > k; j--) {
              pa[j] = pa[j - 1];
              pb[j] = pb[j - 1];
              ranks[j] = ranks[j - 1];
            }
            pa[k] = a;
            pb[k] = b;
            ranks[k] = rank;
            break;
          }
      }
    Cell *best[3] = {0};
    size_t ia = 0, ib = 0, best_count = 0;
    double best_gain = 0;
    for (size_t pi = 0; pi < 4 && ranks[pi]; pi++) {
      Cell *a = cells[pa[pi]], *b = cells[pb[pi]];
      double extent[3], low[3], high[3];
      for (size_t k = 0; k < 3; k++) {
        low[k] = fmin(coordinate(a->part.local_aabb.min_m, k),
                      coordinate(b->part.local_aabb.min_m, k));
        high[k] = fmax(coordinate(a->part.local_aabb.max_m, k),
                       coordinate(b->part.local_aabb.max_m, k));
        extent[k] = high[k] - low[k];
      }
      size_t axes[3] = {0, 1, 2};
      for (size_t i = 0; i < 3; i++)
        for (size_t j = i + 1; j < 3; j++)
          if (extent[axes[j]] > extent[axes[i]]) {
            size_t q = axes[i];
            axes[i] = axes[j];
            axes[j] = q;
          }
      for (size_t ai = 0; ai < 2; ai++)
        for (size_t kind = 0; kind < 3; kind++) {
          if (trials == 96)
            break;
          trials++;
          size_t axis = axes[ai], nc = kind == 2 ? 3 : 2;
          if (nc == 3 && *count == c->config->maximum_parts)
            continue;
          Cell *worst = a->intrusion > b->intrusion ? a : b;
          double cuts[4] = {-INFINITY, (low[axis] + high[axis]) / 2, INFINITY,
                            INFINITY};
          if (kind == 1)
            cuts[1] = coordinate(worst->witness, axis);
          if (kind == 2) {
            cuts[1] = low[axis] + extent[axis] / 3;
            cuts[2] = low[axis] + 2 * extent[axis] / 3;
          }
          Cell *proposal[3] = {0};
          double replacement = 0, max_intrusion = 0;
          bool valid = true;
          for (size_t k = 0; k < nc; k++) {
            proposal[k] = joint_piece(c, a, b, axis, cuts[k], cuts[k + 1]);
            Cell *p = proposal[k];
            if (c->failure) {
              for (size_t j = 0; j < nc; j++)
                cell_free(proposal[j]);
              goto fail;
            }
            if (!p || p->part.volume_m3 < minimum ||
                p->patch_error > c->config->maximum_patch_distance_m) {
              valid = false;
              break;
            }
            replacement += p->part.volume_m3;
          }
          if (valid && fabs(volume - a->part.volume_m3 - b->part.volume_m3 +
                            replacement - source_volume) /
                               source_volume >
                           c->config->target_relative_volume_error)
            valid = false;
          if (valid)
            for (size_t k = 0; k < nc; k++) {
              if (!boundary_quality(c, proposal[k], &oracle)) {
                valid = false;
                break;
              }
              max_intrusion = fmax(max_intrusion, proposal[k]->intrusion);
            }
          size_t next = 0;
          if (valid) {
            if (!spend(c, c->source->triangle_count))
              valid = false;
            else
              for (size_t k = 0; k < c->source->triangle_count; k++) {
                int n = members[k] - a->band[k] - b->band[k];
                for (size_t j = 0; j < nc; j++)
                  n += proposal[j]->band[k];
                if (!n) {
                  valid = false;
                  break;
                }
                next += n > 1;
              }
          }
          if (c->failure) {
            for (size_t k = 0; k < nc; k++)
              cell_free(proposal[k]);
            goto fail;
          }
          double old_intrusion = fmax(a->intrusion, b->intrusion),
                 gain = fmax(0., old_intrusion - .0015) -
                        fmax(0., max_intrusion - .0015) +
                        .004 * ((double)ambiguity - (double)next) /
                            c->source->triangle_count;
          if (valid && next <= ambiguity &&
              max_intrusion <= fmax(.0015, old_intrusion) + 1e-9 &&
              gain > best_gain + 1e-9) {
            for (size_t k = 0; k < 3; k++)
              cell_free(best[k]);
            for (size_t k = 0; k < 3; k++)
              best[k] = proposal[k];
            ia = pa[pi];
            ib = pb[pi];
            best_count = nc;
            best_gain = gain;
          } else
            for (size_t k = 0; k < nc; k++)
              cell_free(proposal[k]);
        }
    }
    if (!best[0])
      break;

    cell_free(cells[ia]);
    cell_free(cells[ib]);
    cells[ia] = best[0];
    cells[ib] = best[1];
    if (best_count == 3)
      cells[(*count)++] = best[2];
    commits++;
    continue;
  fail:
    for (size_t k = 0; k < 3; k++)
      cell_free(best[k]);
    goto done;
  }
  if (!joint_broaden(c,cells,count,source_volume,minimum,&oracle,members,&trials,&commits))
    goto done;
  c->stats.maximum_sampled_intrusion_m = 0;
  for (size_t i = 0; i < *count; i++)
    c->stats.maximum_sampled_intrusion_m =
        fmax(c->stats.maximum_sampled_intrusion_m, cells[i]->intrusion);
  c->stats.multiply_assigned_source_triangles =
      boundary_counts(c, cells, *count, members);
  if (c->failure)
    goto done;
  c->stats.joint_trials = trials;
  c->stats.joint_repartitions = commits;
  ok = true;
done:
  free(members);
  ball_source_geometry_oracle_3d_free(&oracle);
  return ok;
}
