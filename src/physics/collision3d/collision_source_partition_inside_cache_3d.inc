/* Exact per-invocation memoization of the same solid-angle construction query.
 * No quantization or geometric predicate changes; failures are never cached. */
static bool inside_source(Context *c,BallCollisionVec3 point) {
    if(!c->inside_cache)return inside_source_compute(c,point);
    uint64_t h=UINT64_C(1469598103934665603);
    for(size_t k=0;k<3;k++){
        double value=coordinate(point,k);if(value==0)value=0;uint64_t bits;memcpy(&bits,&value,sizeof(bits));h^=bits;h*=UINT64_C(1099511628211);
    }
    InsideSlot *empty=NULL;
    for(size_t probe=0;probe<64;probe++){
        if(!spend(c,1))return false;
        InsideSlot *slot=&c->inside_cache->slots[(h+probe)&8191];
        if(!slot->occupied){empty=slot;break;}
        if(slot->point.x==point.x&&slot->point.y==point.y&&slot->point.z==point.z){c->stats.inside_cache_hits++;return slot->inside;}
    }
    bool result=inside_source_compute(c,point);
    if(!c->failure&&empty&&c->inside_cache->used<4096){*empty=(InsideSlot){.point=point,.occupied=true,.inside=result};c->inside_cache->used++;}
    return result;
}
