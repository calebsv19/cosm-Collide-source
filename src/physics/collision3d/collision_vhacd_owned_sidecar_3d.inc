/* v4 exists only for sourceowned1; legacy v2/v3 bytes remain unchanged. */
static bool write_owned_quality(FILE *file,const BallCollisionVhacdAsset3D *a) {
 const BallOwnedQuality3D *q=&a->quality;
 if(fprintf(file,"owned_quality %a %a %llu %llu %llu %a %a %zu %zu %llu %zu %a\n",q->tolerance_m,q->maximum_overlap_ratio,(unsigned long long)q->geometry_hash,(unsigned long long)q->source_hash,(unsigned long long)q->settings_hash,q->overlap.pairwise_volume_upper_m3,q->overlap.numeric_margin_m,q->overlap.tested_pairs,q->overlap.positive_aabb_pairs,(unsigned long long)q->overlap.work,a->provenance.proximity_multiply_assigned_triangle_count,a->provenance.maximum_centroid_distance_m)<=0)return false;
 for(size_t i=0;i<4;i++){const BallGeometryCertificate3D *d=&q->direction[i];if(fprintf(file,"direction %d %zu %zu %a %a %a %a %a %llu\n",d->status,d->cells,d->source_triangles,d->certified_upper_m,d->witness_lower_m,d->witness_m.x,d->witness_m.y,d->witness_m.z,(unsigned long long)q->work[i])<=0)return false;}
 return true;
}
static bool read_owned_quality(FILE *file,BallCollisionVhacdAsset3D *a) {
 BallOwnedQuality3D *q=&a->quality;char token[32];unsigned long long geometry,source,settings,work;
 if(fscanf(file," %31s %la %la %llu %llu %llu %la %la %zu %zu %llu %zu %la",token,&q->tolerance_m,&q->maximum_overlap_ratio,&geometry,&source,&settings,&q->overlap.pairwise_volume_upper_m3,&q->overlap.numeric_margin_m,&q->overlap.tested_pairs,&q->overlap.positive_aabb_pairs,&work,&a->provenance.proximity_multiply_assigned_triangle_count,&a->provenance.maximum_centroid_distance_m)!=13||strcmp(token,"owned_quality"))return false;
 q->geometry_hash=geometry;q->source_hash=source;q->settings_hash=settings;q->overlap.work=work;
 for(size_t i=0;i<4;i++){BallGeometryCertificate3D *d=&q->direction[i];int status;
  if(fscanf(file," %31s %d %zu %zu %la %la %la %la %la %llu",token,&status,&d->cells,&d->source_triangles,&d->certified_upper_m,&d->witness_lower_m,&d->witness_m.x,&d->witness_m.y,&d->witness_m.z,&work)!=10||strcmp(token,"direction")||status<0||status>2||!isfinite(d->witness_m.x)||!isfinite(d->witness_m.y)||!isfinite(d->witness_m.z))return false;
  d->status=(BallGeometryCertificateStatus3D)status;q->work[i]=work;
 }q->measured=true;return true;
}
