enum {GEOMETRY_CLOUD_POINTS=256,GEOMETRY_CLOUD_SLOTS=512};
typedef struct GeometryPointCloud {BallCollisionVec3 points[GEOMETRY_CLOUD_POINTS];size_t slots[GEOMETRY_CLOUD_SLOTS],count;bool full;} GeometryPointCloud;
static bool geometry_cloud_add(GeometryPointCloud *cloud,BallCollisionVec3 p,BallSourceGeometryBudget3D *budget) {
 if(!isfinite(p.x)||!isfinite(p.y)||!isfinite(p.z)){cloud->full=true;return true;}
 if(p.x==0)p.x=0;if(p.y==0)p.y=0;if(p.z==0)p.z=0;
 uint64_t hash=UINT64_C(1469598103934665603),bits;double coordinates[]={p.x,p.y,p.z};
 for(size_t i=0;i<3;i++){memcpy(&bits,&coordinates[i],sizeof(bits));hash^=bits;hash*=UINT64_C(1099511628211);}
 size_t slot=(size_t)hash&(GEOMETRY_CLOUD_SLOTS-1);
 for(size_t probe=0;probe<GEOMETRY_CLOUD_SLOTS;probe++,slot=(slot+1)&(GEOMETRY_CLOUD_SLOTS-1)) {
  if(!union_spend(budget))return false;
  if(!cloud->slots[slot]) {
   if(cloud->count==GEOMETRY_CLOUD_POINTS){cloud->full=true;return true;}
   cloud->points[cloud->count]=p;cloud->slots[slot]=++cloud->count;return true;
  }
  BallCollisionVec3 q=cloud->points[cloud->slots[slot]-1];if(q.x==p.x&&q.y==p.y&&q.z==p.z)return true;
 }
 cloud->full=true;return true;
}
