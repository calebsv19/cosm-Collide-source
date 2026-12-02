/* Large clipped faces remain convex and cyclically ordered. For each diagonal,
 * maximize the two triangle areas on its opposite arcs. Rotating calipers make
 * the two maxima monotone: O(n^2), with the same four-contact solver limit.
 * Small legacy patches retain their existing exact selection/tie behavior. */
typedef struct LargePatchPoint {double x,y;} LargePatchPoint;
static double large_patch_triangle(const LargePatchPoint *p,int count,int a,int b,int c){
 LargePatchPoint x=p[a%count],y=p[b%count],z=p[c%count];
 return .5*fabs((y.x-x.x)*(z.y-x.y)-(y.y-x.y)*(z.x-x.x));
}
static int select_large_patch(const BallConvexClipCandidate3D *candidates,int count,
 BallCollisionVec3 normal,int selected[4]){
 if(count<4||count>BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS)return 0;
 BallCollisionVec3 axis=fabs(normal.x)<.8?ball_collision_vec3(1,0,0):ball_collision_vec3(0,1,0);
 BallCollisionVec3 u=ball_collision_geometry_vec3_cross(normal,axis);
 if(!ball_collision_geometry_vec3_normalize(u,&u))return 0;
 BallCollisionVec3 v=ball_collision_geometry_vec3_cross(normal,u),origin=candidates[0].point_m;
 LargePatchPoint points[BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS];
 for(int i=0;i<count;i++){
  BallCollisionVec3 delta=ball_collision_geometry_vec3_sub(candidates[i].point_m,origin);
  points[i]=(LargePatchPoint){ball_collision_geometry_vec3_dot(delta,u),ball_collision_geometry_vec3_dot(delta,v)};
  if(!isfinite(points[i].x)||!isfinite(points[i].y))return 0;
 }
 double best=-1,best_depth=-1;
 for(int a=0;a<count;a++){
  int b=a+1,d=a+3;
  for(int c=a+2;c<a+count-1;c++){
   while(b+1<c&&large_patch_triangle(points,count,a,b+1,c)>=large_patch_triangle(points,count,a,b,c))b++;
   if(d<=c)d=c+1;
   while(d+1<a+count&&large_patch_triangle(points,count,a,c,d+1)>=large_patch_triangle(points,count,a,c,d))d++;
   double area=large_patch_triangle(points,count,a,b,c)+large_patch_triangle(points,count,a,c,d);
   double depth=candidates[a].penetration_depth_m+candidates[b%count].penetration_depth_m+
                candidates[c%count].penetration_depth_m+candidates[d%count].penetration_depth_m;
   double tolerance=64*DBL_EPSILON*(1+fabs(area));
   if(area>best+tolerance||(fabs(area-best)<=tolerance&&depth>best_depth)){
    best=area;best_depth=depth;selected[0]=a;selected[1]=b%count;selected[2]=c%count;selected[3]=d%count;
   }
  }
 }
 return best>=0?4:0;
}
