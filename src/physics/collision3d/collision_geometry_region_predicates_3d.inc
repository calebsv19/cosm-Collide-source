/* FMA residuals compare products exactly when their tails cannot underflow.
 * This recognizes scaled parallel normals (e.g. y and nextafter(1,0)*y)
 * without treating a rounded zero determinant as a geometric dependency. */
static bool region_equal_products(double a,double b,double c,double d) {
 double x=a*b,y=c*d;
 if((a!=0&&b!=0&&fabs(x)<0x1p-900)||(c!=0&&d!=0&&fabs(y)<0x1p-900))return false;
 return x==y&&fma(a,b,-x)==fma(c,d,-y);
}
static bool region_parallel(BallCollisionVec3 a,BallCollisionVec3 b) {
 return region_equal_products(a.x,b.y,a.y,b.x)&&region_equal_products(a.y,b.z,a.z,b.y)&&region_equal_products(a.z,b.x,a.x,b.z);
}
