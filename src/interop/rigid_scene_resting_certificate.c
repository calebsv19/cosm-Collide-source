#include "interop/rigid_scene_resting_certificate.h"
#include <math.h>

bool ball_rigid_scene_resting_continuation_certify(double gap,double recession,
    double surface,double remaining) {
    const double coordinate_roundoff_m=1e-12;
    if(!isfinite(gap)||fabs(gap)>coordinate_roundoff_m||!isfinite(recession)||
       !isfinite(surface)||surface<0||!isfinite(remaining)||remaining<0)return false;
    /* Gap(t) >= gap(0) - max(0, surface - recession) * t. Round each
     * operation outward so floating-point evaluation cannot hide closure.
     * This bounds the full interval, not just a sampled endpoint. */
    double closing=fmax(0,nextafter(surface-recession,INFINITY));
    double closure=nextafter(closing*remaining,INFINITY);
    double minimum_gap=nextafter(gap-closure,-INFINITY);
    return isfinite(closure)&&isfinite(minimum_gap)&&minimum_gap>= -coordinate_roundoff_m;
}
