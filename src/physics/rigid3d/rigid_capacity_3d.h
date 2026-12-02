#ifndef BALL_RIGID_CAPACITY_3D_H
#define BALL_RIGID_CAPACITY_3D_H
/* Bounded native single-convex profile. Pair storage covers every unordered
 * pair, including TTL-retained contacts. Extra compound-manifold clusters may
 * still hit the explicit constraint bound and must refuse without dropping. */
enum {
    BALL_RIGID3D_CAPACITY_BODIES = 32,
    BALL_RIGID3D_CAPACITY_PAIRS =
        BALL_RIGID3D_CAPACITY_BODIES * (BALL_RIGID3D_CAPACITY_BODIES - 1) / 2,
    /* Every single-convex pair fits; extra compound clusters still refuse. */
    BALL_RIGID3D_CAPACITY_CONSTRAINTS = BALL_RIGID3D_CAPACITY_PAIRS
};
#endif
