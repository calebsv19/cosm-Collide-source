#ifndef BALL_BOUNCE_RIGID_CONTACT_CACHE_2D_H
#define BALL_BOUNCE_RIGID_CONTACT_CACHE_2D_H

typedef struct BallRigidContactCacheConfig2D {
    int max_pairs;
    int max_points_per_pair;
} BallRigidContactCacheConfig2D;

BallRigidContactCacheConfig2D ball_rigid_contact_cache_config_default(void);

#endif
