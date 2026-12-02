#include "physics/rigid2d/rigid_contact_cache_2d.h"

BallRigidContactCacheConfig2D ball_rigid_contact_cache_config_default(void) {
    BallRigidContactCacheConfig2D config = {0};
    config.max_pairs = 32;
    config.max_points_per_pair = 2;
    return config;
}
