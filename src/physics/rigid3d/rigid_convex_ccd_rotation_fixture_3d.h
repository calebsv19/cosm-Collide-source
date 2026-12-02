#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_FIXTURE_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_FIXTURE_3D_H

#include "physics/collision3d/collision_convex_motion_3d.h"

enum {
    BALL_RIGID3D_ROTATION_FIXTURE_COUNT = 14
};

typedef enum BallRigid3DRotationFixtureFlags {
    BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS = 1 << 0,
    BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE = 1 << 1,
    BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION = 1 << 2,
    BALL_RIGID3D_ROTATION_FIXTURE_DYNAMIC_PAIR = 1 << 3,
    BALL_RIGID3D_ROTATION_FIXTURE_NEAR_MISS = 1 << 4,
    BALL_RIGID3D_ROTATION_FIXTURE_GRAZING = 1 << 5
} BallRigid3DRotationFixtureFlags;

typedef struct BallRigid3DRotationFixture3D {
    unsigned int seed;
    unsigned int flags;
    BallCollisionConvexMotion3D a;
    BallCollisionConvexMotion3D b;
} BallRigid3DRotationFixture3D;

typedef struct BallRigid3DRotationFixtureCorpus3D {
    BallCollisionConvexHull3D wedge;
    BallCollisionConvexHull3D beveled;
    BallRigid3DRotationFixture3D fixtures[BALL_RIGID3D_ROTATION_FIXTURE_COUNT];
} BallRigid3DRotationFixtureCorpus3D;

bool ball_rigid3d_rotation_fixture_corpus_init(
    BallRigid3DRotationFixtureCorpus3D* out_corpus);
BallCollisionConvexMotion3D ball_rigid3d_rotation_fixture_motion_translate(
    BallCollisionConvexMotion3D motion,
    BallCollisionVec3 offset);
bool ball_rigid3d_rotation_fixture_shape_center_of_mass(
    const BallGjkShape3D* shape,
    BallCollisionVec3* out_center_of_mass_m);
bool ball_rigid3d_rotation_fixture_angular_velocity(
    BallCollisionQuat3D start,
    BallCollisionQuat3D end,
    double dt_s,
    BallCollisionVec3* out_angular_velocity_radps);

#endif
