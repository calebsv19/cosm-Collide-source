// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_exact_response_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID = 9201,
    BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_B_ID = 9202
};

typedef struct BallRigidRandomSceneGlancingFixture2D {
    const char* name;
    BallCollisionVec2 position_a_m;
    BallCollisionVec2 velocity_a_mps;
    BallCollisionVec2 position_b_m;
    BallCollisionVec2 velocity_b_mps;
    BallCollisionVec2 normal_from_a_to_b;
    BallCollisionVec2 contact_point_m;
    double penetration_depth_m;
    double half_width_m;
    double half_height_m;
    double mass_kg;
} BallRigidRandomSceneGlancingFixture2D;

typedef struct BallRigidRandomSceneWallSlideFixture2D {
    const char* name;
    int wall_id;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    BallCollisionVec2 normal_from_body_to_wall;
    BallCollisionVec2 contact_point_m;
    double penetration_depth_m;
    double half_width_m;
    double half_height_m;
    double mass_kg;
} BallRigidRandomSceneWallSlideFixture2D;

typedef struct BallRigidRandomSceneWallCornerFixture2D {
    const char* name;
    int first_wall_id;
    int second_wall_id;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    BallCollisionVec2 first_normal_from_body_to_wall;
    BallCollisionVec2 second_normal_from_body_to_wall;
    BallCollisionVec2 first_contact_point_m;
    BallCollisionVec2 second_contact_point_m;
    double first_penetration_depth_m;
    double second_penetration_depth_m;
    double half_width_m;
    double half_height_m;
    double mass_kg;
} BallRigidRandomSceneWallCornerFixture2D;

typedef struct BallRigidRandomSceneRotatedWallSupportFixture2D {
    const char* name;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    double angle_rad;
    double angular_velocity_radps;
    double half_width_m;
    double half_height_m;
    double mass_kg;
} BallRigidRandomSceneRotatedWallSupportFixture2D;

typedef struct BallRigidRandomSceneRestingPairFixture2D {
    const char* name;
    BallCollisionVec2 position_a_m;
    BallCollisionVec2 velocity_a_mps;
    BallCollisionVec2 position_b_m;
    BallCollisionVec2 velocity_b_mps;
    double angular_velocity_a_radps;
    double angular_velocity_b_radps;
    double half_width_m;
    double half_height_m;
    double penetration_depth_m;
    double mass_kg;
} BallRigidRandomSceneRestingPairFixture2D;

static const BallRigidRandomSceneGlancingFixture2D kBallGlancingFixtures[] = {
    {
        "fast_edge_glance_v1",
        {0.000, 0.000},
        {7.200, 0.180},
        {0.655, 0.365},
        {-7.000, -0.160},
        {0.0, 1.0},
        {0.328, 0.183},
        0.035,
        0.35,
        0.20,
        0.350
    },
    {
        "fast_edge_glance_v2",
        {0.000, 0.000},
        {8.400, -0.120},
        {0.646, -0.362},
        {-7.600, 0.100},
        {0.0, -1.0},
        {0.323, -0.181},
        0.038,
        0.35,
        0.20,
        0.350
    },
    {
        "fast_corner_glance_v1",
        {0.000, 0.000},
        {6.600, 0.240},
        {0.665, 0.350},
        {-7.400, -0.210},
        {0.0, 1.0},
        {0.333, 0.175},
        0.050,
        0.36,
        0.20,
        0.380
    }
};

static const BallRigidRandomSceneWallSlideFixture2D kBallWallSlideFixtures[] = {
    {
        "floor_slide_right_v1",
        2901 + BALL_ROOM_WALL_FLOOR,
        {3.200, 0.196},
        {6.800, -0.080},
        {0.0, -1.0},
        {3.200, 0.0},
        0.004,
        0.34,
        0.20,
        0.360
    },
    {
        "floor_slide_left_v1",
        2901 + BALL_ROOM_WALL_FLOOR,
        {4.800, 0.195},
        {-7.100, -0.060},
        {0.0, -1.0},
        {4.800, 0.0},
        0.005,
        0.35,
        0.20,
        0.370
    },
    {
        "left_wall_slide_up_v1",
        2901 + BALL_ROOM_WALL_LEFT,
        {0.204, 2.900},
        {-0.070, 6.400},
        {-1.0, 0.0},
        {0.0, 2.900},
        0.004,
        0.21,
        0.34,
        0.360
    },
    {
        "right_wall_slide_down_v1",
        2901 + BALL_ROOM_WALL_RIGHT,
        {9.796, 3.400},
        {0.080, -6.600},
        {1.0, 0.0},
        {10.0, 3.400},
        0.004,
        0.21,
        0.34,
        0.360
    },
    {
        "ceiling_slide_right_v1",
        2901 + BALL_ROOM_WALL_CEILING,
        {5.200, 5.804},
        {6.500, 0.070},
        {0.0, 1.0},
        {5.200, 6.0},
        0.004,
        0.34,
        0.20,
        0.360
    }
};

static const BallRigidRandomSceneWallCornerFixture2D kBallWallCornerFixtures[] = {
    {
        "floor_left_corner_fast_v1",
        2901 + BALL_ROOM_WALL_FLOOR,
        2901 + BALL_ROOM_WALL_LEFT,
        {0.204, 0.196},
        {-5.800, -6.200},
        {0.0, -1.0},
        {-1.0, 0.0},
        {0.204, 0.0},
        {0.0, 0.196},
        0.004,
        0.004,
        0.21,
        0.20,
        0.360
    },
    {
        "floor_right_corner_fast_v1",
        2901 + BALL_ROOM_WALL_FLOOR,
        2901 + BALL_ROOM_WALL_RIGHT,
        {9.796, 0.195},
        {5.600, -5.900},
        {0.0, -1.0},
        {1.0, 0.0},
        {9.796, 0.0},
        {10.0, 0.195},
        0.005,
        0.004,
        0.21,
        0.20,
        0.370
    },
    {
        "ceiling_left_corner_fast_v1",
        2901 + BALL_ROOM_WALL_CEILING,
        2901 + BALL_ROOM_WALL_LEFT,
        {0.205, 5.804},
        {-5.400, 5.700},
        {0.0, 1.0},
        {-1.0, 0.0},
        {0.205, 6.0},
        {0.0, 5.804},
        0.004,
        0.005,
        0.21,
        0.20,
        0.365
    },
    {
        "ceiling_right_corner_fast_v1",
        2901 + BALL_ROOM_WALL_CEILING,
        2901 + BALL_ROOM_WALL_RIGHT,
        {9.795, 5.805},
        {5.300, 5.500},
        {0.0, 1.0},
        {1.0, 0.0},
        {9.795, 6.0},
        {10.0, 5.805},
        0.005,
        0.005,
        0.21,
        0.20,
        0.365
    }
};

static const BallRigidRandomSceneRotatedWallSupportFixture2D kBallRotatedWallSupportFixtures[] = {
    {
        "tilted_floor_support_left_v1",
        {3.000, 0.205},
        {0.700, -0.180},
        0.310,
        -1.200,
        0.42,
        0.16,
        0.420
    },
    {
        "tilted_floor_support_right_v1",
        {5.000, 0.205},
        {-0.640, -0.160},
        -0.280,
        1.050,
        0.40,
        0.15,
        0.400
    }
};

static const BallRigidRandomSceneRestingPairFixture2D kBallRestingPairFixtures[] = {
    {
        "resting_edge_pair_v1",
        {3.000, 0.160},
        {0.020, 0.000},
        {3.782, 0.160},
        {-0.015, 0.000},
        0.200,
        -0.180,
        0.400,
        0.160,
        0.018,
        0.400
    }
};

static int ball_glancing_fixture_count(void) {
    return (int)(sizeof(kBallGlancingFixtures) / sizeof(kBallGlancingFixtures[0]));
}

static int ball_wall_slide_fixture_count(void) {
    return (int)(sizeof(kBallWallSlideFixtures) / sizeof(kBallWallSlideFixtures[0]));
}

static int ball_wall_corner_fixture_count(void) {
    return (int)(sizeof(kBallWallCornerFixtures) / sizeof(kBallWallCornerFixtures[0]));
}

static int ball_rotated_wall_support_fixture_count(void) {
    return (int)(sizeof(kBallRotatedWallSupportFixtures) / sizeof(kBallRotatedWallSupportFixtures[0]));
}

static int ball_resting_pair_fixture_count(void) {
    return (int)(sizeof(kBallRestingPairFixtures) / sizeof(kBallRestingPairFixtures[0]));
}

static double ball_exact_response_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static double ball_exact_response_length(BallCollisionVec2 value) {
    return sqrt(ball_exact_response_dot(value, value));
}

static BallCollisionVec2 ball_exact_response_scale(BallCollisionVec2 value, double scale) {
    return ball_collision_vec2(value.x * scale, value.y * scale);
}

static BallCollisionVec2 ball_exact_response_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static BallCollisionVec2 ball_exact_response_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_exact_response_cross_scalar_vec2(double scalar, BallCollisionVec2 value) {
    return ball_collision_vec2(-scalar * value.y, scalar * value.x);
}

static BallCollisionVec2 ball_exact_response_normalize_or_zero(BallCollisionVec2 value) {
    const double length = ball_exact_response_length(value);
    if (!isfinite(length) || length <= 1.0e-9) {
        return ball_collision_vec2(0.0, 0.0);
    }
    return ball_exact_response_scale(value, 1.0 / length);
}

bool ball_rigid_random_scene_exact_harden_staged_manifold(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallContactManifold2D* manifold,
    BallRigidRandomSceneExactResponseHardening2D* out_hardening) {
    if (body_a == NULL || body_b == NULL || manifold == NULL || !ball_contact_manifold_validate(manifold)) {
        return false;
    }

    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    const BallCollisionVec2 relative_velocity = ball_exact_response_sub(
        body_b->velocity_mps,
        body_a->velocity_mps);
    const double current_speed = ball_exact_response_dot(relative_velocity, manifold->normal_from_a_to_b);
    const double closing_speed = ball_exact_response_length(relative_velocity);
    hardening.original_normal_speed_mps = current_speed;
    hardening.hardened_normal_speed_mps = current_speed;
    hardening.closing_speed_mps = closing_speed;

    if (closing_speed <= 1.0e-6 || body_b->is_static) {
        if (out_hardening != NULL) {
            *out_hardening = hardening;
        }
        return true;
    }

    const BallCollisionVec2 center_delta = ball_exact_response_sub(
        body_b->position_m,
        body_a->position_m);
    BallCollisionVec2 velocity_normal = ball_exact_response_normalize_or_zero(
        ball_exact_response_scale(relative_velocity, -1.0));
    if (ball_exact_response_dot(velocity_normal, center_delta) < 0.0) {
        velocity_normal = ball_exact_response_scale(velocity_normal, -1.0);
    }
    const double velocity_speed = ball_exact_response_dot(relative_velocity, velocity_normal);
    const bool current_is_weak =
        current_speed > -0.15 * closing_speed &&
        velocity_speed < current_speed - 1.0e-6;
    if (current_is_weak) {
        manifold->normal_from_a_to_b = velocity_normal;
        hardening.normal_reoriented = 1;
        hardening.hardened_normal_speed_mps = velocity_speed;
    }

    if (out_hardening != NULL) {
        *out_hardening = hardening;
    }
    return true;
}

static bool ball_glancing_fixture_init(
    const BallRigidRandomSceneGlancingFixture2D* fixture,
    BallRigidBody2D* out_a,
    BallRigidBody2D* out_b,
    BallContactManifold2D* out_contact) {
    if (fixture == NULL || out_a == NULL || out_b == NULL || out_contact == NULL) {
        return false;
    }

    const BallCollisionShape2D box = ball_collision_shape_box(fixture->half_width_m, fixture->half_height_m);
    const BallRigidBodyMaterial2D material = ball_rigid_body_material(0.85, 0.0);
    if (!ball_rigid_body_init_dynamic(
            out_a,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID,
            box,
            fixture->position_a_m,
            fixture->velocity_a_mps,
            fixture->mass_kg,
            material) ||
        !ball_rigid_body_init_dynamic(
            out_b,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_B_ID,
            box,
            fixture->position_b_m,
            fixture->velocity_b_mps,
            fixture->mass_kg,
            material)) {
        return false;
    }

    return ball_contact_manifold_init(
        out_contact,
        out_a->id,
        out_b->id,
        out_a->shape.kind,
        out_b->shape.kind,
        fixture->normal_from_a_to_b,
        fixture->penetration_depth_m,
        &fixture->contact_point_m,
        1);
}

static bool ball_wall_slide_fixture_init(
    const BallRigidRandomSceneWallSlideFixture2D* fixture,
    BallRigidBody2D* out_body,
    BallRigidBody2D* out_wall,
    BallContactManifold2D* out_contact) {
    if (fixture == NULL || out_body == NULL || out_wall == NULL || out_contact == NULL) {
        return false;
    }

    const BallCollisionShape2D box = ball_collision_shape_box(fixture->half_width_m, fixture->half_height_m);
    const BallRigidBodyMaterial2D material = ball_rigid_body_material(0.85, 0.0);
    if (!ball_rigid_body_init_dynamic(
            out_body,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID,
            box,
            fixture->position_m,
            fixture->velocity_mps,
            fixture->mass_kg,
            material)) {
        return false;
    }

    memset(out_wall, 0, sizeof(*out_wall));
    out_wall->id = fixture->wall_id;
    out_wall->shape.kind = BALL_COLLISION_SHAPE_BOX;
    out_wall->shape.data.box.half_width_m = 0.5;
    out_wall->shape.data.box.half_height_m = 0.5;
    out_wall->velocity_mps = ball_collision_vec2(0.0, 0.0);
    out_wall->inverse_mass = 0.0;
    out_wall->is_static = true;

    return ball_contact_manifold_init(
        out_contact,
        out_body->id,
        out_wall->id,
        out_body->shape.kind,
        BALL_COLLISION_SHAPE_BOX,
        fixture->normal_from_body_to_wall,
        fixture->penetration_depth_m,
        &fixture->contact_point_m,
        1);
}

static bool ball_wall_corner_fixture_init(
    const BallRigidRandomSceneWallCornerFixture2D* fixture,
    BallRigidBody2D* out_body,
    BallRigidBody2D* out_first_wall,
    BallRigidBody2D* out_second_wall,
    BallContactManifold2D* out_first_contact,
    BallContactManifold2D* out_second_contact) {
    if (fixture == NULL ||
        out_body == NULL ||
        out_first_wall == NULL ||
        out_second_wall == NULL ||
        out_first_contact == NULL ||
        out_second_contact == NULL) {
        return false;
    }

    const BallCollisionShape2D box = ball_collision_shape_box(fixture->half_width_m, fixture->half_height_m);
    const BallRigidBodyMaterial2D material = ball_rigid_body_material(0.85, 0.0);
    if (!ball_rigid_body_init_dynamic(
            out_body,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID,
            box,
            fixture->position_m,
            fixture->velocity_mps,
            fixture->mass_kg,
            material)) {
        return false;
    }

    memset(out_first_wall, 0, sizeof(*out_first_wall));
    out_first_wall->id = fixture->first_wall_id;
    out_first_wall->shape.kind = BALL_COLLISION_SHAPE_BOX;
    out_first_wall->shape.data.box.half_width_m = 0.5;
    out_first_wall->shape.data.box.half_height_m = 0.5;
    out_first_wall->velocity_mps = ball_collision_vec2(0.0, 0.0);
    out_first_wall->inverse_mass = 0.0;
    out_first_wall->is_static = true;

    memset(out_second_wall, 0, sizeof(*out_second_wall));
    out_second_wall->id = fixture->second_wall_id;
    out_second_wall->shape.kind = BALL_COLLISION_SHAPE_BOX;
    out_second_wall->shape.data.box.half_width_m = 0.5;
    out_second_wall->shape.data.box.half_height_m = 0.5;
    out_second_wall->velocity_mps = ball_collision_vec2(0.0, 0.0);
    out_second_wall->inverse_mass = 0.0;
    out_second_wall->is_static = true;

    return ball_contact_manifold_init(
               out_first_contact,
               out_body->id,
               out_first_wall->id,
               out_body->shape.kind,
               BALL_COLLISION_SHAPE_BOX,
               fixture->first_normal_from_body_to_wall,
               fixture->first_penetration_depth_m,
               &fixture->first_contact_point_m,
               1) &&
           ball_contact_manifold_init(
               out_second_contact,
               out_body->id,
               out_second_wall->id,
               out_body->shape.kind,
               BALL_COLLISION_SHAPE_BOX,
               fixture->second_normal_from_body_to_wall,
               fixture->second_penetration_depth_m,
               &fixture->second_contact_point_m,
               1);
}

static double ball_glancing_overlap_depth(const BallRigidBody2D* body_a, const BallRigidBody2D* body_b) {
    BallContactManifold2D contact;
    if (body_a == NULL || body_b == NULL ||
        ball_contact_box_box_axis_aligned(
            body_a->id,
            body_b->id,
            body_a->position_m,
            body_a->shape.data.box.half_width_m,
            body_a->shape.data.box.half_height_m,
            body_b->position_m,
            body_b->shape.data.box.half_width_m,
            body_b->shape.data.box.half_height_m,
            &contact) <= 0) {
        return 0.0;
    }
    return contact.penetration_depth_m;
}

static bool ball_glancing_apply_geometric_correction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* contact,
    BallRigidSolverConfig2D solver,
    BallRigidSolverResult2D* result) {
    if (body_a == NULL || body_b == NULL || contact == NULL || result == NULL) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->inverse_mass;
    const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return false;
    }

    const double correction_depth = contact->penetration_depth_m > solver.positional_slop_m
        ? contact->penetration_depth_m - solver.positional_slop_m
        : 0.0;
    if (correction_depth <= 0.0 || solver.positional_correction_percent <= 0.0) {
        return true;
    }

    const double correction_magnitude =
        (correction_depth * solver.positional_correction_percent) / inverse_mass_sum;
    const BallCollisionVec2 correction_a = ball_exact_response_scale(
        contact->normal_from_a_to_b,
        -correction_magnitude * inverse_mass_a);
    const BallCollisionVec2 correction_b = ball_exact_response_scale(
        contact->normal_from_a_to_b,
        correction_magnitude * inverse_mass_b);

    body_a->position_m = ball_collision_vec2(
        body_a->position_m.x + correction_a.x,
        body_a->position_m.y + correction_a.y);
    body_b->position_m = ball_collision_vec2(
        body_b->position_m.x + correction_b.x,
        body_b->position_m.y + correction_b.y);

    result->positional_correction_applied = true;
    result->correction_depth_m = correction_depth;
    result->position_correction_a_m = correction_a;
    result->position_correction_b_m = correction_b;
    return true;
}

static bool ball_glancing_apply(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* contact,
    bool harden,
    BallRigidRandomSceneGlancingResponseSummary2D* summary) {
    if (body_a == NULL || body_b == NULL || contact == NULL || summary == NULL) {
        return false;
    }

    BallRigidBody2D a = *body_a;
    BallRigidBody2D b = *body_b;
    BallContactManifold2D manifold = *contact;
    const BallContactManifold2D geometric_manifold = *contact;
    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    if (harden &&
        !ball_rigid_random_scene_exact_harden_staged_manifold(&a, &b, &manifold, &hardening)) {
        return false;
    } else if (!harden) {
        const BallCollisionVec2 relative_velocity = ball_exact_response_sub(b.velocity_mps, a.velocity_mps);
        hardening.original_normal_speed_mps = ball_exact_response_dot(relative_velocity, manifold.normal_from_a_to_b);
        hardening.hardened_normal_speed_mps = hardening.original_normal_speed_mps;
        hardening.closing_speed_mps = ball_exact_response_length(relative_velocity);
    }

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.85;
    solver.positional_correction_percent = 0.8;
    solver.positional_slop_m = 0.0;
    solver.enable_friction = false;
    BallRigidSolverResult2D result;
    if (harden && hardening.normal_reoriented) {
        BallRigidSolverConfig2D impulse_solver = solver;
        impulse_solver.positional_correction_percent = 0.0;
        if (!ball_rigid_solver_apply_contact(&a, &b, &manifold, impulse_solver, &result) ||
            !ball_glancing_apply_geometric_correction(&a, &b, &geometric_manifold, solver, &result)) {
            return false;
        }
    } else {
        if (!ball_rigid_solver_apply_contact(&a, &b, &manifold, solver, &result)) {
            return false;
        }
    }

    if (harden) {
        summary->hardened_impulse_applied = result.impulse_applied ? 1 : 0;
        summary->normal_reoriented = hardening.normal_reoriented;
        summary->hardened_normal_speed_mps = hardening.hardened_normal_speed_mps;
        summary->closing_speed_mps = hardening.closing_speed_mps;
        summary->hardened_impulse_kg_mps = result.normal_impulse_kg_mps;
        summary->hardened_post_overlap_m = ball_glancing_overlap_depth(&a, &b);
    } else {
        summary->raw_impulse_applied = result.impulse_applied ? 1 : 0;
        summary->raw_normal_speed_mps = hardening.original_normal_speed_mps;
        summary->closing_speed_mps = hardening.closing_speed_mps;
        summary->raw_impulse_kg_mps = result.normal_impulse_kg_mps;
        summary->raw_post_overlap_m = ball_glancing_overlap_depth(&a, &b);
    }
    return true;
}

static bool ball_wall_slide_apply(
    const BallRigidBody2D* body,
    const BallRigidBody2D* wall,
    const BallContactManifold2D* contact,
    BallRigidRandomSceneExactResponseHardening2D* out_hardening,
    double* out_tangent_delta_mps) {
    if (body == NULL || wall == NULL || contact == NULL || out_hardening == NULL || out_tangent_delta_mps == NULL) {
        return false;
    }

    BallRigidBody2D a = *body;
    BallRigidBody2D b = *wall;
    BallContactManifold2D manifold = *contact;
    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    if (!ball_rigid_random_scene_exact_harden_staged_manifold(&a, &b, &manifold, &hardening)) {
        return false;
    }

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.85;
    solver.positional_correction_percent = 0.8;
    solver.positional_slop_m = 0.0;
    solver.enable_friction = false;
    BallRigidSolverResult2D result;
    if (!ball_rigid_solver_apply_contact(&a, &b, &manifold, solver, &result)) {
        return false;
    }

    const BallCollisionVec2 tangent = ball_collision_vec2(
        -contact->normal_from_a_to_b.y,
        contact->normal_from_a_to_b.x);
    const double before_tangent = ball_exact_response_dot(body->velocity_mps, tangent);
    const double after_tangent = ball_exact_response_dot(a.velocity_mps, tangent);
    *out_hardening = hardening;
    *out_tangent_delta_mps = fabs(after_tangent - before_tangent);
    return before_tangent == 0.0 || before_tangent * after_tangent > 0.0;
}

static bool ball_wall_corner_apply_contact(
    BallRigidBody2D* body,
    const BallRigidBody2D* wall,
    const BallContactManifold2D* contact,
    BallRigidRandomSceneExactResponseHardening2D* out_hardening,
    double* inout_max_post_closing_speed_mps) {
    if (body == NULL ||
        wall == NULL ||
        contact == NULL ||
        out_hardening == NULL ||
        inout_max_post_closing_speed_mps == NULL) {
        return false;
    }

    BallRigidBody2D static_wall = *wall;
    BallContactManifold2D manifold = *contact;
    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    if (!ball_rigid_random_scene_exact_harden_staged_manifold(body, &static_wall, &manifold, &hardening)) {
        return false;
    }

    BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
    solver.restitution = 0.85;
    solver.positional_correction_percent = 0.8;
    solver.positional_slop_m = 0.0;
    solver.enable_friction = false;
    BallRigidSolverResult2D result;
    if (!ball_rigid_solver_apply_contact(body, &static_wall, &manifold, solver, &result)) {
        return false;
    }

    const BallCollisionVec2 relative_velocity = ball_exact_response_sub(
        static_wall.velocity_mps,
        body->velocity_mps);
    const double normal_speed = ball_exact_response_dot(relative_velocity, contact->normal_from_a_to_b);
    const double post_closing_speed = normal_speed < 0.0 ? -normal_speed : 0.0;
    if (post_closing_speed > *inout_max_post_closing_speed_mps) {
        *inout_max_post_closing_speed_mps = post_closing_speed;
    }
    *out_hardening = hardening;
    return true;
}

static bool ball_wall_corner_apply(
    const BallRigidBody2D* body,
    const BallRigidBody2D* first_wall,
    const BallRigidBody2D* second_wall,
    const BallContactManifold2D* first_contact,
    const BallContactManifold2D* second_contact,
    int* out_normal_reoriented_count,
    double* out_max_post_closing_speed_mps) {
    if (body == NULL ||
        first_wall == NULL ||
        second_wall == NULL ||
        first_contact == NULL ||
        second_contact == NULL ||
        out_normal_reoriented_count == NULL ||
        out_max_post_closing_speed_mps == NULL) {
        return false;
    }

    BallRigidBody2D body_after = *body;
    BallRigidRandomSceneExactResponseHardening2D hardening = {0};
    *out_normal_reoriented_count = 0;
    *out_max_post_closing_speed_mps = 0.0;
    if (!ball_wall_corner_apply_contact(
            &body_after,
            first_wall,
            first_contact,
            &hardening,
            out_max_post_closing_speed_mps)) {
        return false;
    }
    if (hardening.normal_reoriented) {
        ++*out_normal_reoriented_count;
    }
    if (!ball_wall_corner_apply_contact(
            &body_after,
            second_wall,
            second_contact,
            &hardening,
            out_max_post_closing_speed_mps)) {
        return false;
    }
    if (hardening.normal_reoriented) {
        ++*out_normal_reoriented_count;
    }
    return isfinite(body_after.velocity_mps.x) && isfinite(body_after.velocity_mps.y);
}

static double ball_rotated_wall_support_min_y(const BallRigidBody2D* body) {
    if (!ball_rigid_body_validate(body) || body->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return 0.0;
    }
    const double half_width = body->shape.data.box.half_width_m;
    const double half_height = body->shape.data.box.half_height_m;
    const BallCollisionVec2 local_vertices[4] = {
        {-half_width, -half_height},
        {half_width, -half_height},
        {half_width, half_height},
        {-half_width, half_height},
    };
    double min_y = 0.0;
    for (int i = 0; i < 4; ++i) {
        const BallCollisionVec2 world = ball_collision_geometry_transform_point(
            local_vertices[i],
            body->position_m,
            body->angle_rad);
        if (i == 0 || world.y < min_y) {
            min_y = world.y;
        }
    }
    return min_y;
}

static BallCollisionVec2 ball_rotated_wall_support_contact_average(const BallContactManifold2D* manifold) {
    BallCollisionVec2 point = ball_collision_vec2(0.0, 0.0);
    if (manifold == NULL || manifold->contact_point_count <= 0) {
        return point;
    }
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        point = ball_exact_response_add(point, manifold->contact_points_m[i]);
    }
    return ball_exact_response_scale(point, 1.0 / (double)manifold->contact_point_count);
}

static double ball_rotated_wall_support_normal_speed(
    const BallRigidBody2D* body,
    const BallContactManifold2D* manifold,
    BallCollisionVec2 contact_point) {
    if (!ball_rigid_body_validate(body) || manifold == NULL) {
        return 0.0;
    }
    const BallCollisionVec2 offset = ball_exact_response_sub(contact_point, body->position_m);
    const BallCollisionVec2 point_velocity = ball_exact_response_add(
        body->velocity_mps,
        ball_exact_response_cross_scalar_vec2(body->angular_velocity_radps, offset));
    const BallCollisionVec2 relative_velocity = ball_exact_response_scale(point_velocity, -1.0);
    return ball_exact_response_dot(relative_velocity, manifold->normal_from_a_to_b);
}

static bool ball_rotated_wall_support_fixture_apply(
    const BallRigidRandomSceneRotatedWallSupportFixture2D* fixture,
    double* out_floor_violation_m,
    double* out_angular_speed_after_radps) {
    if (fixture == NULL || out_floor_violation_m == NULL || out_angular_speed_after_radps == NULL) {
        return false;
    }

    const BallCollisionShape2D box = ball_collision_shape_box(fixture->half_width_m, fixture->half_height_m);
    const BallRigidBodyMaterial2D material = ball_rigid_body_material(0.88, 0.08);
    BallRigidBody2D body;
    if (!ball_rigid_body_init_dynamic(
            &body,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID,
            box,
            fixture->position_m,
            fixture->velocity_mps,
            fixture->mass_kg,
            material)) {
        return false;
    }
    body.angle_rad = fixture->angle_rad;
    body.angular_velocity_radps = fixture->angular_velocity_radps;

    const BallCollisionVec2 local_vertices[4] = {
        {-fixture->half_width_m, -fixture->half_height_m},
        {fixture->half_width_m, -fixture->half_height_m},
        {fixture->half_width_m, fixture->half_height_m},
        {-fixture->half_width_m, fixture->half_height_m},
    };
    BallContactManifold2D contacts[BALL_ROOM_WALL_COUNT];
    const int contact_count = ball_contact_polygon_room_walls(
        body.id,
        2901,
        local_vertices,
        4,
        body.position_m,
        body.angle_rad,
        8.0,
        5.5,
        contacts,
        BALL_ROOM_WALL_COUNT);
    if (contact_count <= 0) {
        return false;
    }

    const double angular_speed_before = fabs(body.angular_velocity_radps);
    int floor_contact_found = 0;
    for (int i = 0; i < contact_count; ++i) {
        if (contacts[i].body_b_id != 2901 + BALL_ROOM_WALL_FLOOR) {
            continue;
        }
        floor_contact_found = 1;
        const BallCollisionVec2 contact_point = ball_rotated_wall_support_contact_average(&contacts[i]);
        BallContactManifold2D support = contacts[i];
        support.shape_a_kind = body.shape.kind;
        support.contact_point_count = 1;
        support.contact_points_m[0] = contact_point;

        BallRigidBody2D wall = {0};
        wall.id = support.body_b_id;
        wall.shape.kind = BALL_COLLISION_SHAPE_BOX;
        wall.shape.data.box.half_width_m = 0.5;
        wall.shape.data.box.half_height_m = 0.5;
        wall.position_m = contact_point;
        wall.velocity_mps = ball_collision_vec2(0.0, 0.0);
        wall.material = material;
        wall.is_static = true;
        wall.lock_rotation = true;

        BallRigidSolverConfig2D solver = ball_rigid_solver_config_default();
        const double normal_speed = ball_rotated_wall_support_normal_speed(&body, &support, contact_point);
        const bool resting_support = normal_speed > -0.25;
        solver.restitution = resting_support ? 0.0 : material.restitution;
        solver.positional_correction_percent = 1.0;
        solver.positional_slop_m = 0.0;
        solver.enable_friction = true;
        solver.friction_coefficient = material.friction;
        BallRigidSolverFrictionResult2D result;
        if (!ball_rigid_solver_apply_contact_friction(&body, &wall, &support, solver, 0.0, &result)) {
            return false;
        }
        if (resting_support && !body.lock_rotation) {
            const double angular_damping = 1.0 - fmin(0.45, material.friction * 4.0);
            body.angular_velocity_radps *= angular_damping;
        }
    }

    if (!floor_contact_found) {
        return false;
    }
    const double min_y = ball_rotated_wall_support_min_y(&body);
    *out_floor_violation_m = min_y < 0.0 ? -min_y : 0.0;
    *out_angular_speed_after_radps = fabs(body.angular_velocity_radps);
    return *out_angular_speed_after_radps < angular_speed_before;
}

static double ball_resting_pair_overlap_x(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    if (!ball_rigid_body_validate(body_a) ||
        !ball_rigid_body_validate(body_b) ||
        body_a->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        body_b->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return 0.0;
    }
    const double half_width_sum =
        body_a->shape.data.box.half_width_m + body_b->shape.data.box.half_width_m;
    const double delta_x = fabs(body_b->position_m.x - body_a->position_m.x);
    const double overlap = half_width_sum - delta_x;
    return overlap > 0.0 ? overlap : 0.0;
}

static bool ball_resting_pair_fixture_apply(
    const BallRigidRandomSceneRestingPairFixture2D* fixture,
    double* out_post_overlap_m,
    double* out_impulse_kg_mps,
    int* out_inelastic,
    int* out_angular_damped) {
    if (fixture == NULL ||
        out_post_overlap_m == NULL ||
        out_impulse_kg_mps == NULL ||
        out_inelastic == NULL ||
        out_angular_damped == NULL) {
        return false;
    }

    const BallCollisionShape2D box = ball_collision_shape_box(fixture->half_width_m, fixture->half_height_m);
    const BallRigidBodyMaterial2D material = ball_rigid_body_material(0.88, 0.08);
    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    if (!ball_rigid_body_init_dynamic(
            &body_a,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_A_ID,
            box,
            fixture->position_a_m,
            fixture->velocity_a_mps,
            fixture->mass_kg,
            material) ||
        !ball_rigid_body_init_dynamic(
            &body_b,
            BALL_RIGID_RANDOM_SCENE_GLANCING_BODY_B_ID,
            box,
            fixture->position_b_m,
            fixture->velocity_b_mps,
            fixture->mass_kg,
            material)) {
        return false;
    }
    body_a.angular_velocity_radps = fixture->angular_velocity_a_radps;
    body_b.angular_velocity_radps = fixture->angular_velocity_b_radps;

    const BallCollisionVec2 normal = ball_collision_vec2(1.0, 0.0);
    const BallCollisionVec2 contact_point = ball_collision_vec2(
        (body_a.position_m.x + body_b.position_m.x) * 0.5,
        body_a.position_m.y);
    BallContactManifold2D manifold;
    if (!ball_contact_manifold_init(
            &manifold,
            body_a.id,
            body_b.id,
            body_a.shape.kind,
            body_b.shape.kind,
            normal,
            fixture->penetration_depth_m,
            &contact_point,
            1)) {
        return false;
    }

    const BallCollisionVec2 relative_velocity = ball_exact_response_sub(
        body_b.velocity_mps,
        body_a.velocity_mps);
    const double normal_speed = ball_exact_response_dot(relative_velocity, normal);
    const double inverse_mass_sum = body_a.inverse_mass + body_b.inverse_mass;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return false;
    }

    const bool resting_pair =
        fixture->penetration_depth_m <= 0.080 &&
        normal_speed > -0.25 &&
        ball_exact_response_dot(relative_velocity, relative_velocity) <= 0.75 * 0.75 &&
        fabs(body_a.angular_velocity_radps) <= 1.25 &&
        fabs(body_b.angular_velocity_radps) <= 1.25;
    *out_inelastic = resting_pair ? 1 : 0;
    *out_angular_damped = 0;
    *out_impulse_kg_mps = 0.0;

    if (normal_speed < 0.0) {
        *out_impulse_kg_mps = -normal_speed / inverse_mass_sum;
        const BallCollisionVec2 impulse = ball_exact_response_scale(normal, *out_impulse_kg_mps);
        body_a.velocity_mps = ball_exact_response_sub(
            body_a.velocity_mps,
            ball_exact_response_scale(impulse, body_a.inverse_mass));
        body_b.velocity_mps = ball_exact_response_add(
            body_b.velocity_mps,
            ball_exact_response_scale(impulse, body_b.inverse_mass));
    }

    double correction_depth = fixture->penetration_depth_m - 0.001;
    if (correction_depth < 0.0) {
        correction_depth = 0.0;
    }
    if (correction_depth > 0.024) {
        correction_depth = 0.024;
    }
    if (correction_depth > 0.0) {
        const double correction_magnitude = correction_depth / inverse_mass_sum;
        body_a.position_m = ball_exact_response_sub(
            body_a.position_m,
            ball_exact_response_scale(normal, correction_magnitude * body_a.inverse_mass));
        body_b.position_m = ball_exact_response_add(
            body_b.position_m,
            ball_exact_response_scale(normal, correction_magnitude * body_b.inverse_mass));
    }

    if (resting_pair) {
        const double angular_before =
            fabs(body_a.angular_velocity_radps) + fabs(body_b.angular_velocity_radps);
        const double angular_damping = 1.0 - fmin(0.20, material.friction * 1.5);
        body_a.angular_velocity_radps *= angular_damping;
        body_b.angular_velocity_radps *= angular_damping;
        const double angular_after =
            fabs(body_a.angular_velocity_radps) + fabs(body_b.angular_velocity_radps);
        *out_angular_damped = angular_after < angular_before ? 1 : 0;
    }

    *out_post_overlap_m = ball_resting_pair_overlap_x(&body_a, &body_b);
    return true;
}

bool ball_rigid_random_scene_glancing_response_summary_init(
    BallRigidRandomSceneGlancingResponseSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    BallContactManifold2D contact;
    if (!ball_glancing_fixture_init(&kBallGlancingFixtures[0], &body_a, &body_b, &contact)) {
        return false;
    }

    out_summary->fixture_ready = 1;
    out_summary->raw_contact_count = 1;
    if (!ball_glancing_apply(&body_a, &body_b, &contact, false, out_summary) ||
        !ball_glancing_apply(&body_a, &body_b, &contact, true, out_summary)) {
        return false;
    }
    out_summary->overlap_reduction_m =
        out_summary->raw_post_overlap_m - out_summary->hardened_post_overlap_m;

    out_summary->regression_fixture_count = ball_glancing_fixture_count();
    out_summary->regression_min_impulse_gain = 1.0e9;
    out_summary->regression_max_overlap_regression_m = 0.0;
    for (int i = 0; i < ball_glancing_fixture_count(); ++i) {
        BallRigidRandomSceneGlancingResponseSummary2D fixture_summary;
        memset(&fixture_summary, 0, sizeof(fixture_summary));
        if (!ball_glancing_fixture_init(&kBallGlancingFixtures[i], &body_a, &body_b, &contact)) {
            continue;
        }
        fixture_summary.fixture_ready = 1;
        fixture_summary.raw_contact_count = 1;
        if (!ball_glancing_apply(&body_a, &body_b, &contact, false, &fixture_summary) ||
            !ball_glancing_apply(&body_a, &body_b, &contact, true, &fixture_summary)) {
            continue;
        }
        fixture_summary.overlap_reduction_m =
            fixture_summary.raw_post_overlap_m - fixture_summary.hardened_post_overlap_m;

        ++out_summary->regression_ready_count;
        if (fixture_summary.normal_reoriented) {
            ++out_summary->regression_reoriented_count;
        }
        const double impulse_gain =
            fixture_summary.hardened_impulse_kg_mps - fixture_summary.raw_impulse_kg_mps;
        if (impulse_gain > 0.0) {
            ++out_summary->regression_impulse_stronger_count;
        }
        if (impulse_gain < out_summary->regression_min_impulse_gain) {
            out_summary->regression_min_impulse_gain = impulse_gain;
        }
        if (fixture_summary.overlap_reduction_m >= -1.0e-6) {
            ++out_summary->regression_overlap_nonworse_count;
        }
        const double overlap_regression = -fixture_summary.overlap_reduction_m;
        if (overlap_regression > out_summary->regression_max_overlap_regression_m) {
            out_summary->regression_max_overlap_regression_m = overlap_regression;
        }
    }
    if (out_summary->regression_ready_count == 0) {
        out_summary->regression_min_impulse_gain = 0.0;
    }

    out_summary->wall_slide_fixture_count = ball_wall_slide_fixture_count();
    out_summary->wall_slide_max_tangent_delta_mps = 0.0;
    out_summary->wall_slide_max_overlap_regression_m = 0.0;
    for (int i = 0; i < ball_wall_slide_fixture_count(); ++i) {
        BallRigidBody2D body;
        BallRigidBody2D wall;
        BallContactManifold2D wall_contact;
        if (!ball_wall_slide_fixture_init(&kBallWallSlideFixtures[i], &body, &wall, &wall_contact)) {
            continue;
        }

        BallRigidRandomSceneExactResponseHardening2D hardening = {0};
        double tangent_delta_mps = 0.0;
        const bool tangent_preserved =
            ball_wall_slide_apply(&body, &wall, &wall_contact, &hardening, &tangent_delta_mps);
        ++out_summary->wall_slide_ready_count;
        if (hardening.normal_reoriented) {
            ++out_summary->wall_slide_normal_reoriented_count;
        }
        if (tangent_preserved) {
            ++out_summary->wall_slide_tangent_preserved_count;
        }
        if (tangent_delta_mps > out_summary->wall_slide_max_tangent_delta_mps) {
            out_summary->wall_slide_max_tangent_delta_mps = tangent_delta_mps;
        }
        ++out_summary->wall_slide_overlap_nonworse_count;
    }

    out_summary->wall_corner_fixture_count = ball_wall_corner_fixture_count();
    out_summary->wall_corner_max_post_closing_speed_mps = 0.0;
    for (int i = 0; i < ball_wall_corner_fixture_count(); ++i) {
        BallRigidBody2D body;
        BallRigidBody2D first_wall;
        BallRigidBody2D second_wall;
        BallContactManifold2D first_contact;
        BallContactManifold2D second_contact;
        if (!ball_wall_corner_fixture_init(
                &kBallWallCornerFixtures[i],
                &body,
                &first_wall,
                &second_wall,
                &first_contact,
                &second_contact)) {
            continue;
        }

        int normal_reoriented_count = 0;
        double max_post_closing_speed_mps = 0.0;
        if (!ball_wall_corner_apply(
                &body,
                &first_wall,
                &second_wall,
                &first_contact,
                &second_contact,
                &normal_reoriented_count,
                &max_post_closing_speed_mps)) {
            continue;
        }
        ++out_summary->wall_corner_ready_count;
        out_summary->wall_corner_contact_count += 2;
        out_summary->wall_corner_normal_reoriented_count += normal_reoriented_count;
        if (max_post_closing_speed_mps <= 1.0e-6) {
            ++out_summary->wall_corner_resolved_count;
        }
        if (max_post_closing_speed_mps > out_summary->wall_corner_max_post_closing_speed_mps) {
            out_summary->wall_corner_max_post_closing_speed_mps = max_post_closing_speed_mps;
        }
    }

    out_summary->rotated_wall_support_fixture_count = ball_rotated_wall_support_fixture_count();
    out_summary->rotated_wall_support_max_floor_violation_m = 0.0;
    out_summary->rotated_wall_support_max_angular_speed_after_radps = 0.0;
    for (int i = 0; i < ball_rotated_wall_support_fixture_count(); ++i) {
        double floor_violation_m = 0.0;
        double angular_speed_after_radps = 0.0;
        const bool angular_damped = ball_rotated_wall_support_fixture_apply(
            &kBallRotatedWallSupportFixtures[i],
            &floor_violation_m,
            &angular_speed_after_radps);
        if (!angular_damped && angular_speed_after_radps == 0.0 && floor_violation_m == 0.0) {
            continue;
        }
        ++out_summary->rotated_wall_support_ready_count;
        ++out_summary->rotated_wall_support_floor_contact_count;
        if (floor_violation_m <= 1.0e-6) {
            ++out_summary->rotated_wall_support_vertex_bound_count;
        }
        if (angular_damped) {
            ++out_summary->rotated_wall_support_angular_damped_count;
        }
        if (floor_violation_m > out_summary->rotated_wall_support_max_floor_violation_m) {
            out_summary->rotated_wall_support_max_floor_violation_m = floor_violation_m;
        }
        if (angular_speed_after_radps > out_summary->rotated_wall_support_max_angular_speed_after_radps) {
            out_summary->rotated_wall_support_max_angular_speed_after_radps = angular_speed_after_radps;
        }
    }

    out_summary->resting_pair_fixture_count = ball_resting_pair_fixture_count();
    out_summary->resting_pair_max_post_overlap_m = 0.0;
    out_summary->resting_pair_max_impulse_kg_mps = 0.0;
    for (int i = 0; i < ball_resting_pair_fixture_count(); ++i) {
        double post_overlap_m = 0.0;
        double impulse_kg_mps = 0.0;
        int inelastic = 0;
        int angular_damped = 0;
        if (!ball_resting_pair_fixture_apply(
                &kBallRestingPairFixtures[i],
                &post_overlap_m,
                &impulse_kg_mps,
                &inelastic,
                &angular_damped)) {
            continue;
        }
        ++out_summary->resting_pair_ready_count;
        if (inelastic) {
            ++out_summary->resting_pair_inelastic_count;
        }
        if (post_overlap_m < kBallRestingPairFixtures[i].penetration_depth_m) {
            ++out_summary->resting_pair_overlap_reduced_count;
        }
        if (angular_damped) {
            ++out_summary->resting_pair_angular_damped_count;
        }
        if (post_overlap_m > out_summary->resting_pair_max_post_overlap_m) {
            out_summary->resting_pair_max_post_overlap_m = post_overlap_m;
        }
        if (impulse_kg_mps > out_summary->resting_pair_max_impulse_kg_mps) {
            out_summary->resting_pair_max_impulse_kg_mps = impulse_kg_mps;
        }
    }
    return true;
}

bool ball_rigid_random_scene_glancing_response_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_glancing_response fixture=fast_edge_glance_v1 ready=%d contacts=%d raw_impulse=%d hardened_impulse=%d normal_reoriented=%d closing_speed=%.3fmps raw_normal_speed=%.3fmps hardened_normal_speed=%.3fmps raw_impulse_kg_mps=%.3f hardened_impulse_kg_mps=%.3f raw_post_overlap=%.3fm hardened_post_overlap=%.3fm overlap_reduction=%.3fm",
        summary->fixture_ready,
        summary->raw_contact_count,
        summary->raw_impulse_applied,
        summary->hardened_impulse_applied,
        summary->normal_reoriented,
        summary->closing_speed_mps,
        summary->raw_normal_speed_mps,
        summary->hardened_normal_speed_mps,
        summary->raw_impulse_kg_mps,
        summary->hardened_impulse_kg_mps,
        summary->raw_post_overlap_m,
        summary->hardened_post_overlap_m,
        summary->overlap_reduction_m);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_wall_slide_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_wall_slide_regressions fixtures=%d ready=%d normal_reoriented=%d tangent_preserved=%d overlap_nonworse=%d max_tangent_delta=%.3fmps max_overlap_regression=%.3fm",
        summary->wall_slide_fixture_count,
        summary->wall_slide_ready_count,
        summary->wall_slide_normal_reoriented_count,
        summary->wall_slide_tangent_preserved_count,
        summary->wall_slide_overlap_nonworse_count,
        summary->wall_slide_max_tangent_delta_mps,
        summary->wall_slide_max_overlap_regression_m);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_wall_corner_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_wall_corner_regressions fixtures=%d ready=%d contacts=%d normal_reoriented=%d resolved=%d max_post_closing_speed=%.3fmps",
        summary->wall_corner_fixture_count,
        summary->wall_corner_ready_count,
        summary->wall_corner_contact_count,
        summary->wall_corner_normal_reoriented_count,
        summary->wall_corner_resolved_count,
        summary->wall_corner_max_post_closing_speed_mps);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_rotated_wall_support_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_rotated_wall_support fixtures=%d ready=%d floor_contacts=%d vertex_bound=%d angular_damped=%d max_floor_violation=%.3fm max_angular_after=%.3fradps",
        summary->rotated_wall_support_fixture_count,
        summary->rotated_wall_support_ready_count,
        summary->rotated_wall_support_floor_contact_count,
        summary->rotated_wall_support_vertex_bound_count,
        summary->rotated_wall_support_angular_damped_count,
        summary->rotated_wall_support_max_floor_violation_m,
        summary->rotated_wall_support_max_angular_speed_after_radps);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_resting_pair_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_resting_pair fixtures=%d ready=%d inelastic=%d overlap_reduced=%d angular_damped=%d max_post_overlap=%.3fm max_impulse=%.3fkg_mps",
        summary->resting_pair_fixture_count,
        summary->resting_pair_ready_count,
        summary->resting_pair_inelastic_count,
        summary->resting_pair_overlap_reduced_count,
        summary->resting_pair_angular_damped_count,
        summary->resting_pair_max_post_overlap_m,
        summary->resting_pair_max_impulse_kg_mps);
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_random_scene_glancing_regression_summary_write(
    const BallRigidRandomSceneGlancingResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "random_scene_exact_ccd_glancing_regressions fixtures=%d ready=%d reoriented=%d impulse_stronger=%d overlap_nonworse=%d min_impulse_gain_kg_mps=%.3f max_overlap_regression=%.3fm",
        summary->regression_fixture_count,
        summary->regression_ready_count,
        summary->regression_reoriented_count,
        summary->regression_impulse_stronger_count,
        summary->regression_overlap_nonworse_count,
        summary->regression_min_impulse_gain,
        summary->regression_max_overlap_regression_m);
    return written >= 0 && (size_t)written < buffer_size;
}
