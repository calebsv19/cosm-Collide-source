#include "physics/rigid3d/rigid_imported_compound_pair_ccd_3d.h"
#include "physics/rigid3d/rigid_imported_compound_pair_evidence_3d.h"

#include <math.h>
#include <stdio.h>

static BallRigidCompoundMotion3D motion(
    const BallRigid3DCompoundBody* current,
    const BallRigid3DCompoundBody* proposed) {
    return (BallRigidCompoundMotion3D){
        .compound = current->compound,
        .start_position_m = current->body.position_m,
        .end_position_m = proposed->body.position_m,
        .start_orientation = current->body.orientation,
        .end_orientation = proposed->body.orientation};
}

static bool body_motion_changed(
    const BallRigid3DCompoundBody* current,
    const BallRigid3DCompoundBody* proposed) {
    const BallCollisionVec3 delta = ball_collision_geometry_vec3_sub(
        proposed->body.position_m, current->body.position_m);
    if (ball_collision_geometry_vec3_dot(delta, delta) > 1.0e-20)
        return true;
    const BallCollisionQuat3D a = current->body.orientation;
    const BallCollisionQuat3D b = proposed->body.orientation;
    const double orientation_dot =
        a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z;
    return fabs(fabs(orientation_dot) - 1.0) > 1.0e-12;
}

static BallCollisionVec3 room_inward_normal(
    size_t room_body_index, BallCollisionVec3 support_up) {
    if (room_body_index == 3u)
        return ball_collision_geometry_vec3_scale(support_up, -1.0);
    if (room_body_index == 4u) return (BallCollisionVec3){1.0, 0.0, 0.0};
    if (room_body_index == 5u) return (BallCollisionVec3){-1.0, 0.0, 0.0};
    if (fabs(support_up.z) > 0.5)
        return room_body_index == 6u
            ? (BallCollisionVec3){0.0, -1.0, 0.0}
            : (BallCollisionVec3){0.0, 1.0, 0.0};
    return room_body_index == 6u
        ? (BallCollisionVec3){0.0, 0.0, 1.0}
        : (BallCollisionVec3){0.0, 0.0, -1.0};
}

static bool room_plane_gap(
    const BallRigid3DCompoundBody* body,
    const BallRigid3DCompoundBody* room,
    BallCollisionVec3 inward_normal,
    double* out_gap_m) {
    double body_minimum = 0.0, negative_room_maximum = 0.0;
    if (out_gap_m == NULL ||
        !ball_rigid3d_imported_compound_body_support_clearance(
            body, inward_normal, 0.0, &body_minimum) ||
        !ball_rigid3d_imported_compound_body_support_clearance(
            room, ball_collision_geometry_vec3_scale(inward_normal, -1.0),
            0.0, &negative_room_maximum))
        return false;
    *out_gap_m = body_minimum + negative_room_maximum;
    return true;
}

static bool ccd_limit_impl(
    const BallRigid3DCompoundBody current[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    const BallRigid3DCompoundBody proposed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    size_t active_wrench_count,
    BallCollisionVec3 support_up,
    bool include_room_walls,
    BallRigid3DImportedCompoundPairCcdResult* out_result) {
    if (current == NULL || proposed == NULL || out_result == NULL ||
        active_wrench_count < 1u || active_wrench_count > 2u)
        return false;
    BallRigid3DImportedCompoundPairCcdResult result = {
        .motion_fraction = 1.0, .body_a_id = -1, .body_b_id = -1,
        .child_a = SIZE_MAX, .child_b = SIZE_MAX,
        .failed_child_a = SIZE_MAX, .failed_child_b = SIZE_MAX};
    BallCollisionConvexCastConfig3D config =
        ball_collision_convex_cast_3d_default_config();
    config.cast_iteration_limit = BALL_COLLISION_CONVEX_CAST_3D_MAX_ITERATION_LIMIT;
    config.refinement_iteration_limit =
        BALL_COLLISION_CONVEX_CAST_3D_MAX_REFINEMENT_LIMIT;
    config.distance_config.iteration_limit =
        BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT;
    config.target_tolerance_m = 0.00005;
    BallRigid3DImportedCompoundPairFrameEvidence current_pair = {0};
    bool body_pair_separated = true;
    const bool body_pair_moving = active_wrench_count == 2u &&
        (body_motion_changed(&current[0], &proposed[0]) ||
         body_motion_changed(&current[1], &proposed[1]));
    if (body_pair_moving) {
        if (!ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
                &current[0], &current[1], support_up, 0.0, 0.001,
                &current_pair)) {
            ++result.body_cast_failures;
            body_pair_separated = false;
        } else
            body_pair_separated = current_pair.exact_pair_separated;
    }
    for (size_t i = 0; i < active_wrench_count; ++i) {
        double current_floor_clearance_m = 0.0;
        if (!ball_rigid3d_imported_compound_body_support_clearance(
                &current[i], support_up, 0.0,
                &current_floor_clearance_m))
            return false;
        /* Persistent touching/penetrating floor contact belongs to the
         * discrete manifold solver. CCD owns only a separated approach. */
        const bool floor_pair_separated = current_floor_clearance_m > 0.001;
        const BallRigidCompoundMotion3D motion_a = motion(&current[i], &proposed[i]);
        for (size_t j = i + 1u; j < BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES; ++j) {
            if (j == 1u && active_wrench_count == 1u) continue;
            const bool body_pair = i == 0u && j == 1u &&
                active_wrench_count == 2u;
            const bool floor_pair = j == 2u;
            const bool room_wall_pair = !body_pair && !floor_pair;
            if (body_pair && !body_pair_moving) {
                ++result.stationary_body_skips;
                continue;
            }
            /* Body/body CCD owns only a separated approach; persistent
             * touching belongs to the multi-manifold discrete solver. */
            if (body_pair && !body_pair_separated) {
                ++result.persistent_body_skips;
                continue;
            }
            if (floor_pair && !floor_pair_separated) {
                ++result.persistent_floor_skips;
                continue;
            }
            if (room_wall_pair && !include_room_walls) continue;
            if (room_wall_pair) {
                const BallCollisionVec3 inward = room_inward_normal(j, support_up);
                double current_gap_m = 0.0, proposed_gap_m = 0.0;
                if (!room_plane_gap(&current[i], &current[j], inward,
                        &current_gap_m) ||
                    !room_plane_gap(&proposed[i], &current[j], inward,
                        &proposed_gap_m)) {
                    ++result.body_cast_failures;
                    continue;
                }
                /* Persistent touching/overlap remains a discrete-solver
                 * responsibility; room-plane CCD owns separated approach. */
                if (current_gap_m <= 0.001 || proposed_gap_m > 0.05) continue;
            }
            ++result.body_pairs_tested;
            const BallRigidCompoundMotion3D motion_b = motion(&current[j], &proposed[j]);
            BallRigidCompoundCastResult3D cast;
            if (!ball_rigid3d_compound_cast_3d(
                    &motion_a, &motion_b, &config, &cast)) {
                if (body_pair) {
                    ++result.body_cast_failures;
                    result.failed_child_a = cast.failed_child_a;
                    result.failed_child_b = cast.failed_child_b;
                    result.failure_kind = cast.failure_kind;
                    continue;
                }
                fprintf(stderr,
                    "compound pair ccd failure pair=%d/%d active=%zu "
                    "children=%zu/%zu reason=%s\n",
                    current[i].body.id, current[j].body.id,
                    active_wrench_count, cast.failed_child_a,
                    cast.failed_child_b,
                    ball_collision_convex_cast_3d_failure_name(
                        cast.failure_kind));
                return false;
            }
            ++result.compound_casts;
            result.child_casts += cast.cast_child_pairs;
            result.pruned_child_pairs += cast.pruned_child_pairs;
            if (!cast.hit || cast.toi_fraction >= result.motion_fraction)
                continue;
            result.limited = true;
            result.motion_fraction = fmin(1.0, cast.toi_fraction + 0.01);
            result.body_a_id = current[i].body.id;
            result.body_b_id = current[j].body.id;
            result.child_a = cast.earliest_child_a;
            result.child_b = cast.earliest_child_b;
        }
    }
    *out_result = result;
    return true;
}

bool ball_rigid3d_imported_compound_pair_ccd_limit_with_support(
    const BallRigid3DCompoundBody current[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    const BallRigid3DCompoundBody proposed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    size_t active_wrench_count,
    BallCollisionVec3 support_up,
    BallRigid3DImportedCompoundPairCcdResult* out_result) {
    return ccd_limit_impl(current, proposed, active_wrench_count, support_up,
        true, out_result);
}

bool ball_rigid3d_imported_compound_pair_ccd_limit(
    const BallRigid3DCompoundBody current[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    const BallRigid3DCompoundBody proposed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    size_t active_wrench_count,
    BallRigid3DImportedCompoundPairCcdResult* out_result) {
    return ccd_limit_impl(
        current, proposed, active_wrench_count,
        (BallCollisionVec3){0.0, 1.0, 0.0}, false, out_result);
}
