#include "physics/rigid3d/rigid_compound_split_correction_3d.h"

#include <math.h>

static bool config_valid(
    const BallRigid3DCompoundSplitCorrectionConfig* config) {
    return config != NULL && config->refresh_passes >= 0 &&
        config->refresh_passes <= 16 &&
        isfinite(config->child_aabb_padding_m) &&
        config->child_aabb_padding_m >= 0.0 &&
        isfinite(config->minimum_normal_alignment) &&
        config->minimum_normal_alignment >= -1.0 &&
        config->minimum_normal_alignment <= 1.0 &&
        isfinite(config->position_slop_m) &&
        config->position_slop_m >= 0.0 &&
        isfinite(config->correction_fraction) &&
        config->correction_fraction > 0.0 &&
        config->correction_fraction <= 1.0 &&
        isfinite(config->maximum_correction_m) &&
        config->maximum_correction_m > 0.0;
}

bool ball_rigid3d_compound_split_correct(
    BallRigid3DCompoundBody* body_a,
    BallRigid3DCompoundBody* body_b,
    const BallRigid3DCompoundSplitCorrectionConfig* config,
    BallRigid3DCompoundSplitCorrectionResult* out_result) {
    if (body_a == NULL || body_b == NULL || body_a == body_b ||
        out_result == NULL || !config_valid(config) ||
        !ball_rigid3d_compound_body_validate(body_a) ||
        !ball_rigid3d_compound_body_validate(body_b) ||
        (body_a->body.is_static && body_b->body.is_static)) return false;
    BallRigid3DCompoundSplitCorrectionResult result = {0};
    for (int pass = 0; pass < config->refresh_passes; ++pass) {
        BallRigidCompoundCandidateSet3D candidates;
        if (!ball_rigid3d_compound_candidates_3d(
                body_a, body_b, config->child_aabb_padding_m, &candidates))
            return false;
        if (candidates.pair_count == 0) break;
        BallRigidCompoundContactSet3D contacts;
        if (!ball_rigid3d_compound_contacts_3d(
                body_a, body_b, &candidates, &contacts)) return false;
        if (contacts.capacity_pressure) {
            result.capacity_pressure = true;
            *out_result = result;
            return true;
        }
        if (contacts.contact_count == 0) break;
        BallRigid3DCompoundContactClusters clusters;
        if (!ball_rigid3d_compound_contact_clusters(
                &contacts, config->minimum_normal_alignment, &clusters))
            return false;
        if (clusters.capacity_pressure) {
            result.capacity_pressure = true;
            *out_result = result;
            return true;
        }
        ++result.refresh_passes;
        for (size_t cluster_index = 0;
             cluster_index < clusters.cluster_count; ++cluster_index) {
            BallConvexSupportManifold3D manifold;
            BallRigid3DCompoundManifoldAdapterResult adapter;
            if (!ball_rigid3d_compound_contacts_to_manifold(
                    &clusters.clusters[cluster_index],
                    config->minimum_normal_alignment, &manifold, &adapter))
                return false;
            ++result.manifold_clusters;
            double maximum_depth_m = 0.0;
            for (int point = 0; point < manifold.point_count; ++point)
                maximum_depth_m = fmax(maximum_depth_m,
                    manifold.points[point].penetration_depth_m);
            result.maximum_input_penetration_m = fmax(
                result.maximum_input_penetration_m, maximum_depth_m);
            const double correction_m = fmin(config->maximum_correction_m,
                fmax(0.0, maximum_depth_m - config->position_slop_m) *
                    config->correction_fraction);
            const double inverse_mass_sum =
                body_a->body.inverse_mass + body_b->body.inverse_mass;
            if (!(correction_m > 0.0) || !(inverse_mass_sum > 0.0)) continue;
            body_a->body.position_m = ball_collision_geometry_vec3_sub(
                body_a->body.position_m,
                ball_collision_geometry_vec3_scale(
                    manifold.normal_from_a_to_b,
                    correction_m * body_a->body.inverse_mass /
                        inverse_mass_sum));
            body_b->body.position_m = ball_collision_geometry_vec3_add(
                body_b->body.position_m,
                ball_collision_geometry_vec3_scale(
                    manifold.normal_from_a_to_b,
                    correction_m * body_b->body.inverse_mass /
                        inverse_mass_sum));
            ++result.corrections;
            result.maximum_correction_m = fmax(
                result.maximum_correction_m, correction_m);
        }
    }
    *out_result = result;
    return ball_rigid3d_compound_body_validate(body_a) &&
        ball_rigid3d_compound_body_validate(body_b);
}
