#include "physics/rigid3d/rigid_compound_manifold_adapter_3d.h"

#include <float.h>
#include <math.h>
#include <string.h>

static double distance_squared(BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallCollisionVec3 delta = ball_collision_geometry_vec3_sub(a, b);
    return ball_collision_geometry_vec3_dot(delta, delta);
}

bool ball_rigid3d_compound_contact_clusters(
    const BallRigidCompoundContactSet3D* contacts,
    double minimum_normal_alignment,
    BallRigid3DCompoundContactClusters* out_clusters) {
    if (contacts == NULL || out_clusters == NULL ||
        contacts->contact_count == 0 ||
        contacts->contact_count > BALL_RIGID_COMPOUND_3D_MAX_CONTACTS ||
        !isfinite(minimum_normal_alignment) ||
        minimum_normal_alignment < -1.0 || minimum_normal_alignment > 1.0)
        return false;
    BallRigid3DCompoundContactClusters clusters = {0};
    BallCollisionVec3 representatives[
        BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR] = {0};
    for (size_t contact_index = 0;
         contact_index < contacts->contact_count; ++contact_index) {
        BallCollisionVec3 normal;
        if (!ball_collision_geometry_vec3_normalize(
                contacts->contacts[contact_index].normal_from_a_to_b,
                &normal)) return false;
        size_t best = SIZE_MAX;
        double best_alignment = minimum_normal_alignment;
        for (size_t cluster_index = 0;
             cluster_index < clusters.cluster_count; ++cluster_index) {
            const double alignment = ball_collision_geometry_vec3_dot(
                representatives[cluster_index], normal);
            if (alignment > best_alignment + 1.0e-15) {
                best = cluster_index;
                best_alignment = alignment;
            }
        }
        if (best == SIZE_MAX) {
            if (clusters.cluster_count >=
                    BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR) {
                clusters.capacity_pressure = true;
                *out_clusters = clusters;
                return true;
            }
            best = clusters.cluster_count++;
            representatives[best] = normal;
        }
        BallRigidCompoundContactSet3D* cluster = &clusters.clusters[best];
        if (cluster->contact_count >= BALL_RIGID_COMPOUND_3D_MAX_CONTACTS)
            return false;
        cluster->contacts[cluster->contact_count++] =
            contacts->contacts[contact_index];
        ++cluster->raw_points;
        ++cluster->unique_points;
        ++cluster->overlapping_child_pairs;
    }
    *out_clusters = clusters;
    return true;
}

static unsigned int folded_feature_id(uint64_t key, unsigned int salt) {
    uint64_t mixed = key ^ (key >> 32) ^ ((uint64_t)salt * UINT64_C(0x9e3779b97f4a7c15));
    mixed ^= mixed >> 29;
    mixed *= UINT64_C(0xbf58476d1ce4e5b9);
    mixed ^= mixed >> 32;
    unsigned int result = (unsigned int)(mixed ^ (mixed >> 32));
    return result != 0 ? result : salt + 1u;
}

static bool feature_id_used(const BallConvexSupportManifold3D* manifold, unsigned int feature_id) {
    for (int i = 0; i < manifold->point_count; ++i)
        if (manifold->points[i].feature_id == feature_id) return true;
    return false;
}

static bool add_point(
    BallConvexSupportManifold3D* manifold,
    const BallRigidCompoundContactPoint3D* source) {
    if (manifold->point_count >= BALL_CONVEX_MANIFOLD_3D_MAX_POINTS) return false;
    unsigned int salt = 0;
    unsigned int feature_id = folded_feature_id(source->feature_key, salt);
    while (feature_id_used(manifold, feature_id) && salt < 32u)
        feature_id = folded_feature_id(source->feature_key, ++salt);
    if (feature_id_used(manifold, feature_id)) return false;
    const int index = manifold->point_count++;
    manifold->points[index] = (BallConvexManifoldPoint3D){
        .point_m = source->point_m,
        .penetration_depth_m = source->penetration_depth_m,
        .feature_id = feature_id,
    };
    manifold->points_m[index] = source->point_m;
    return true;
}

bool ball_rigid3d_compound_contacts_to_manifold(
    const BallRigidCompoundContactSet3D* contacts,
    double minimum_normal_alignment,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DCompoundManifoldAdapterResult* out_result) {
    if (contacts == NULL || out_manifold == NULL || out_result == NULL ||
        contacts->contact_count == 0 ||
        contacts->contact_count > BALL_RIGID_COMPOUND_3D_MAX_CONTACTS ||
        !isfinite(minimum_normal_alignment) || minimum_normal_alignment < -1.0 ||
        minimum_normal_alignment > 1.0) return false;

    BallConvexSupportManifold3D manifold = {0};
    BallRigid3DCompoundManifoldAdapterResult result = {
        .input_points = contacts->contact_count,
    };
    BallCollisionVec3 reference_normal;
    if (!ball_collision_geometry_vec3_normalize(
            contacts->contacts[0].normal_from_a_to_b, &reference_normal)) return false;

    size_t candidates[BALL_RIGID_COMPOUND_3D_MAX_CONTACTS];
    size_t candidate_count = 0;
    BallCollisionVec3 normal_sum = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < contacts->contact_count; ++i) {
        BallCollisionVec3 normal;
        if (!ball_collision_geometry_vec3_normalize(
                contacts->contacts[i].normal_from_a_to_b, &normal)) return false;
        if (ball_collision_geometry_vec3_dot(reference_normal, normal) <
                minimum_normal_alignment) continue;
        candidates[candidate_count++] = i;
        const double weight = fmax(contacts->contacts[i].penetration_depth_m, 1.0e-6);
        normal_sum = ball_collision_geometry_vec3_add(
            normal_sum, ball_collision_geometry_vec3_scale(normal, weight));
    }
    if (candidate_count == 0 ||
        !ball_collision_geometry_vec3_normalize(normal_sum, &manifold.normal_from_a_to_b))
        return false;
    result.aligned_points = candidate_count;
    manifold.feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK;
    manifold.reference_face_index = -1;
    manifold.incident_face_index = -1;

    bool selected[BALL_RIGID_COMPOUND_3D_MAX_CONTACTS] = {false};
    selected[0] = true;
    if (!add_point(&manifold, &contacts->contacts[candidates[0]])) return false;
    while (manifold.point_count < BALL_CONVEX_MANIFOLD_3D_MAX_POINTS &&
           (size_t)manifold.point_count < candidate_count) {
        size_t best = SIZE_MAX;
        double best_min_distance = -DBL_MAX;
        for (size_t candidate = 0; candidate < candidate_count; ++candidate) {
            if (selected[candidate]) continue;
            double min_distance = DBL_MAX;
            for (int point = 0; point < manifold.point_count; ++point) {
                const double distance = distance_squared(
                    contacts->contacts[candidates[candidate]].point_m,
                    manifold.points[point].point_m);
                if (distance < min_distance) min_distance = distance;
            }
            if (min_distance > best_min_distance + 1.0e-15 ||
                (fabs(min_distance - best_min_distance) <= 1.0e-15 &&
                 (best == SIZE_MAX ||
                  contacts->contacts[candidates[candidate]].feature_key <
                      contacts->contacts[candidates[best]].feature_key))) {
                best = candidate;
                best_min_distance = min_distance;
            }
        }
        if (best == SIZE_MAX || best_min_distance <= 1.0e-12) break;
        selected[best] = true;
        if (!add_point(&manifold, &contacts->contacts[candidates[best]])) return false;
    }

    double support_span_squared = 0.0;
    for (int i = 0; i < manifold.point_count; ++i)
        for (int j = i + 1; j < manifold.point_count; ++j)
            support_span_squared = fmax(support_span_squared,
                distance_squared(manifold.points[i].point_m, manifold.points[j].point_m));
    result.selected_points = (size_t)manifold.point_count;
    result.dropped_points = result.input_points - result.selected_points;
    result.support_span_m = sqrt(support_span_squared);
    if (!ball_convex_manifold_3d_validate(&manifold)) return false;
    *out_manifold = manifold;
    *out_result = result;
    return true;
}
