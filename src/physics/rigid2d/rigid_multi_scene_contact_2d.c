#include "physics/rigid2d/rigid_multi_scene_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/collision2d/collision_geometry_2d.h"
#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include <math.h>
#include <string.h>

bool ball_rigid_multi_scene_shape_vertices(
    const BallCollisionShape2D* shape,
    BallCollisionVec2* out_vertices,
    int capacity,
    int* out_vertex_count) {
    if (shape == NULL || out_vertices == NULL || out_vertex_count == NULL || capacity <= 0) {
        return false;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_BOX: {
            if (capacity < 4) {
                return false;
            }
            const double half_width = shape->data.box.half_width_m;
            const double half_height = shape->data.box.half_height_m;
            out_vertices[0] = ball_collision_vec2(-half_width, -half_height);
            out_vertices[1] = ball_collision_vec2(half_width, -half_height);
            out_vertices[2] = ball_collision_vec2(half_width, half_height);
            out_vertices[3] = ball_collision_vec2(-half_width, half_height);
            *out_vertex_count = 4;
            return true;
        }

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            if (capacity < shape->data.polygon.vertex_count) {
                return false;
            }
            for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
                out_vertices[i] = shape->data.polygon.vertices[i];
            }
            *out_vertex_count = shape->data.polygon.vertex_count;
            return true;

        case BALL_COLLISION_SHAPE_CIRCLE:
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

static bool ball_rigid_multi_scene_store_contact(
    BallRigidMultiSceneContactCensus2D* census,
    int pair_index,
    int body_a_index,
    int body_b_index,
    int part_a_index,
    int part_b_index,
    BallContactManifold2D contact) {
    if (census == NULL ||
        body_a_index < 0 ||
        body_b_index < 0 ||
        body_a_index >= census->descriptor.body_count ||
        body_b_index >= census->descriptor.body_count ||
        census->contact_count < 0 ||
        census->contact_count >= BALL_RIGID_MULTI_SCENE_MAX_CONTACTS ||
        !ball_contact_manifold_validate(&contact)) {
        return false;
    }

    BallRigidMultiSceneContactRecord2D* record = &census->contacts[census->contact_count];
    record->pair_index = pair_index;
    record->body_a_index = body_a_index;
    record->body_b_index = body_b_index;
    record->part_a_index = part_a_index;
    record->part_b_index = part_b_index;
    record->body_a_role = census->descriptor.bodies[body_a_index].role;
    record->body_b_role = census->descriptor.bodies[body_b_index].role;
    record->contact = contact;
    ++census->contact_count;

    if (part_a_index >= 0 || part_b_index >= 0) {
        ++census->generated_compound_contact_count;
    } else {
        ++census->control_contact_count;
    }
    return true;
}

static bool ball_rigid_multi_scene_contact_shapes(
    const BallRigidMultiSceneBodyDescriptor2D* body_a,
    const BallCollisionShape2D* shape_a,
    const BallRigidMultiSceneBodyDescriptor2D* body_b,
    const BallCollisionShape2D* shape_b,
    BallContactManifold2D* out_contact,
    int* out_count) {
    BallCollisionVec2 vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
    BallCollisionVec2 vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count_a = 0;
    int vertex_count_b = 0;

    if (body_a == NULL ||
        body_b == NULL ||
        shape_a == NULL ||
        shape_b == NULL ||
        out_contact == NULL ||
        out_count == NULL ||
        !ball_rigid_multi_scene_shape_vertices(
            shape_a,
            vertices_a,
            BALL_COLLISION_MAX_POLYGON_VERTICES,
            &vertex_count_a) ||
        !ball_rigid_multi_scene_shape_vertices(
            shape_b,
            vertices_b,
            BALL_COLLISION_MAX_POLYGON_VERTICES,
            &vertex_count_b)) {
        return false;
    }

    const BallCollisionVec2 shape_a_position = ball_collision_geometry_transform_point(
        shape_a->offset_m,
        body_a->position_m,
        body_a->angle_rad);
    const BallCollisionVec2 shape_b_position = ball_collision_geometry_transform_point(
        shape_b->offset_m,
        body_b->position_m,
        body_b->angle_rad);
    *out_count = ball_contact_convex_polygon_polygon(
        body_a->body_id,
        body_b->body_id,
        vertices_a,
        vertex_count_a,
        shape_a_position,
        body_a->angle_rad,
        vertices_b,
        vertex_count_b,
        shape_b_position,
        body_b->angle_rad,
        out_contact);
    return *out_count >= 0;
}

bool ball_rigid_multi_scene_contact_body_pair(
    BallRigidMultiSceneContactCensus2D* census,
    int pair_index,
    int body_a_index,
    int body_b_index) {
    const BallRigidMultiSceneBodyDescriptor2D* body_a = &census->descriptor.bodies[body_a_index];
    const BallRigidMultiSceneBodyDescriptor2D* body_b = &census->descriptor.bodies[body_b_index];
    const bool a_compound = ball_rigid_multi_scene_body_is_generated_compound(body_a);
    const bool b_compound = ball_rigid_multi_scene_body_is_generated_compound(body_b);

    if (a_compound || b_compound) {
        BallCollisionCompoundShape2D compound_a;
        BallCollisionCompoundShape2D compound_b;
        BallCollisionShape2D shape_a;
        BallCollisionShape2D shape_b;
        const int part_count_a = a_compound ? 0 : 1;
        const int part_count_b = b_compound ? 0 : 1;

        if ((a_compound && !ball_rigid_multi_scene_compound_shape(body_a, &compound_a)) ||
            (b_compound && !ball_rigid_multi_scene_compound_shape(body_b, &compound_b)) ||
            (!a_compound && !ball_rigid_multi_scene_body_shape(body_a, &shape_a)) ||
            (!b_compound && !ball_rigid_multi_scene_body_shape(body_b, &shape_b))) {
            return false;
        }

        const int count_a = a_compound ? compound_a.part_count : part_count_a;
        const int count_b = b_compound ? compound_b.part_count : part_count_b;
        for (int part_a = 0; part_a < count_a; ++part_a) {
            const BallCollisionShape2D* contact_shape_a =
                a_compound ? &compound_a.parts[part_a].shape : &shape_a;
            for (int part_b = 0; part_b < count_b; ++part_b) {
                const BallCollisionShape2D* contact_shape_b =
                    b_compound ? &compound_b.parts[part_b].shape : &shape_b;
                BallContactManifold2D contact = ball_contact_manifold_zero();
                int contact_count = 0;
                if (!ball_rigid_multi_scene_contact_shapes(
                        body_a,
                        contact_shape_a,
                        body_b,
                        contact_shape_b,
                        &contact,
                        &contact_count)) {
                    return false;
                }
                if (contact_count > 0 &&
                    !ball_rigid_multi_scene_store_contact(
                        census,
                        pair_index,
                        body_a_index,
                        body_b_index,
                        a_compound ? part_a : -1,
                        b_compound ? part_b : -1,
                        contact)) {
                    return false;
                }
            }
        }
        return true;
    }

    BallCollisionShape2D shape_a;
    BallCollisionShape2D shape_b;
    BallContactManifold2D contact = ball_contact_manifold_zero();
    int contact_count = 0;
    if (!ball_rigid_multi_scene_body_shape(body_a, &shape_a) ||
        !ball_rigid_multi_scene_body_shape(body_b, &shape_b) ||
        !ball_rigid_multi_scene_contact_shapes(body_a, &shape_a, body_b, &shape_b, &contact, &contact_count)) {
        return false;
    }
    if (contact_count > 0 &&
        !ball_rigid_multi_scene_store_contact(
            census,
            pair_index,
            body_a_index,
            body_b_index,
            -1,
            -1,
            contact)) {
        return false;
    }
    return true;
}

static bool ball_rigid_multi_scene_contact_census_init_all_pairs(
    const char* set_name,
    BallRigidMultiSceneContactCensus2D* out_census) {
    if (out_census == NULL) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census = {0};
    if (!ball_rigid_multi_scene_descriptor_summary_init(set_name, &census.descriptor)) {
        return false;
    }

    int pair_index = 0;
    for (int body_a_index = 0; body_a_index < census.descriptor.body_count; ++body_a_index) {
        for (int body_b_index = body_a_index + 1; body_b_index < census.descriptor.body_count; ++body_b_index) {
            if (!ball_rigid_multi_scene_contact_body_pair(
                    &census,
                    pair_index,
                    body_a_index,
                    body_b_index)) {
                return false;
            }
            ++pair_index;
        }
    }
    census.pair_count = pair_index;

    *out_census = census;
    return true;
}

static bool ball_rigid_multi_scene_contact_census_init_from_filtered_candidates(
    const char* set_name,
    BallRigidMultiSceneContactCensus2D* out_census) {
    if (out_census == NULL) {
        return false;
    }

    BallRigidMultiSceneFilteredCandidateSummary2D candidates;
    if (!ball_rigid_multi_scene_filtered_candidate_summary_init(set_name, &candidates) ||
        candidates.candidate_count < 0 ||
        candidates.rejected_pair_count < 0 ||
        candidates.oracle_pair_count < 0 ||
        candidates.candidate_count > BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES ||
        candidates.rejected_pair_count > BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES ||
        candidates.candidate_count + candidates.rejected_pair_count != candidates.oracle_pair_count ||
        candidates.lost_contact_count != 0) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census = {0};
    census.descriptor = candidates.descriptor;
    census.pair_count = candidates.oracle_pair_count;

    for (int i = 0; i < candidates.candidate_count; ++i) {
        const BallRigidMultiSceneFilteredCandidateRecord2D* candidate = &candidates.candidates[i];
        if (candidate->candidate_index != i ||
            candidate->source_pair_index < 0 ||
            candidate->source_pair_index >= candidates.oracle_pair_count ||
            (i > 0 && candidate->source_pair_index <= candidates.candidates[i - 1].source_pair_index) ||
            candidate->body_a_index < 0 ||
            candidate->body_b_index <= candidate->body_a_index ||
            candidate->body_b_index >= candidates.descriptor.body_count ||
            !candidate->response_deferred ||
            !ball_rigid_multi_scene_contact_body_pair(
                &census,
                candidate->source_pair_index,
                candidate->body_a_index,
                candidate->body_b_index)) {
            return false;
        }
    }

    *out_census = census;
    return true;
}

bool ball_rigid_multi_scene_contact_census_init(
    const char* set_name,
    BallRigidMultiSceneContactCensus2D* out_census) {
    return ball_rigid_multi_scene_contact_census_init_from_filtered_candidates(set_name, out_census);
}

static bool ball_rigid_multi_scene_pair_has_contact(
    const BallRigidMultiSceneContactCensus2D* census,
    int pair_index) {
    if (census == NULL || pair_index < 0) {
        return false;
    }
    for (int i = 0; i < census->contact_count; ++i) {
        if (census->contacts[i].pair_index == pair_index) {
            return true;
        }
    }
    return false;
}

bool ball_rigid_multi_scene_pair_candidate_summary_init(
    const char* set_name,
    BallRigidMultiScenePairCandidateSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census;
    if (!ball_rigid_multi_scene_contact_census_init_all_pairs(set_name, &census)) {
        return false;
    }

    BallRigidMultiScenePairCandidateSummary2D summary = {0};
    summary.descriptor = census.descriptor;

    int pair_index = 0;
    for (int body_a_index = 0; body_a_index < summary.descriptor.body_count; ++body_a_index) {
        for (int body_b_index = body_a_index + 1; body_b_index < summary.descriptor.body_count; ++body_b_index) {
            if (pair_index >= BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES) {
                return false;
            }

            const BallRigidMultiSceneBodyDescriptor2D* body_a = &summary.descriptor.bodies[body_a_index];
            const BallRigidMultiSceneBodyDescriptor2D* body_b = &summary.descriptor.bodies[body_b_index];
            const bool contact_present = ball_rigid_multi_scene_pair_has_contact(&census, pair_index);
            BallRigidMultiScenePairCandidateRecord2D* record = &summary.pairs[pair_index];
            record->pair_index = pair_index;
            record->body_a_index = body_a_index;
            record->body_b_index = body_b_index;
            record->body_a_id = body_a->body_id;
            record->body_b_id = body_b->body_id;
            record->body_a_role = body_a->role;
            record->body_b_role = body_b->role;
            record->body_a_shape_family = body_a->shape_family;
            record->body_b_shape_family = body_b->shape_family;
            record->broadphase_candidate = true;
            record->contact_present = contact_present;
            record->response_deferred = true;

            ++summary.broadphase_candidate_count;
            if (contact_present) {
                ++summary.contact_candidate_count;
            } else {
                ++summary.no_contact_candidate_count;
            }
            ++summary.response_deferred_count;
            ++pair_index;
        }
    }
    summary.pair_count = pair_index;

    *out_summary = summary;
    return true;
}

static bool ball_rigid_multi_scene_aabb_valid(BallCollisionAabb2D aabb) {
    return isfinite(aabb.min_x) &&
           isfinite(aabb.min_y) &&
           isfinite(aabb.max_x) &&
           isfinite(aabb.max_y) &&
           aabb.min_x <= aabb.max_x &&
           aabb.min_y <= aabb.max_y;
}

static bool ball_rigid_multi_scene_body_world_aabb(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionAabb2D* out_aabb) {
    if (body == NULL ||
        out_aabb == NULL ||
        !isfinite(body->position_m.x) ||
        !isfinite(body->position_m.y) ||
        !isfinite(body->angle_rad) ||
        fabs(body->angle_rad) > 0.0000001 ||
        !ball_rigid_multi_scene_aabb_valid(body->local_aabb)) {
        return false;
    }

    *out_aabb = (BallCollisionAabb2D){
        .min_x = body->local_aabb.min_x + body->position_m.x,
        .min_y = body->local_aabb.min_y + body->position_m.y,
        .max_x = body->local_aabb.max_x + body->position_m.x,
        .max_y = body->local_aabb.max_y + body->position_m.y,
    };
    return ball_rigid_multi_scene_aabb_valid(*out_aabb);
}

bool ball_rigid_multi_scene_body_world_aabb_for_pose(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionAabb2D* out_aabb) {
    if (body == NULL ||
        out_aabb == NULL ||
        !isfinite(body->position_m.x) ||
        !isfinite(body->position_m.y) ||
        !isfinite(body->angle_rad) ||
        !ball_rigid_multi_scene_aabb_valid(body->local_aabb)) {
        return false;
    }

    const BallCollisionVec2 corners[4] = {
        ball_collision_vec2(body->local_aabb.min_x, body->local_aabb.min_y),
        ball_collision_vec2(body->local_aabb.max_x, body->local_aabb.min_y),
        ball_collision_vec2(body->local_aabb.max_x, body->local_aabb.max_y),
        ball_collision_vec2(body->local_aabb.min_x, body->local_aabb.max_y),
    };
    BallCollisionAabb2D aabb = {0};
    for (int i = 0; i < 4; ++i) {
        const BallCollisionVec2 world_corner =
            ball_collision_geometry_transform_point(corners[i], body->position_m, body->angle_rad);
        if (!isfinite(world_corner.x) || !isfinite(world_corner.y)) {
            return false;
        }
        if (i == 0) {
            aabb.min_x = world_corner.x;
            aabb.max_x = world_corner.x;
            aabb.min_y = world_corner.y;
            aabb.max_y = world_corner.y;
        } else {
            if (world_corner.x < aabb.min_x) {
                aabb.min_x = world_corner.x;
            }
            if (world_corner.x > aabb.max_x) {
                aabb.max_x = world_corner.x;
            }
            if (world_corner.y < aabb.min_y) {
                aabb.min_y = world_corner.y;
            }
            if (world_corner.y > aabb.max_y) {
                aabb.max_y = world_corner.y;
            }
        }
    }
    if (!ball_rigid_multi_scene_aabb_valid(aabb)) {
        return false;
    }

    *out_aabb = aabb;
    return true;
}

bool ball_rigid_multi_scene_aabb_overlap(BallCollisionAabb2D a, BallCollisionAabb2D b) {
    return ball_rigid_multi_scene_aabb_valid(a) &&
           ball_rigid_multi_scene_aabb_valid(b) &&
           a.min_x <= b.max_x &&
           a.max_x >= b.min_x &&
           a.min_y <= b.max_y &&
           a.max_y >= b.min_y;
}

bool ball_rigid_multi_scene_broadphase_filter_review_init(
    const char* set_name,
    BallRigidMultiSceneBroadphaseFilterReview2D* out_review) {
    if (out_review == NULL) {
        return false;
    }

    BallRigidMultiSceneContactCensus2D census;
    if (!ball_rigid_multi_scene_contact_census_init_all_pairs(set_name, &census)) {
        return false;
    }

    BallRigidMultiSceneBroadphaseFilterReview2D review = {0};
    review.descriptor = census.descriptor;

    int pair_index = 0;
    for (int body_a_index = 0; body_a_index < review.descriptor.body_count; ++body_a_index) {
        for (int body_b_index = body_a_index + 1; body_b_index < review.descriptor.body_count; ++body_b_index) {
            if (pair_index >= BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES) {
                return false;
            }

            const BallRigidMultiSceneBodyDescriptor2D* body_a = &review.descriptor.bodies[body_a_index];
            const BallRigidMultiSceneBodyDescriptor2D* body_b = &review.descriptor.bodies[body_b_index];
            const bool contact_present = ball_rigid_multi_scene_pair_has_contact(&census, pair_index);
            BallRigidMultiSceneBroadphaseFilterRecord2D* record = &review.pairs[pair_index];

            record->pair_index = pair_index;
            record->body_a_index = body_a_index;
            record->body_b_index = body_b_index;
            record->body_a_id = body_a->body_id;
            record->body_b_id = body_b->body_id;
            record->body_a_role = body_a->role;
            record->body_b_role = body_b->role;
            record->body_a_shape_family = body_a->shape_family;
            record->body_b_shape_family = body_b->shape_family;
            if (!ball_rigid_multi_scene_body_world_aabb(body_a, &record->body_a_world_aabb) ||
                !ball_rigid_multi_scene_body_world_aabb(body_b, &record->body_b_world_aabb)) {
                return false;
            }
            record->aabb_overlap = ball_rigid_multi_scene_aabb_overlap(
                record->body_a_world_aabb,
                record->body_b_world_aabb);
            record->contact_present = contact_present;
            record->lost_contact = contact_present && !record->aabb_overlap;
            record->response_deferred = true;
            record->classification = record->aabb_overlap ? "kept" : "rejected";

            if (record->aabb_overlap) {
                ++review.broadphase_candidate_count;
            } else {
                ++review.broadphase_rejected_count;
            }
            if (record->contact_present) {
                ++review.contact_candidate_count;
            }
            if (record->lost_contact) {
                ++review.lost_contact_count;
            }
            ++review.response_deferred_count;
            ++pair_index;
        }
    }
    review.pair_count = pair_index;

    *out_review = review;
    return true;
}

bool ball_rigid_multi_scene_filtered_candidate_summary_init(
    const char* set_name,
    BallRigidMultiSceneFilteredCandidateSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    BallRigidMultiSceneBroadphaseFilterReview2D review;
    if (!ball_rigid_multi_scene_broadphase_filter_review_init(set_name, &review)) {
        return false;
    }

    BallRigidMultiSceneFilteredCandidateSummary2D summary = {0};
    summary.descriptor = review.descriptor;
    summary.oracle_pair_count = review.pair_count;
    summary.rejected_pair_count = review.broadphase_rejected_count;
    summary.lost_contact_count = review.lost_contact_count;

    for (int i = 0; i < review.pair_count; ++i) {
        const BallRigidMultiSceneBroadphaseFilterRecord2D* source = &review.pairs[i];
        if (source->aabb_overlap) {
            if (summary.candidate_count >= BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES) {
                return false;
            }

            BallRigidMultiSceneFilteredCandidateRecord2D* candidate =
                &summary.candidates[summary.candidate_count];
            candidate->candidate_index = summary.candidate_count;
            candidate->source_pair_index = source->pair_index;
            candidate->body_a_index = source->body_a_index;
            candidate->body_b_index = source->body_b_index;
            candidate->body_a_id = source->body_a_id;
            candidate->body_b_id = source->body_b_id;
            candidate->body_a_role = source->body_a_role;
            candidate->body_b_role = source->body_b_role;
            candidate->body_a_shape_family = source->body_a_shape_family;
            candidate->body_b_shape_family = source->body_b_shape_family;
            candidate->body_a_world_aabb = source->body_a_world_aabb;
            candidate->body_b_world_aabb = source->body_b_world_aabb;
            candidate->contact_present = source->contact_present;
            candidate->response_deferred = true;

            if (candidate->contact_present) {
                ++summary.contact_candidate_count;
            }
            ++summary.response_deferred_count;
            ++summary.candidate_count;
        } else {
            const int rejected_index = i - summary.candidate_count;
            if (rejected_index < 0 || rejected_index >= BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES) {
                return false;
            }
            summary.rejected_pair_indexes[rejected_index] = source->pair_index;
        }
    }

    *out_summary = summary;
    return true;
}

static bool ball_rigid_multi_scene_vec_near(BallCollisionVec2 a, BallCollisionVec2 b) {
    return fabs(a.x - b.x) <= 0.0000001 && fabs(a.y - b.y) <= 0.0000001;
}

static bool ball_rigid_multi_scene_contact_records_match(
    const BallRigidMultiSceneContactRecord2D* a,
    const BallRigidMultiSceneContactRecord2D* b) {
    if (a == NULL || b == NULL) {
        return false;
    }
    if (a->pair_index != b->pair_index ||
        a->body_a_index != b->body_a_index ||
        a->body_b_index != b->body_b_index ||
        a->part_a_index != b->part_a_index ||
        a->part_b_index != b->part_b_index ||
        strcmp(a->body_a_role, b->body_a_role) != 0 ||
        strcmp(a->body_b_role, b->body_b_role) != 0 ||
        a->contact.body_a_id != b->contact.body_a_id ||
        a->contact.body_b_id != b->contact.body_b_id ||
        a->contact.shape_a_kind != b->contact.shape_a_kind ||
        a->contact.shape_b_kind != b->contact.shape_b_kind ||
        !ball_rigid_multi_scene_vec_near(a->contact.normal_from_a_to_b, b->contact.normal_from_a_to_b) ||
        fabs(a->contact.penetration_depth_m - b->contact.penetration_depth_m) > 0.0000001 ||
        a->contact.contact_point_count != b->contact.contact_point_count) {
        return false;
    }
    for (int i = 0; i < a->contact.contact_point_count; ++i) {
        if (!ball_rigid_multi_scene_vec_near(a->contact.contact_points_m[i], b->contact.contact_points_m[i])) {
            return false;
        }
    }
    return true;
}

static bool ball_rigid_multi_scene_contact_census_matches(
    const BallRigidMultiSceneContactCensus2D* a,
    const BallRigidMultiSceneContactCensus2D* b) {
    if (a == NULL ||
        b == NULL ||
        a->pair_count != b->pair_count ||
        a->contact_count != b->contact_count ||
        a->generated_compound_contact_count != b->generated_compound_contact_count ||
        a->control_contact_count != b->control_contact_count) {
        return false;
    }
    for (int i = 0; i < a->contact_count; ++i) {
        if (!ball_rigid_multi_scene_contact_records_match(&a->contacts[i], &b->contacts[i])) {
            return false;
        }
    }
    return true;
}

bool ball_rigid_multi_scene_filtered_contact_census_init(
    const char* set_name,
    BallRigidMultiSceneFilteredContactCensus2D* out_census) {
    if (out_census == NULL) {
        return false;
    }

    BallRigidMultiSceneFilteredCandidateSummary2D candidates;
    BallRigidMultiSceneContactCensus2D oracle;
    if (!ball_rigid_multi_scene_filtered_candidate_summary_init(set_name, &candidates) ||
        !ball_rigid_multi_scene_contact_census_init_all_pairs(set_name, &oracle)) {
        return false;
    }

    BallRigidMultiSceneFilteredContactCensus2D filtered = {0};
    filtered.census.descriptor = candidates.descriptor;
    filtered.census.pair_count = candidates.oracle_pair_count;
    filtered.oracle_pair_count = candidates.oracle_pair_count;
    filtered.filtered_pair_count = candidates.candidate_count;
    filtered.skipped_pair_count = candidates.rejected_pair_count;

    for (int i = 0; i < candidates.candidate_count; ++i) {
        const BallRigidMultiSceneFilteredCandidateRecord2D* candidate = &candidates.candidates[i];
        filtered.filtered_source_pair_indexes[i] = candidate->source_pair_index;
        if (!ball_rigid_multi_scene_contact_body_pair(
                &filtered.census,
                candidate->source_pair_index,
                candidate->body_a_index,
                candidate->body_b_index)) {
            return false;
        }
    }
    for (int i = 0; i < candidates.rejected_pair_count; ++i) {
        filtered.skipped_pair_indexes[i] = candidates.rejected_pair_indexes[i];
    }

    filtered.contact_count = filtered.census.contact_count;
    filtered.generated_compound_contact_count = filtered.census.generated_compound_contact_count;
    filtered.control_contact_count = filtered.census.control_contact_count;
    filtered.all_pairs_parity = ball_rigid_multi_scene_contact_census_matches(&filtered.census, &oracle);

    *out_census = filtered;
    return true;
}
