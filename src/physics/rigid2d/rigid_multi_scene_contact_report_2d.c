#include "physics/rigid2d/rigid_multi_scene_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include <math.h>
#include <string.h>

static bool ball_rigid_multi_scene_report_aabb_valid(BallCollisionAabb2D aabb) {
    return isfinite(aabb.min_x) &&
           isfinite(aabb.min_y) &&
           isfinite(aabb.max_x) &&
           isfinite(aabb.max_y) &&
           aabb.min_x <= aabb.max_x &&
           aabb.min_y <= aabb.max_y;
}

static bool ball_rigid_multi_scene_report_aabb_overlap(BallCollisionAabb2D a, BallCollisionAabb2D b) {
    return ball_rigid_multi_scene_report_aabb_valid(a) &&
           ball_rigid_multi_scene_report_aabb_valid(b) &&
           a.min_x <= b.max_x &&
           a.max_x >= b.min_x &&
           a.min_y <= b.max_y &&
           a.max_y >= b.min_y;
}

bool ball_rigid_multi_scene_contact_census_write_summary(
    const BallRigidMultiSceneContactCensus2D* census,
    char* buffer,
    size_t buffer_size) {
    if (census == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&census->descriptor.expectation) ||
        census->descriptor.body_count != 5 ||
        census->pair_count != 10 ||
        census->contact_count < 0 ||
        census->contact_count > BALL_RIGID_MULTI_SCENE_MAX_CONTACTS ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_contact_census set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d contacts=%d generated_compound_contacts=%d control_contacts=%d\n",
            census->descriptor.expectation.set_name,
            census->descriptor.expectation.scene_name,
            census->descriptor.expectation.expectation_profile,
            census->descriptor.body_count,
            census->pair_count,
            census->contact_count,
            census->generated_compound_contact_count,
            census->control_contact_count)) {
        return false;
    }

    for (int i = 0; i < census->contact_count; ++i) {
        char contact_summary[512];
        const BallRigidMultiSceneContactRecord2D* record = &census->contacts[i];
        if (!ball_contact_manifold_write_summary(&record->contact, contact_summary, sizeof(contact_summary)) ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_contact[%d]=pair=%d body_a_index=%d body_a_role=%s part_a=%d body_b_index=%d body_b_role=%s part_b=%d %s\n",
                i,
                record->pair_index,
                record->body_a_index,
                record->body_a_role,
                record->part_a_index,
                record->body_b_index,
                record->body_b_role,
                record->part_b_index,
                contact_summary)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_contact_scope response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged runtime_behavior=contact_census_only");
}

bool ball_rigid_multi_scene_pair_candidate_write_summary(
    const BallRigidMultiScenePairCandidateSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&summary->descriptor.expectation) ||
        summary->descriptor.body_count != 5 ||
        summary->pair_count != 10 ||
        summary->pair_count > BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES ||
        summary->broadphase_candidate_count != summary->pair_count ||
        summary->contact_candidate_count + summary->no_contact_candidate_count != summary->pair_count ||
        summary->response_deferred_count != summary->pair_count ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_pair_candidates set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d broadphase_candidates=%d contact_candidates=%d no_contact_candidates=%d response_deferred=%d\n",
            summary->descriptor.expectation.set_name,
            summary->descriptor.expectation.scene_name,
            summary->descriptor.expectation.expectation_profile,
            summary->descriptor.body_count,
            summary->pair_count,
            summary->broadphase_candidate_count,
            summary->contact_candidate_count,
            summary->no_contact_candidate_count,
            summary->response_deferred_count)) {
        return false;
    }

    for (int i = 0; i < summary->pair_count; ++i) {
        const BallRigidMultiScenePairCandidateRecord2D* record = &summary->pairs[i];
        if (record->pair_index != i ||
            record->body_a_index < 0 ||
            record->body_b_index <= record->body_a_index ||
            record->body_b_index >= summary->descriptor.body_count ||
            !record->broadphase_candidate ||
            !record->response_deferred ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_pair[%d]=pair=%d body_a_index=%d body_a_id=%d body_a_role=%s body_a_shape=%s body_b_index=%d body_b_id=%d body_b_role=%s body_b_shape=%s broadphase_candidate=%d contact_present=%d response=deferred\n",
                i,
                record->pair_index,
                record->body_a_index,
                record->body_a_id,
                record->body_a_role,
                record->body_a_shape_family,
                record->body_b_index,
                record->body_b_id,
                record->body_b_role,
                record->body_b_shape_family,
                record->broadphase_candidate ? 1 : 0,
                record->contact_present ? 1 : 0)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_pair_candidate_scope contacts=summary_only response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged broadphase=all_pairs_no_spatial_acceleration runtime_behavior=pair_candidate_summary_only");
}

bool ball_rigid_multi_scene_broadphase_filter_review_write_summary(
    const BallRigidMultiSceneBroadphaseFilterReview2D* review,
    char* buffer,
    size_t buffer_size) {
    if (review == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&review->descriptor.expectation) ||
        review->descriptor.body_count != 5 ||
        review->pair_count != 10 ||
        review->pair_count > BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES ||
        review->broadphase_candidate_count + review->broadphase_rejected_count != review->pair_count ||
        review->contact_candidate_count != 2 ||
        review->lost_contact_count != 0 ||
        review->response_deferred_count != review->pair_count ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_broadphase_filter set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d broadphase_candidates=%d broadphase_rejected=%d contact_candidates=%d lost_contacts=%d response_deferred=%d\n",
            review->descriptor.expectation.set_name,
            review->descriptor.expectation.scene_name,
            review->descriptor.expectation.expectation_profile,
            review->descriptor.body_count,
            review->pair_count,
            review->broadphase_candidate_count,
            review->broadphase_rejected_count,
            review->contact_candidate_count,
            review->lost_contact_count,
            review->response_deferred_count)) {
        return false;
    }

    int candidate_count = 0;
    int rejected_count = 0;
    int contact_count = 0;
    int lost_count = 0;
    for (int i = 0; i < review->pair_count; ++i) {
        const BallRigidMultiSceneBroadphaseFilterRecord2D* record = &review->pairs[i];
        if (record->pair_index != i ||
            record->body_a_index < 0 ||
            record->body_b_index <= record->body_a_index ||
            record->body_b_index >= review->descriptor.body_count ||
            !ball_rigid_multi_scene_report_aabb_valid(record->body_a_world_aabb) ||
            !ball_rigid_multi_scene_report_aabb_valid(record->body_b_world_aabb) ||
            record->aabb_overlap != ball_rigid_multi_scene_report_aabb_overlap(
                record->body_a_world_aabb,
                record->body_b_world_aabb) ||
            record->lost_contact != (record->contact_present && !record->aabb_overlap) ||
            !record->response_deferred ||
            record->classification == NULL ||
            strcmp(record->classification, record->aabb_overlap ? "kept" : "rejected") != 0 ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_broadphase_pair[%d]=pair=%d body_a_index=%d body_a_id=%d body_a_role=%s body_a_shape=%s body_a_world_aabb=(%.3f,%.3f)-(%.3f,%.3f)m body_b_index=%d body_b_id=%d body_b_role=%s body_b_shape=%s body_b_world_aabb=(%.3f,%.3f)-(%.3f,%.3f)m aabb_overlap=%d contact_present=%d lost_contact=%d classification=%s response=deferred\n",
                i,
                record->pair_index,
                record->body_a_index,
                record->body_a_id,
                record->body_a_role,
                record->body_a_shape_family,
                record->body_a_world_aabb.min_x,
                record->body_a_world_aabb.min_y,
                record->body_a_world_aabb.max_x,
                record->body_a_world_aabb.max_y,
                record->body_b_index,
                record->body_b_id,
                record->body_b_role,
                record->body_b_shape_family,
                record->body_b_world_aabb.min_x,
                record->body_b_world_aabb.min_y,
                record->body_b_world_aabb.max_x,
                record->body_b_world_aabb.max_y,
                record->aabb_overlap ? 1 : 0,
                record->contact_present ? 1 : 0,
                record->lost_contact ? 1 : 0,
                record->classification)) {
            return false;
        }

        if (record->aabb_overlap) {
            ++candidate_count;
        } else {
            ++rejected_count;
        }
        if (record->contact_present) {
            ++contact_count;
        }
        if (record->lost_contact) {
            ++lost_count;
        }
    }

    if (candidate_count != review->broadphase_candidate_count ||
        rejected_count != review->broadphase_rejected_count ||
        contact_count != review->contact_candidate_count ||
        lost_count != review->lost_contact_count) {
        return false;
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_broadphase_filter_scope contacts=summary_only all_pairs_oracle=unchanged response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred broadphase=aabb_review_only runtime_behavior=review_summary_only");
}

bool ball_rigid_multi_scene_filtered_candidate_write_summary(
    const BallRigidMultiSceneFilteredCandidateSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&summary->descriptor.expectation) ||
        summary->descriptor.body_count != 5 ||
        summary->oracle_pair_count != 10 ||
        summary->candidate_count != 2 ||
        summary->rejected_pair_count != 8 ||
        summary->candidate_count + summary->rejected_pair_count != summary->oracle_pair_count ||
        summary->contact_candidate_count != 2 ||
        summary->lost_contact_count != 0 ||
        summary->response_deferred_count != summary->candidate_count ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_filtered_candidates set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d filtered_candidates=%d rejected_pairs=%d contact_candidates=%d lost_contacts=%d response_deferred=%d\n",
            summary->descriptor.expectation.set_name,
            summary->descriptor.expectation.scene_name,
            summary->descriptor.expectation.expectation_profile,
            summary->descriptor.body_count,
            summary->oracle_pair_count,
            summary->candidate_count,
            summary->rejected_pair_count,
            summary->contact_candidate_count,
            summary->lost_contact_count,
            summary->response_deferred_count)) {
        return false;
    }

    int contact_count = 0;
    for (int i = 0; i < summary->candidate_count; ++i) {
        const BallRigidMultiSceneFilteredCandidateRecord2D* candidate = &summary->candidates[i];
        if (candidate->candidate_index != i ||
            candidate->source_pair_index < 0 ||
            candidate->source_pair_index >= summary->oracle_pair_count ||
            (i > 0 && candidate->source_pair_index <= summary->candidates[i - 1].source_pair_index) ||
            candidate->body_a_index < 0 ||
            candidate->body_b_index <= candidate->body_a_index ||
            candidate->body_b_index >= summary->descriptor.body_count ||
            !ball_rigid_multi_scene_report_aabb_valid(candidate->body_a_world_aabb) ||
            !ball_rigid_multi_scene_report_aabb_valid(candidate->body_b_world_aabb) ||
            !ball_rigid_multi_scene_report_aabb_overlap(candidate->body_a_world_aabb, candidate->body_b_world_aabb) ||
            !candidate->response_deferred ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_filtered_candidate[%d]=candidate=%d source_pair=%d body_a_index=%d body_a_id=%d body_a_role=%s body_a_shape=%s body_a_world_aabb=(%.3f,%.3f)-(%.3f,%.3f)m body_b_index=%d body_b_id=%d body_b_role=%s body_b_shape=%s body_b_world_aabb=(%.3f,%.3f)-(%.3f,%.3f)m contact_present=%d response=deferred\n",
                i,
                candidate->candidate_index,
                candidate->source_pair_index,
                candidate->body_a_index,
                candidate->body_a_id,
                candidate->body_a_role,
                candidate->body_a_shape_family,
                candidate->body_a_world_aabb.min_x,
                candidate->body_a_world_aabb.min_y,
                candidate->body_a_world_aabb.max_x,
                candidate->body_a_world_aabb.max_y,
                candidate->body_b_index,
                candidate->body_b_id,
                candidate->body_b_role,
                candidate->body_b_shape_family,
                candidate->body_b_world_aabb.min_x,
                candidate->body_b_world_aabb.min_y,
                candidate->body_b_world_aabb.max_x,
                candidate->body_b_world_aabb.max_y,
                candidate->contact_present ? 1 : 0)) {
            return false;
        }
        if (candidate->contact_present) {
            ++contact_count;
        }
    }

    if (contact_count != summary->contact_candidate_count ||
        !ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_filtered_rejected_pairs count=%d",
            summary->rejected_pair_count)) {
        return false;
    }

    for (int i = 0; i < summary->rejected_pair_count; ++i) {
        const int rejected_pair_index = summary->rejected_pair_indexes[i];
        if (rejected_pair_index < 0 ||
            rejected_pair_index >= summary->oracle_pair_count ||
            (i > 0 && rejected_pair_index <= summary->rejected_pair_indexes[i - 1])) {
            return false;
        }
        for (int candidate_index = 0; candidate_index < summary->candidate_count; ++candidate_index) {
            if (rejected_pair_index == summary->candidates[candidate_index].source_pair_index) {
                return false;
            }
        }
        if (!ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                " pair[%d]=%d",
                i,
                rejected_pair_index)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "\nmulti_scene_filtered_candidate_scope contacts=summary_only all_pairs_oracle=unchanged response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred broadphase=filtered_candidate_scaffold runtime_behavior=filtered_candidate_summary_only");
}

bool ball_rigid_multi_scene_filtered_contact_census_write_summary(
    const BallRigidMultiSceneFilteredContactCensus2D* census,
    char* buffer,
    size_t buffer_size) {
    if (census == NULL ||
        !ball_rigid_agent_scene_expectation_validate(&census->census.descriptor.expectation) ||
        census->census.descriptor.body_count != 5 ||
        census->oracle_pair_count != 10 ||
        census->census.pair_count != census->oracle_pair_count ||
        census->filtered_pair_count != 2 ||
        census->skipped_pair_count != 8 ||
        census->filtered_pair_count + census->skipped_pair_count != census->oracle_pair_count ||
        census->contact_count != census->census.contact_count ||
        census->generated_compound_contact_count != census->census.generated_compound_contact_count ||
        census->control_contact_count != census->census.control_contact_count ||
        census->contact_count != 2 ||
        census->generated_compound_contact_count != 2 ||
        census->control_contact_count != 0 ||
        !census->all_pairs_parity ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_filtered_contact_census set=%s scene=%s profile=%s dynamic_bodies=%d ordered_pairs=%d filtered_pairs=%d skipped_pairs=%d contacts=%d generated_compound_contacts=%d control_contacts=%d all_pairs_parity=%d\n",
            census->census.descriptor.expectation.set_name,
            census->census.descriptor.expectation.scene_name,
            census->census.descriptor.expectation.expectation_profile,
            census->census.descriptor.body_count,
            census->oracle_pair_count,
            census->filtered_pair_count,
            census->skipped_pair_count,
            census->contact_count,
            census->generated_compound_contact_count,
            census->control_contact_count,
            census->all_pairs_parity ? 1 : 0)) {
        return false;
    }

    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "multi_scene_filtered_contact_pairs count=%d",
            census->filtered_pair_count)) {
        return false;
    }
    for (int i = 0; i < census->filtered_pair_count; ++i) {
        const int source_pair_index = census->filtered_source_pair_indexes[i];
        if (source_pair_index < 0 ||
            source_pair_index >= census->oracle_pair_count ||
            (i > 0 && source_pair_index <= census->filtered_source_pair_indexes[i - 1]) ||
            !ball_rigid_multi_scene_append(buffer, buffer_size, &offset, " pair[%d]=%d", i, source_pair_index)) {
            return false;
        }
    }

    if (!ball_rigid_multi_scene_append(
            buffer,
            buffer_size,
            &offset,
            "\nmulti_scene_filtered_contact_skipped_pairs count=%d",
            census->skipped_pair_count)) {
        return false;
    }
    for (int i = 0; i < census->skipped_pair_count; ++i) {
        const int skipped_pair_index = census->skipped_pair_indexes[i];
        if (skipped_pair_index < 0 ||
            skipped_pair_index >= census->oracle_pair_count ||
            (i > 0 && skipped_pair_index <= census->skipped_pair_indexes[i - 1])) {
            return false;
        }
        for (int filtered_index = 0; filtered_index < census->filtered_pair_count; ++filtered_index) {
            if (skipped_pair_index == census->filtered_source_pair_indexes[filtered_index]) {
                return false;
            }
        }
        if (!ball_rigid_multi_scene_append(buffer, buffer_size, &offset, " pair[%d]=%d", i, skipped_pair_index)) {
            return false;
        }
    }

    if (!ball_rigid_multi_scene_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }
    for (int i = 0; i < census->census.contact_count; ++i) {
        char contact_summary[512];
        const BallRigidMultiSceneContactRecord2D* record = &census->census.contacts[i];
        if (!ball_contact_manifold_write_summary(&record->contact, contact_summary, sizeof(contact_summary)) ||
            !ball_rigid_multi_scene_append(
                buffer,
                buffer_size,
                &offset,
                "multi_scene_filtered_contact[%d]=pair=%d body_a_index=%d body_a_role=%s part_a=%d body_b_index=%d body_b_role=%s part_b=%d %s\n",
                i,
                record->pair_index,
                record->body_a_index,
                record->body_a_role,
                record->part_a_index,
                record->body_b_index,
                record->body_b_role,
                record->part_b_index,
                contact_summary)) {
            return false;
        }
    }

    return ball_rigid_multi_scene_append(
        buffer,
        buffer_size,
        &offset,
        "multi_scene_filtered_contact_scope broadphase=opt_in_filtered_candidates contacts=filtered_candidates_only all_pairs_oracle=parity_checked response=deferred timeline=deferred artifacts=deferred worker=deferred runtime_default=unchanged shared_api=deferred runtime_behavior=filtered_contact_census_only");
}
