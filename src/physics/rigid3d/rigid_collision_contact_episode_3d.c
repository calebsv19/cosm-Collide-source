#include "physics/rigid3d/rigid_collision_contact_episode_3d.h"

#include <limits.h>
#include <math.h>

static void accumulate_frame(
    BallRigidCollisionContactEpisode3D* episode,
    const BallRigidCollisionVisualFrame3D* frame) {
    episode->last_active_tick = frame->tick;
    ++episode->active_frames;
    if (frame->normal_impulse_kg_mps > 0.0)
        ++episode->response_frames;
    episode->maximum_penetration_m =
        fmax(episode->maximum_penetration_m, frame->penetration_depth_m);
    episode->maximum_normal_impulse_kg_mps =
        fmax(episode->maximum_normal_impulse_kg_mps,
             frame->normal_impulse_kg_mps);
    episode->maximum_position_correction_m =
        fmax(episode->maximum_position_correction_m,
             frame->position_correction_m);
    episode->target_children_mask |= frame->target_children_mask;
}

bool ball_rigid_collision_contact_episode_summary_3d(
    const BallRigidCollisionVisualStream3D* stream,
    BallRigidCollisionContactEpisodeSummary3D* output) {
    if (!output)
        return false;
    BallRigidCollisionContactEpisodeSummary3D summary = {
        .minimum_inter_episode_gap_frames = UINT_MAX
    };
    if (!ball_rigid_collision_visual_stream_3d_validate(stream))
        return false;

    BallRigidCollisionContactEpisode3D* current = NULL;
    for (size_t i = 0; i < stream->frame_count; ++i) {
        const BallRigidCollisionVisualFrame3D* frame = &stream->frames[i];
        if (frame->query_only)
            return false;
        if (frame->contact_active) {
            if (!current) {
                if (summary.episode_count >=
                    BALL_RIGID_COLLISION_CONTACT_EPISODE_MAX_3D) {
                    summary.capacity_pressure = true;
                    *output = summary;
                    return true;
                }
                current = &summary.episodes[summary.episode_count++];
                current->begin_tick = frame->tick;
                if (summary.episode_count > 1) {
                    const BallRigidCollisionContactEpisode3D* previous =
                        &summary.episodes[summary.episode_count - 2];
                    const uint64_t gap = frame->tick -
                        previous->last_active_tick - 1;
                    if (gap < summary.minimum_inter_episode_gap_frames)
                        summary.minimum_inter_episode_gap_frames =
                            (uint32_t)gap;
                }
            }
            accumulate_frame(current, frame);
            ++summary.total_contact_frames;
            summary.terminal_separation_frames = 0;
        } else {
            if (current) {
                current->first_separated_tick = frame->tick;
                current = NULL;
            }
            if (summary.episode_count)
                ++summary.terminal_separation_frames;
        }
    }
    if (summary.episode_count < 2)
        summary.minimum_inter_episode_gap_frames = 0;
    *output = summary;
    return true;
}
