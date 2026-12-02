#include "physics/rigid3d/rigid_multi_box_oriented_runtime_3d.h"

#include <stdio.h>
#include <string.h>

bool ball_rigid3d_multi_box_oriented_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMultiBoxOrientedRuntimeSummary* out_summary) {
    const bool unnamed = profile_name == NULL || profile_name[0] == '\0';
    const bool z_up = unnamed ||
        strcmp(profile_name, "multi_box_oriented_bounded_z_up_v2") == 0;
    if (out_summary == NULL || (!unnamed && !z_up &&
        strcmp(profile_name, "multi_box_oriented_bounded_v1") != 0)) {
        return false;
    }
    BallRigid3DObbBodySet3D set;
    if (!ball_rigid3d_obb_body_set_init_three_box_profile(
        z_up ? "multi_box_oriented_bounded_z_up_v2" :
               "multi_box_oriented_bounded_v1", &set)) return false;
    for (int i=0;i<240;++i) if (!ball_rigid3d_obb_body_set_step(&set)) return false;
    BallRigid3DMultiBoxOrientedRuntimeSummary summary={
        .profile_name=z_up ? "multi_box_oriented_bounded_z_up_v2" :
            "multi_box_oriented_bounded_v1",
        .coordinate_system=z_up ? "right_handed_z_up_meters" :
            "right_handed_y_up_meters",
        .frames=240,.body_count=set.body_count,
        .solver_passes_per_frame=set.solver_passes_per_frame,.candidate_pairs=set.candidate_pairs,
        .manifold_pairs=set.manifold_pairs,.response_events=set.response_events,
        .angular_response_events=set.angular_response_events,.containment_violations=set.containment_violations,
        .latest_pair_result=set.latest_pair_result,.final_inside_bounds=1};
    for(int i=0;i<set.body_count;++i) { summary.final_bodies[i]=set.bodies[i].body; if(!ball_rigid_body_validate_3d(&summary.final_bodies[i])) summary.final_inside_bounds=0; }
    if(summary.manifold_pairs<=0||summary.response_events<=0||summary.angular_response_events<=0||!summary.final_inside_bounds) return false;
    *out_summary=summary; return true;
}
bool ball_rigid3d_multi_box_oriented_runtime_summary_write(
    const BallRigid3DMultiBoxOrientedRuntimeSummary* summary,char* buffer,size_t buffer_size) {
    if(summary==NULL||buffer==NULL||buffer_size==0) return false;
    const int n=snprintf(buffer,buffer_size,
        "rigid3d_runtime_multi_box_oriented profile=%s frames=%d bodies=%d solver_passes=%d candidate_pairs=%d manifolds=%d responses=%d angular_responses=%d containment_violations=%d inside=%d latest_feature=%s latest_points=%d\n"
        "rigid3d_runtime_multi_box_oriented_coordinate_system=%s\n"
        "rigid3d_runtime_multi_box_oriented_scope desktop_view=ready broadphase=deferred clipped_face_manifolds=deferred generalized_shapes=deferred random_scene=deferred shared_api=deferred runtime_2d=unchanged\n",
        summary->profile_name,summary->frames,summary->body_count,summary->solver_passes_per_frame,summary->candidate_pairs,summary->manifold_pairs,summary->response_events,summary->angular_response_events,summary->containment_violations,summary->final_inside_bounds,
        ball_oriented_box_contact_feature_3d_name(summary->latest_pair_result.feature),summary->latest_pair_result.manifold_point_count,
        summary->coordinate_system);
    return n>=0&&(size_t)n<buffer_size;
}
