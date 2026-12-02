#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include <math.h>
#include <string.h>

bool ball_rigid_agent_scene_expectation_init(
    const char* set_name,
    BallRigidAgentSceneExpectation2D* out_expectation) {
    if (!ball_rigid_multi_scene_is_phase12_set(set_name) || out_expectation == NULL) {
        return false;
    }

    BallRigidAgentSceneExpectation2D expectation = {0};
    expectation.set_name = "phase12_stress_v1";
    expectation.expectation_profile = "agent_scene_expectation_v1";
    expectation.scene_name = "multi_object_generated_stress_v1";
    expectation.scene_class = "builtin_deterministic_stress_scene";
    expectation.min_dynamic_body_count = 5;
    expectation.max_dynamic_body_count = 5;
    expectation.max_total_body_count = 9;
    expectation.timeline_frame_count = 120;
    expectation.fixed_dt_s = 1.0 / 60.0;
    expectation.density_kg_per_m2 = 1.0;
    expectation.restitution = 1.0;
    expectation.friction = 0.0;
    expectation.allowed_fixture_count = 5;
    expectation.allowed_fixture_ids[0] = "mask_notch_v1";
    expectation.allowed_fixture_ids[1] = "mask_stair_v1";
    expectation.allowed_fixture_ids[2] = "mask_t_v1";
    expectation.allowed_fixture_ids[3] = "box_control_v1";
    expectation.allowed_fixture_ids[4] = "convex_polygon_control_v1";
    expectation.allow_generated_compound = true;
    expectation.allow_box_control = true;
    expectation.allow_convex_polygon_control = true;
    expectation.allow_static_room_bounds = true;
    expectation.require_scene_summary = true;
    expectation.require_timeline_summary = true;
    expectation.plan_contact_census = true;
    expectation.plan_response_summary = true;
    expectation.plan_review_artifacts = true;
    expectation.block_file_paths = true;
    expectation.block_remote_hosts = true;
    expectation.block_live_queue_ids = true;
    expectation.block_asset_imports = true;
    expectation.block_arbitrary_code = true;
    expectation.block_default_runtime_mutation = true;
    expectation.block_worker_schema_changes = true;
    expectation.block_visualizer_publication = true;

    *out_expectation = expectation;
    return true;
}

bool ball_rigid_agent_scene_expectation_validate(
    const BallRigidAgentSceneExpectation2D* expectation) {
    if (expectation == NULL) {
        return false;
    }
    if (!ball_rigid_multi_scene_is_phase12_set(expectation->set_name) ||
        strcmp(expectation->expectation_profile, "agent_scene_expectation_v1") != 0 ||
        strcmp(expectation->scene_name, "multi_object_generated_stress_v1") != 0) {
        return false;
    }
    if (expectation->min_dynamic_body_count != 5 ||
        expectation->max_dynamic_body_count != 5 ||
        expectation->max_total_body_count != 9 ||
        expectation->timeline_frame_count != 120 ||
        fabs(expectation->fixed_dt_s - (1.0 / 60.0)) > 0.0000001) {
        return false;
    }
    if (expectation->allowed_fixture_count != 5 ||
        strcmp(expectation->allowed_fixture_ids[0], "mask_notch_v1") != 0 ||
        strcmp(expectation->allowed_fixture_ids[1], "mask_stair_v1") != 0 ||
        strcmp(expectation->allowed_fixture_ids[2], "mask_t_v1") != 0 ||
        strcmp(expectation->allowed_fixture_ids[3], "box_control_v1") != 0 ||
        strcmp(expectation->allowed_fixture_ids[4], "convex_polygon_control_v1") != 0) {
        return false;
    }
    return expectation->allow_generated_compound &&
           expectation->allow_box_control &&
           expectation->allow_convex_polygon_control &&
           expectation->allow_static_room_bounds &&
           expectation->require_scene_summary &&
           expectation->require_timeline_summary &&
           expectation->plan_contact_census &&
           expectation->plan_response_summary &&
           expectation->plan_review_artifacts &&
           expectation->block_file_paths &&
           expectation->block_remote_hosts &&
           expectation->block_live_queue_ids &&
           expectation->block_asset_imports &&
           expectation->block_arbitrary_code &&
           expectation->block_default_runtime_mutation &&
           expectation->block_worker_schema_changes &&
           expectation->block_visualizer_publication;
}

bool ball_rigid_agent_scene_expectation_write_summary(
    const BallRigidAgentSceneExpectation2D* expectation,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid_agent_scene_expectation_validate(expectation)) {
        return false;
    }

    size_t offset = 0;
    return ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_expectation set=%s profile=%s scene=%s class=%s dynamic_bodies=%d..%d max_total_bodies=%d fixed_dt=%.6fs frames=%d\n",
               expectation->set_name,
               expectation->expectation_profile,
               expectation->scene_name,
               expectation->scene_class,
               expectation->min_dynamic_body_count,
               expectation->max_dynamic_body_count,
               expectation->max_total_body_count,
               expectation->fixed_dt_s,
               expectation->timeline_frame_count) &&
           ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_allowed fixtures=%d fixture[0]=%s fixture[1]=%s fixture[2]=%s fixture[3]=%s fixture[4]=%s shape_families=generated_compound,box,convex_polygon static_room_bounds=allowed\n",
               expectation->allowed_fixture_count,
               expectation->allowed_fixture_ids[0],
               expectation->allowed_fixture_ids[1],
               expectation->allowed_fixture_ids[2],
               expectation->allowed_fixture_ids[3],
               expectation->allowed_fixture_ids[4]) &&
           ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_material density=%.3fkg_per_m2 restitution=%.3f friction=%.3f\n",
               expectation->density_kg_per_m2,
               expectation->restitution,
               expectation->friction) &&
           ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_outputs scene_summary=required timeline_summary=required contact_census=planned response_summary=planned review_artifacts=planned\n") &&
           ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_blocked file_paths=blocked remote_hosts=blocked live_queue_ids=blocked asset_imports=blocked arbitrary_code=blocked default_runtime_mutation=blocked worker_schema=blocked visualizer_publish=blocked\n") &&
           ball_rigid_multi_scene_append(
               buffer,
               buffer_size,
               &offset,
               "agent_scene_scope scene_instantiation=deferred contacts=deferred response=deferred timeline=deferred artifacts=deferred runtime_behavior=expectation_only");
}
