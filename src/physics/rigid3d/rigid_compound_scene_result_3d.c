#include "physics/rigid3d/rigid_compound_scene_result_3d.h"

#include <stdlib.h>
#include <string.h>

static uint64_t hash_bytes(uint64_t h, const void* p, size_t n) {
    const unsigned char* b = p;
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= UINT64_C(1099511628211); }
    return h;
}
void ball_rigid_compound_scene_result_3d_init(BallRigidCompoundSceneResult3D* result) {
    if (result) memset(result, 0, sizeof(*result));
}
void ball_rigid_compound_scene_result_3d_free(BallRigidCompoundSceneResult3D* result) {
    if (!result) return;
    free(result->frames); memset(result, 0, sizeof(*result));
}
uint64_t ball_rigid_compound_scene_result_3d_digest(const BallRigidCompoundSceneResult3D* result) {
    uint64_t h = UINT64_C(1469598103934665603);
    if (!result) return 0;
    h = hash_bytes(h, &result->request_digest, sizeof(result->request_digest));
    h = hash_bytes(h, &result->oracle_execution_digest, sizeof(result->oracle_execution_digest));
    h = hash_bytes(h, &result->accepted, sizeof(result->accepted));
    h = hash_bytes(h, &result->behavior, sizeof(result->behavior));
    h = hash_bytes(h, &result->failure, sizeof(result->failure));
    h = hash_bytes(h, &result->frame_count, sizeof(result->frame_count));
    for (size_t i = 0; result->frames && i < result->frame_count; ++i) {
        const BallRigidCompoundSceneFrame3D* frame = &result->frames[i];
        h = hash_bytes(h, &frame->tick, sizeof(frame->tick));
        h = hash_bytes(h, &frame->contact_active, sizeof(frame->contact_active));
        h = hash_bytes(h, &frame->target_children_mask, sizeof(frame->target_children_mask));
        h = hash_bytes(h, &frame->penetration_depth_m, sizeof(frame->penetration_depth_m));
        h = hash_bytes(h, &frame->normal_impulse_kg_mps, sizeof(frame->normal_impulse_kg_mps));
        h = hash_bytes(h, &frame->position_correction_m, sizeof(frame->position_correction_m));
        for (size_t j = 0; j < BALL_RIGID_COMPOUND_SCENE_BODY_COUNT_3D; ++j) {
            const BallRigidCompoundSceneTransform3D* body = &frame->bodies[j];
            h = hash_bytes(h, &body->body_id, sizeof(body->body_id));
            h = hash_bytes(h, &body->position_m.x, sizeof(body->position_m.x));
            h = hash_bytes(h, &body->position_m.y, sizeof(body->position_m.y));
            h = hash_bytes(h, &body->position_m.z, sizeof(body->position_m.z));
            h = hash_bytes(h, &body->orientation.x, sizeof(body->orientation.x));
            h = hash_bytes(h, &body->orientation.y, sizeof(body->orientation.y));
            h = hash_bytes(h, &body->orientation.z, sizeof(body->orientation.z));
            h = hash_bytes(h, &body->orientation.w, sizeof(body->orientation.w));
            h = hash_bytes(h, &body->linear_velocity_mps.x, sizeof(body->linear_velocity_mps.x));
            h = hash_bytes(h, &body->linear_velocity_mps.y, sizeof(body->linear_velocity_mps.y));
            h = hash_bytes(h, &body->linear_velocity_mps.z, sizeof(body->linear_velocity_mps.z));
            h = hash_bytes(h, &body->angular_velocity_radps.x, sizeof(body->angular_velocity_radps.x));
            h = hash_bytes(h, &body->angular_velocity_radps.y, sizeof(body->angular_velocity_radps.y));
            h = hash_bytes(h, &body->angular_velocity_radps.z, sizeof(body->angular_velocity_radps.z));
        }
    }
    return h;
}
bool ball_rigid_compound_scene_result_3d_validate(const BallRigidCompoundSceneResult3D* result) {
    if (!result) return false;
    if (!result->accepted)
        return result->frames == NULL && result->frame_count == 0 &&
            result->result_digest == ball_rigid_compound_scene_result_3d_digest(result);
    return result->request_digest && result->oracle_execution_digest && result->frames &&
        result->frame_count == (size_t)result->evidence.ticks_executed + 1 &&
        !result->evidence.capacity_pressure && result->evidence.provenance_complete &&
        result->result_digest == ball_rigid_compound_scene_result_3d_digest(result);
}
