#include "physics/rigid3d/rigid_compound_scene_descriptor_3d.h"

#include <string.h>

static uint64_t hash_bytes(uint64_t h, const void* p, size_t n) {
    const unsigned char* b = p;
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= UINT64_C(1099511628211); }
    return h;
}

uint64_t ball_rigid_compound_scene_request_3d_digest(
    const BallRigidCompoundSceneRequest3D* request) {
    uint64_t h = UINT64_C(1469598103934665603);
    if (!request) return 0;
    h = hash_bytes(h, request->schema, strlen(request->schema) + 1);
    h = hash_bytes(h, &request->schema_version, sizeof(request->schema_version));
    return hash_bytes(h, &request->resolved_pair.descriptor_digest,
        sizeof(request->resolved_pair.descriptor_digest));
}

bool ball_rigid_compound_scene_request_3d_validate(
    const BallRigidCompoundSceneRequest3D* request,
    BallRigidCompoundSceneRequestFailure3D* failure) {
    if (failure) *failure = BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_NONE;
    if (!request) { if (failure) *failure = BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_INPUT; return false; }
    if (strcmp(request->schema, BALL_RIGID_COMPOUND_SCENE_REQUEST_SCHEMA_3D) ||
        request->schema_version != 1) {
        if (failure) *failure = BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_SCHEMA;
        return false;
    }
    if (request->resolved_pair.fixed_dt_s != 1.0 / 240.0 ||
        request->resolved_pair.maximum_ticks == 0 ||
        request->resolved_pair.maximum_ticks > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D) {
        if (failure) *failure = BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_SCOPE;
        return false;
    }
    if (!ball_rigid_generated_scene_descriptor_3d_validate(&request->resolved_pair) ||
        request->request_digest != ball_rigid_compound_scene_request_3d_digest(request)) {
        if (failure) *failure = BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_DESCRIPTOR;
        return false;
    }
    return true;
}

bool ball_rigid_compound_scene_request_3d_from_generated(
    const BallRigidGeneratedSceneDescriptor3D* source,
    BallRigidCompoundSceneRequest3D* output) {
    BallRigidCompoundSceneRequest3D request;
    if (!source || !output || !ball_rigid_generated_scene_descriptor_3d_validate(source)) return false;
    memset(&request, 0, sizeof(request));
    strcpy(request.schema, BALL_RIGID_COMPOUND_SCENE_REQUEST_SCHEMA_3D);
    request.schema_version = 1;
    request.resolved_pair = *source;
    request.request_digest = ball_rigid_compound_scene_request_3d_digest(&request);
    *output = request;
    return true;
}

const char* ball_rigid_compound_scene_request_failure_3d_name(
    BallRigidCompoundSceneRequestFailure3D failure) {
    static const char* names[] = {"none", "input", "schema", "scope", "descriptor"};
    return failure >= BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_NONE &&
        failure <= BALL_RIGID_COMPOUND_SCENE_REQUEST_FAILURE_3D_DESCRIPTOR ? names[failure] : "unknown";
}
