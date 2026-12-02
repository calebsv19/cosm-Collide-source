#include "artifacts/compound_scene_source_mesh_binding_3d.h"

#include <math.h>
#include <string.h>

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const unsigned char* bytes = data;
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8u * i));
    return hash_bytes(hash, bytes, sizeof(bytes));
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}

static double determinant(BallCollisionMat3D value) {
    return value.m[0][0] *
            (value.m[1][1] * value.m[2][2] -
             value.m[1][2] * value.m[2][1]) -
        value.m[0][1] *
            (value.m[1][0] * value.m[2][2] -
             value.m[1][2] * value.m[2][0]) +
        value.m[0][2] *
            (value.m[1][0] * value.m[2][1] -
             value.m[1][1] * value.m[2][0]);
}

static bool orthonormal_frame(BallCollisionMat3D value) {
    if (fabs(determinant(value) - 1.0) > 1e-8)
        return false;
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j) {
            double dot = 0.0;
            for (size_t row = 0; row < 3; ++row)
                dot += value.m[row][i] * value.m[row][j];
            if (fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-8)
                return false;
        }
    return true;
}

uint64_t ball_compound_scene_source_mesh_binding_3d_digest(
    const BallCompoundSceneSourceMeshBinding3D* binding) {
    if (!binding)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_bytes(hash, binding->schema, strlen(binding->schema) + 1u);
    hash = hash_u64(hash, binding->fixture_digest);
    hash = hash_u64(hash, binding->body_index);
    hash = hash_u64(hash, (uint64_t)binding->body_id);
    hash = hash_bytes(hash, binding->source_asset_id,
        strlen(binding->source_asset_id) + 1u);
    hash = hash_bytes(hash, binding->source_sha256,
        strlen(binding->source_sha256) + 1u);
    hash = hash_bytes(hash, binding->representation_role,
        strlen(binding->representation_role) + 1u);
    hash = hash_double(hash, binding->source_center_m.x);
    hash = hash_double(hash, binding->source_center_m.y);
    hash = hash_double(hash, binding->source_center_m.z);
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            hash = hash_double(hash,
                binding->principal_to_source.m[row][column]);
    return hash;
}

bool ball_compound_scene_source_mesh_binding_3d_validate(
    const BallCompoundSceneSourceMeshBinding3D* binding) {
    if (!binding || strcmp(binding->schema,
            BALL_COMPOUND_SCENE_SOURCE_MESH_BINDING_SCHEMA_3D) ||
        !binding->fixture_digest || binding->body_index >=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D ||
        !binding->body_id || !binding->source_asset_id[0] ||
        strlen(binding->source_sha256) != 64u ||
        (strcmp(binding->representation_role, "authored_reference") &&
         strcmp(binding->representation_role, "compiler_output")) ||
        !isfinite(binding->source_center_m.x) ||
        !isfinite(binding->source_center_m.y) ||
        !isfinite(binding->source_center_m.z))
        return false;
    return orthonormal_frame(binding->principal_to_source) &&
        binding->binding_digest ==
            ball_compound_scene_source_mesh_binding_3d_digest(binding);
}
