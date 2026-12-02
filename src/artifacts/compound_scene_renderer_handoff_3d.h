#ifndef BALL_COMPOUND_SCENE_RENDERER_HANDOFF_3D_H
#define BALL_COMPOUND_SCENE_RENDERER_HANDOFF_3D_H

#include "artifacts/compound_scene_source_mesh_binding_3d.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BALL_COMPOUND_SCENE_RENDERER_HANDOFF_SCHEMA_3D \
    "ball_compound_scene_renderer_handoff_v1"
#define BALL_COMPOUND_SCENE_RENDERER_HANDOFF_ID_3D \
    "phase43_pair_room_renderer_handoff_v1"

enum {
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_CODEC_VERSION_3D = 1,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D = 2,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_TEXT_CAPACITY_3D = 262144
};

/* Self-contained renderer input. The fixture reference/digest preserves
 * provenance, while the copied transform stream permits installed-loader-free
 * and generator-free replay. Collision children are intentionally absent. */
typedef struct BallCompoundSceneRendererHandoff3D {
    char schema[64];
    uint32_t schema_version;
    char handoff_id[64];
    char fixture_reference[128];
    uint64_t fixture_digest;
    uint64_t seed;
    double fixed_dt_s;
    BallCompoundSceneSourceMeshBinding3D
        bindings[BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D];
    size_t frame_count;
    BallRigidCompoundSceneTransformFixtureFrame3D* frames;
    uint64_t handoff_digest;
} BallCompoundSceneRendererHandoff3D;

typedef enum BallCompoundSceneRendererHandoffFailure3D {
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_NONE = 0,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_INPUT,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_PROVENANCE,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_ALLOCATION,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC,
    BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_IO
} BallCompoundSceneRendererHandoffFailure3D;

void ball_compound_scene_renderer_handoff_3d_init(
    BallCompoundSceneRendererHandoff3D* handoff);
void ball_compound_scene_renderer_handoff_3d_free(
    BallCompoundSceneRendererHandoff3D* handoff);
bool ball_compound_scene_renderer_handoff_3d_validate(
    const BallCompoundSceneRendererHandoff3D* handoff);
uint64_t ball_compound_scene_renderer_handoff_3d_digest(
    const BallCompoundSceneRendererHandoff3D* handoff);
bool ball_compound_scene_renderer_handoff_3d_format(
    const BallCompoundSceneRendererHandoff3D* handoff,
    char* output, size_t output_size);
bool ball_compound_scene_renderer_handoff_3d_parse(
    const char* text, BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure);
bool ball_compound_scene_renderer_handoff_3d_write(
    const BallCompoundSceneRendererHandoff3D* handoff, const char* path);
bool ball_compound_scene_renderer_handoff_3d_read(
    const char* path, BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure);
bool ball_compound_scene_renderer_handoff_3d_replay_frame(
    const BallCompoundSceneRendererHandoff3D* handoff, uint64_t tick,
    BallRigidCompoundSceneTransformFixtureFrame3D* output);
const char* ball_compound_scene_renderer_handoff_failure_3d_name(
    BallCompoundSceneRendererHandoffFailure3D failure);

#endif
