#include "physics/rigid3d/rigid_generated_scene_preset_visual_3d.h"

#include <math.h>
#include <string.h>

#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_representation_installed_3d.h"

static const char* role_id(size_t role) {
    return role == 0 ? "authored_reference" :
        role == 1 ? "compiler_output" : NULL;
}

static double vec_delta_squared(BallCollisionVec3 a, BallCollisionVec3 b) {
    const double x = a.x - b.x;
    const double y = a.y - b.y;
    const double z = a.z - b.z;
    return x * x + y * y + z * z;
}

static uint64_t peak_response_tick(
    const BallRigidGeneratedScenePresetCandidate3D* candidate,
    const BallRigidCollisionVisualStream3D* stream) {
    if (!candidate || !stream || !stream->frame_count)
        return 0;
    const BallRigidCollisionVisualFrame3D* initial = &stream->frames[0];
    uint64_t selected_tick = 0;
    double selected_metric = -1.0;
    for (size_t i = 0; i < stream->frame_count; ++i) {
        const BallRigidCollisionVisualFrame3D* frame = &stream->frames[i];
        double metric = 0.0;
        for (size_t body = 0; body < frame->body_count; ++body) {
            if (candidate->purpose ==
                BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_ROTATION)
                metric += vec_delta_squared(
                    frame->bodies[body].angular_velocity_radps,
                    initial->bodies[body].angular_velocity_radps);
            else
                metric += vec_delta_squared(
                    frame->bodies[body].linear_velocity_mps,
                    initial->bodies[body].linear_velocity_mps);
        }
        if (metric > selected_metric) {
            selected_metric = metric;
            selected_tick = frame->tick;
        }
    }
    return selected_tick;
}

static bool load_role(
    const BallRigidGeneratedScenePresetCandidate3D* candidate,
    const char* asset_root, size_t role_index,
    BallRigidGeneratedScenePresetVisualRole3D* output) {
    memset(output, 0, sizeof(*output));
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D; ++i) {
        ball_collision_representation_artifact_3d_init(
            &output->artifacts[i]);
        output->artifact_pointers[i] = &output->artifacts[i];
    }
    ball_rigid_generated_scene_execution_result_3d_init(&output->execution);
    const char* installed_role = role_id(role_index);
    if (!installed_role)
        return false;
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D; ++i) {
        const BallCollisionRepresentationFixture3D* fixture =
            ball_collision_representation_fixture_3d_get(
                (BallCollisionRepresentationFixtureId3D)i);
        BallCollisionRepresentationInstalledFailure3D failure;
        if (!fixture ||
            !ball_collision_representation_installed_3d_load(
                asset_root, fixture->calibration_id, installed_role,
                &output->artifacts[i], &failure))
            return false;
    }
    const BallCollisionRepresentationRole3D representation_role =
        role_index == 0
            ? BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            : BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT;
    if (!ball_rigid_generated_scene_catalog_3d_build(
            representation_role, output->artifact_pointers,
            &output->catalog) ||
        !ball_rigid_generated_scene_preset_candidate_3d_resolve(
            candidate, &output->catalog, &output->descriptor) ||
        !ball_rigid_generated_scene_execute_3d(
            &output->descriptor, output->artifact_pointers, false,
            &output->execution))
        return false;
    const BallRigidGeneratedScenePresetCandidateExpected3D* expected =
        &candidate->expected[role_index];
    return output->execution.accepted &&
        output->descriptor.descriptor_digest == expected->descriptor_digest &&
        output->execution.execution_digest == expected->execution_digest &&
        output->execution.behavior == expected->behavior &&
        ball_rigid_collision_visual_stream_3d_validate(
            &output->execution.stream);
}

static void free_role(BallRigidGeneratedScenePresetVisualRole3D* role) {
    if (!role)
        return;
    ball_rigid_generated_scene_execution_result_3d_free(&role->execution);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D; ++i)
        ball_collision_representation_artifact_3d_free(
            &role->artifacts[i]);
    memset(role, 0, sizeof(*role));
}

static void add_checkpoint(
    BallRigidGeneratedScenePresetVisualState3D* state,
    BallRigidGeneratedScenePresetVisualCheckpoint3D checkpoint,
    const char* label, uint64_t reference_tick, uint64_t compiler_tick) {
    const size_t index = state->checkpoint_count++;
    state->checkpoints[index] = checkpoint;
    state->checkpoint_labels[index] = label;
    state->roles[0].checkpoint_ticks[index] = reference_tick;
    state->roles[1].checkpoint_ticks[index] = compiler_tick;
}

static bool build_checkpoints(
    BallRigidGeneratedScenePresetVisualState3D* state) {
    BallRigidGeneratedScenePresetVisualRole3D* reference = &state->roles[0];
    BallRigidGeneratedScenePresetVisualRole3D* compiler = &state->roles[1];
    if (!reference->execution.episodes.episode_count ||
        !compiler->execution.episodes.episode_count)
        return false;
    const BallRigidCollisionContactEpisode3D* reference_first =
        &reference->execution.episodes.episodes[0];
    const BallRigidCollisionContactEpisode3D* compiler_first =
        &compiler->execution.episodes.episodes[0];
    add_checkpoint(state,
        BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_INITIAL,
        "initial separation", 0, 0);
    add_checkpoint(state,
        BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FIRST_CONTACT,
        "first solved contact",
        reference_first->begin_tick, compiler_first->begin_tick);
    add_checkpoint(state,
        BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_PEAK_RESPONSE,
        state->candidate->purpose ==
            BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_ROTATION
                ? "peak angular response" : "peak linear deflection",
        peak_response_tick(state->candidate, &reference->execution.stream),
        peak_response_tick(state->candidate, &compiler->execution.stream));
    if (state->candidate->purpose ==
        BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_RECONTACT) {
        if (compiler->execution.episodes.episode_count != 2 ||
            reference->execution.episodes.episode_count != 1)
            return false;
        const BallRigidCollisionContactEpisode3D* compiler_second =
            &compiler->execution.episodes.episodes[1];
        const uint64_t clear_tick =
            (compiler_first->first_separated_tick +
             compiler_second->begin_tick) / 2;
        add_checkpoint(state,
            BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_CONTACT_CLEAR,
            "clear inter-episode gap", clear_tick, clear_tick);
        add_checkpoint(state,
            BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_RECONTACT_COMPARISON,
            "compiler recontact / reference clear",
            compiler_second->begin_tick, compiler_second->begin_tick);
    } else {
        add_checkpoint(state,
            BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_CONTACT_CLEAR,
            "contact end and separation",
            reference_first->first_separated_tick,
            compiler_first->first_separated_tick);
    }
    add_checkpoint(state,
        BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FINAL,
        "terminal separated state",
        reference->execution.stream.frame_count - 1,
        compiler->execution.stream.frame_count - 1);
    return state->checkpoint_count >= 5 &&
        state->checkpoint_count <=
            BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_MAX_CHECKPOINTS_3D;
}

bool ball_rigid_generated_scene_preset_visual_3d_profile(
    const char* profile_id) {
    return ball_rigid_generated_scene_preset_candidate_3d_find(profile_id) !=
        NULL;
}

bool ball_rigid_generated_scene_preset_visual_3d_init(
    const char* profile_id, const char* asset_root,
    BallRigidGeneratedScenePresetVisualState3D* state) {
    if (!profile_id || !asset_root || !asset_root[0] || !state)
        return false;
    memset(state, 0, sizeof(*state));
    state->candidate =
        ball_rigid_generated_scene_preset_candidate_3d_find(profile_id);
    if (!state->candidate ||
        !load_role(state->candidate, asset_root, 0, &state->roles[0]) ||
        !load_role(state->candidate, asset_root, 1, &state->roles[1]) ||
        !build_checkpoints(state)) {
        ball_rigid_generated_scene_preset_visual_3d_free(state);
        return false;
    }
    state->last_tick =
        state->roles[0].execution.stream.frame_count - 1;
    if (state->roles[1].execution.stream.frame_count - 1 >
        state->last_tick)
        state->last_tick =
            state->roles[1].execution.stream.frame_count - 1;
    return ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
        state, 0);
}

void ball_rigid_generated_scene_preset_visual_3d_free(
    BallRigidGeneratedScenePresetVisualState3D* state) {
    if (!state)
        return;
    free_role(&state->roles[1]);
    free_role(&state->roles[0]);
    memset(state, 0, sizeof(*state));
}

bool ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
    BallRigidGeneratedScenePresetVisualState3D* state, size_t index) {
    if (!state || index >= state->checkpoint_count)
        return false;
    state->checkpoint_index = index;
    for (size_t role = 0; role < 2; ++role)
        state->role_playback_ticks[role] =
            (double)state->roles[role].checkpoint_ticks[index];
    state->playback_tick = state->role_playback_ticks[0];
    return true;
}

bool ball_rigid_generated_scene_preset_visual_3d_set_playback_tick(
    BallRigidGeneratedScenePresetVisualState3D* state, double tick) {
    if (!state || !isfinite(tick) || !state->checkpoint_count)
        return false;
    if (tick < 0.0)
        tick = 0.0;
    if (tick > (double)state->last_tick)
        tick = (double)state->last_tick;
    state->playback_tick = tick;
    for (size_t role = 0; role < 2; ++role) {
        const double role_last =
            (double)(state->roles[role].execution.stream.frame_count - 1);
        state->role_playback_ticks[role] =
            tick < role_last ? tick : role_last;
    }
    state->checkpoint_index = 0;
    for (size_t i = 1; i < state->checkpoint_count; ++i) {
        if ((double)state->roles[0].checkpoint_ticks[i] > tick)
            break;
        state->checkpoint_index = i;
    }
    return true;
}

const BallRigidCollisionVisualFrame3D*
ball_rigid_generated_scene_preset_visual_3d_frame(
    const BallRigidGeneratedScenePresetVisualState3D* state,
    BallCollisionRepresentationRole3D role) {
    if (!state || role < 0 || role > 1)
        return NULL;
    return ball_rigid_collision_visual_stream_3d_frame(
        &state->roles[role].execution.stream,
        (uint64_t)floor(state->role_playback_ticks[role]));
}

const BallCollisionRepresentationArtifact3D*
ball_rigid_generated_scene_preset_visual_3d_body_artifact(
    const BallRigidGeneratedScenePresetVisualState3D* state,
    BallCollisionRepresentationRole3D role, size_t body_index) {
    if (!state || role < 0 || role > 1 ||
        body_index >= BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D)
        return NULL;
    const BallCollisionRepresentationFixtureId3D fixture_id =
        state->roles[role].descriptor.bodies[body_index].shape.fixture_id;
    return fixture_id >= BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX &&
        fixture_id <=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT
        ? &state->roles[role].artifacts[fixture_id] : NULL;
}

const char* ball_rigid_generated_scene_preset_visual_3d_checkpoint_label(
    const BallRigidGeneratedScenePresetVisualState3D* state) {
    return state && state->checkpoint_index < state->checkpoint_count
        ? state->checkpoint_labels[state->checkpoint_index] : NULL;
}

BallRigidCollisionScenarioEventKind3D
ball_rigid_generated_scene_preset_visual_3d_checkpoint_event_kind(
    const BallRigidGeneratedScenePresetVisualState3D* state) {
    if (!state || state->checkpoint_index >= state->checkpoint_count)
        return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED;
    switch (state->checkpoints[state->checkpoint_index]) {
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_INITIAL:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED;
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FIRST_CONTACT:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN;
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_PEAK_RESPONSE:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED;
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_CONTACT_CLEAR:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END;
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_RECONTACT_COMPARISON:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST;
        case BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FINAL:
            return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE;
    }
    return BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED;
}
