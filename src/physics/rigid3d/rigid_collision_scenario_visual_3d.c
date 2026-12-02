#include "physics/rigid3d/rigid_collision_scenario_visual_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/rigid3d/rigid_collision_scenario_s1_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s2_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s3_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s4_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s5_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s6_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_s7_3d.h"
#include "physics/rigid3d/rigid_complex_compound_pair_scenario_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

typedef struct VisualProfile {
    const char* name;
    const char* title;
    BallRigidCollisionScenarioVisualCase3D visual_case;
    BallCollisionRepresentationFixtureId3D fixture_id;
    const char* calibration_id;
    const char* headless_control_note;
    const char* secondary_calibration_id;
} VisualProfile;

static const VisualProfile PROFILES[] = {
    {"collision_scenario_s1_face_drop_z_up_v2", "Phase 39B S1 - Exact Broad-Face Drop",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S1_FACE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX, "C0", NULL, NULL},
    {"collision_scenario_s2_edge_drop_z_up_v2", "Phase 39B S2 - Exact Edge Drop",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_EDGE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX, "C0", NULL, NULL},
    {"collision_scenario_s2_corner_drop_z_up_v2", "Phase 39B S2 - Exact Corner Drop",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_CORNER,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX, "C0", NULL, NULL},
    {"collision_scenario_s3_projectile_z_up_v2", "Phase 39B S3 - Airborne Projectile vs Compound",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S3_PROJECTILE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET, "C1", NULL, NULL},
    {"collision_scenario_s4_seam_crossing_z_up_v2", "Phase 39B S4 - Controlled Seam Crossing",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S4_SEAM,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET, "C1", NULL, NULL},
    {"collision_scenario_s5_cavity_passage_z_up_v2", "Phase 39B S5 - Centered Cavity Passage",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_PASSAGE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL, "C2",
     "Filled-hull blocked control remains headless acceptance evidence.", NULL},
    {"collision_scenario_s5_wall_hit_z_up_v2", "Phase 39B S5 - Controlled Wall Hit",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_WALL,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL, "C2",
     "Filled-hull blocked control remains headless acceptance evidence.", NULL},
    {"collision_scenario_s6_airborne_pair_z_up_v2", "Phase 39B S6 - Airborne Compound Pair",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S6_PAIR,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET, "C1", NULL, NULL}
    ,{"collision_scenario_s7_settle_sleep_z_up_v2", "Phase 39B S7 - Floor Support and Sleep",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S7_SETTLE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX, "C0", NULL, NULL}
    ,{"complex_compound_c2_c4_response_z_up_v2", "Phase 40 - C2 U-Channel / C4 Crescent Response",
     BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_P40_C2_C4_RESPONSE,
     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL, "C2",
     "Both visible bodies are dynamic solver participants; query-only C4 probes remain withdrawn.",
     "C4"}
};

static const VisualProfile* find_profile(const char* name) {
    if (!name) return NULL;
    for (size_t i = 0; i < sizeof(PROFILES)/sizeof(PROFILES[0]); ++i)
        if (strcmp(name, PROFILES[i].name) == 0) return &PROFILES[i];
    return NULL;
}

bool ball_rigid_collision_scenario_visual_3d_profile(const char* name) {
    return find_profile(name) != NULL;
}

static void configure_representation_set(
    BallCollisionRepresentationFixtureId3D fixture_id,
    const BallCollisionRepresentationArtifact3D* reference,
    const BallCollisionRepresentationArtifact3D* compiler,
    BallCollisionRepresentationSet3D* set) {
    *set = (BallCollisionRepresentationSet3D){0};
    set->fixture = ball_collision_representation_fixture_3d_get(fixture_id);
    set->source_unit_mass = reference->source_unit_mass;
    set->source_principal_frame = reference->source_frame;
    set->compiler_source_hash = compiler->metadata.compiler_source_hash;
    set->compiler_settings_hash = compiler->metadata.compiler_settings_hash;
    set->compiler_output_hash = compiler->metadata.compiler_output_hash;
    set->views[0] = (BallCollisionRepresentationView3D){
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE,
        "authored_reference", &reference->owned.compound,
        reference->owned.compound.child_count, reference->metadata.geometry_hash};
    set->views[1] = (BallCollisionRepresentationView3D){
        BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT,
        "compiler_output", &compiler->owned.compound,
        compiler->owned.compound.child_count, compiler->metadata.compiler_output_hash};
    set->views[2] = (BallCollisionRepresentationView3D){
        BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL,
        "single_hull_control_unpresented", &compiler->owned.compound,
        compiler->owned.compound.child_count, compiler->metadata.compiler_output_hash};
}

static bool configure_scenario_set(BallRigidCollisionScenarioVisualState3D* state) {
    configure_representation_set(
        state->fixture_id, &state->roles[0].artifact,
        &state->roles[1].artifact, &state->scenario_set);
    return true;
}

static bool finish_role(BallRigidCollisionScenarioVisualRole3D* output,
                        bool trace_has_orientation) {
    const bool accepted = output->acceptance.status ==
        BALL_RIGID_COLLISION_SCENARIO_ACCEPTANCE_3D_PASS;
    const bool parity = ball_rigid_collision_visual_stream_3d_check_trace(
        &output->stream, &output->trace, trace_has_orientation);
    if (!accepted || !parity)
        fprintf(stderr, "collision visual role failed scenario=%s accepted=%d parity=%d frames=%zu events=%zu passed=0x%x required=0x%x\n",
                output->stream.scenario_id, accepted, parity,
                output->stream.frame_count, output->trace.event_count,
                output->acceptance.passed_checks, output->acceptance.required_checks);
    return accepted && parity;
}

static bool run_role(BallRigidCollisionScenarioVisualState3D* state,
                     BallCollisionRepresentationRole3D role) {
    BallRigidCollisionScenarioVisualRole3D* output = &state->roles[role];
    BallRigidCollisionVisualRecorder3D recorder;
    bool ran = false;
    bool orientation_in_trace = false;
    if (state->visual_case <= BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_CORNER) {
        if (state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S1_FACE) {
            BallRigidCollisionScenarioS1Descriptor3D drop;
            if (!ball_rigid_collision_scenario_s1_z_up_descriptor_3d(role, &drop)) return false;
            if (!ball_rigid_collision_visual_recorder_3d_begin(
                    &recorder, &output->stream, &drop.base, drop.fixed_dt_s,
                    (size_t)drop.maximum_ticks + 1)) return false;
            ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
            BallRigidCollisionScenarioS1Result3D result;
            ran = ball_rigid_collision_scenario_s1_run_3d(
                &drop, &state->scenario_set, &result);
            ball_rigid_collision_visual_recorder_3d_set_active(NULL);
            if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
        } else {
            BallRigidCollisionScenarioS2Descriptor3D descriptor;
            const BallRigidCollisionScenarioS2Case3D contact_case =
                state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_EDGE
                    ? BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE
                    : BALL_RIGID_COLLISION_SCENARIO_S2_3D_CORNER;
            if (!ball_rigid_collision_scenario_s2_z_up_descriptor_3d(
                    contact_case, role, &descriptor)) return false;
            if (!ball_rigid_collision_visual_recorder_3d_begin(
                    &recorder, &output->stream, &descriptor.drop.base,
                    descriptor.drop.fixed_dt_s,
                    (size_t)descriptor.drop.maximum_ticks + 1)) return false;
            ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
            BallRigidCollisionScenarioS2Result3D result;
            ran = ball_rigid_collision_scenario_s2_run_3d(
                &descriptor, &state->scenario_set, &result);
            ball_rigid_collision_visual_recorder_3d_set_active(NULL);
            if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
        }
        orientation_in_trace = true;
    } else if (state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S3_PROJECTILE) {
        BallRigidCollisionScenarioS3Descriptor3D descriptor;
        BallRigidCollisionScenarioS3Result3D result;
        if (!ball_rigid_collision_scenario_s3_z_up_descriptor_3d(role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(
                &recorder, &output->stream, &descriptor.base, descriptor.fixed_dt_s,
                (size_t)descriptor.maximum_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_collision_scenario_s3_run_3d(
            &descriptor, &state->scenario_set, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
    } else if (state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S4_SEAM) {
        BallRigidCollisionScenarioS4Descriptor3D descriptor;
        BallRigidCollisionScenarioS4Result3D result;
        if (!ball_rigid_collision_scenario_s4_z_up_descriptor_3d(role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(
                &recorder, &output->stream, &descriptor.base, descriptor.fixed_dt_s,
                (size_t)descriptor.maximum_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_collision_scenario_s4_run_3d(
            &descriptor, &state->scenario_set, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
    } else if (state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_PASSAGE ||
               state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_WALL ||
               state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_C4_PASSAGE ||
               state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_C4_FACET_HIT) {
        const BallRigidCollisionScenarioS5Variant3D variant =
            state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_PASSAGE
                ? BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE
                : state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_WALL
                    ? BALL_RIGID_COLLISION_SCENARIO_S5_3D_CONTROLLED_WALL_HIT
                    : state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_C4_PASSAGE
                        ? BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE
                        : BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT;
        BallRigidCollisionScenarioS5Descriptor3D descriptor;
        BallRigidCollisionScenarioS5Result3D result;
        if (!ball_rigid_collision_scenario_s5_z_up_descriptor_3d(variant, role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(
                &recorder, &output->stream, &descriptor.base, descriptor.fixed_dt_s,
                (size_t)descriptor.expected_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_collision_scenario_s5_run_3d(
            &descriptor, &state->scenario_set, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
    } else if (state->visual_case == BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S6_PAIR) {
        BallRigidCollisionScenarioS6Descriptor3D descriptor;
        BallRigidCollisionScenarioS6Result3D result;
        if (!ball_rigid_collision_scenario_s6_z_up_descriptor_3d(role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(&recorder, &output->stream,
                &descriptor.base, descriptor.fixed_dt_s, (size_t)descriptor.maximum_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_collision_scenario_s6_run_3d(&descriptor, &state->scenario_set, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
    } else if (state->visual_case ==
               BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S7_SETTLE) {
        BallRigidCollisionScenarioS7Descriptor3D descriptor;
        BallRigidCollisionScenarioS7Result3D result;
        if (!ball_rigid_collision_scenario_s7_z_up_descriptor_3d(role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(&recorder, &output->stream,
                &descriptor.base, descriptor.fixed_dt_s, (size_t)descriptor.maximum_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_collision_scenario_s7_run_3d(&descriptor, &state->scenario_set, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) { output->trace = result.trace; output->acceptance = result.acceptance; }
    } else {
        BallRigidComplexCompoundPairDescriptor3D descriptor;
        BallRigidComplexCompoundPairResult3D result;
        BallCollisionRepresentationSet3D secondary_set;
        configure_representation_set(
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
            &state->roles[0].secondary_artifact,
            &state->roles[1].secondary_artifact, &secondary_set);
        if (!ball_rigid_complex_compound_pair_z_up_descriptor_3d(
                role, &descriptor) ||
            !ball_rigid_collision_visual_recorder_3d_begin(
                &recorder, &output->stream, &descriptor.base,
                descriptor.fixed_dt_s,
                (size_t)descriptor.maximum_ticks + 1)) return false;
        ball_rigid_collision_visual_recorder_3d_set_active(&recorder);
        ran = ball_rigid_complex_compound_pair_run_z_up_3d(
            &descriptor, &state->scenario_set, &secondary_set,
            false, &result);
        ball_rigid_collision_visual_recorder_3d_set_active(NULL);
        if (ran) {
            output->trace = result.trace;
            output->acceptance = result.acceptance;
        }
        orientation_in_trace = true;
    }
    return ran && finish_role(output, orientation_in_trace);
}

bool ball_rigid_collision_scenario_visual_3d_init(
    const char* profile_name, const char* asset_root,
    BallRigidCollisionScenarioVisualState3D* state) {
    const VisualProfile* profile = find_profile(profile_name);
    if (!profile || !asset_root || !asset_root[0] || !state) return false;
    *state = (BallRigidCollisionScenarioVisualState3D){
        .profile_name = profile->name, .title = profile->title,
        .headless_control_note = profile->headless_control_note,
        .visual_case = profile->visual_case, .fixture_id = profile->fixture_id,
        .native_z_up = true};
    for (int role = 0; role < 2; ++role) {
        ball_collision_representation_artifact_3d_init(&state->roles[role].artifact);
        ball_collision_representation_artifact_3d_init(
            &state->roles[role].secondary_artifact);
        ball_rigid_collision_visual_stream_3d_init(&state->roles[role].stream);
        BallCollisionRepresentationInstalledFailure3D failure;
        if (!ball_collision_representation_installed_3d_load(
                asset_root, profile->calibration_id,
                role == 0 ? "authored_reference" : "compiler_output",
                &state->roles[role].artifact, &failure)) {
            ball_rigid_collision_scenario_visual_3d_free(state); return false;
        }
        if (profile->secondary_calibration_id &&
            !ball_collision_representation_installed_3d_load(
                asset_root, profile->secondary_calibration_id,
                role == 0 ? "authored_reference" : "compiler_output",
                &state->roles[role].secondary_artifact, &failure)) {
            ball_rigid_collision_scenario_visual_3d_free(state); return false;
        }
        if (!ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(
                &state->roles[role].artifact) ||
            (profile->secondary_calibration_id &&
             !ball_rigid_coordinate_y_up_to_z_up_artifact_3d_in_place(
                 &state->roles[role].secondary_artifact))) {
            ball_rigid_collision_scenario_visual_3d_free(state); return false;
        }
    }
    if (!configure_scenario_set(state)) {
        ball_rigid_collision_scenario_visual_3d_free(state); return false;
    }
    if (!run_role(state, BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE) ||
        !run_role(state, BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)) {
        ball_rigid_collision_scenario_visual_3d_free(state); return false;
    }
    state->milestone_count = state->roles[0].trace.event_count;
    if (!state->milestone_count || state->milestone_count !=
            state->roles[1].trace.event_count) {
        ball_rigid_collision_scenario_visual_3d_free(state); return false;
    }
    for (size_t i = 0; i < state->milestone_count; ++i)
        if (state->roles[0].trace.events[i].kind !=
            state->roles[1].trace.events[i].kind) {
            ball_rigid_collision_scenario_visual_3d_free(state); return false;
        }
    state->first_tick = 0;
    state->last_tick = state->roles[0].stream.frame_count - 1;
    if (state->roles[1].stream.frame_count - 1 > state->last_tick)
        state->last_tick = state->roles[1].stream.frame_count - 1;
    return ball_rigid_collision_scenario_visual_3d_set_playback_tick(state, 0.0);
}

void ball_rigid_collision_scenario_visual_3d_free(
    BallRigidCollisionScenarioVisualState3D* state) {
    if (!state) return;
    ball_rigid_collision_visual_recorder_3d_set_active(NULL);
    for (int role = 0; role < 2; ++role) {
        ball_rigid_collision_visual_stream_3d_free(&state->roles[role].stream);
        ball_collision_representation_artifact_3d_free(
            &state->roles[role].secondary_artifact);
        ball_collision_representation_artifact_3d_free(&state->roles[role].artifact);
    }
    *state = (BallRigidCollisionScenarioVisualState3D){0};
}

bool ball_rigid_collision_scenario_visual_3d_set_milestone(
    BallRigidCollisionScenarioVisualState3D* state, size_t index) {
    if (!state || index >= state->milestone_count) return false;
    state->milestone_index = index;
    for (int role = 0; role < 2; ++role)
        state->role_playback_ticks[role] =
            (double)state->roles[role].trace.events[index].tick;
    state->playback_tick = state->role_playback_ticks[0];
    return true;
}

bool ball_rigid_collision_scenario_visual_3d_set_playback_tick(
    BallRigidCollisionScenarioVisualState3D* state, double tick) {
    if (!state || !isfinite(tick) || !state->milestone_count) return false;
    if (tick < (double)state->first_tick) tick = (double)state->first_tick;
    if (tick > (double)state->last_tick) tick = (double)state->last_tick;
    state->playback_tick = tick;
    for (int role = 0; role < 2; ++role) {
        const double role_last = (double)(state->roles[role].stream.frame_count - 1);
        state->role_playback_ticks[role] = tick < role_last ? tick : role_last;
    }
    state->milestone_index = 0;
    for (size_t i = 1; i < state->milestone_count; ++i) {
        if ((double)state->roles[0].trace.events[i].tick > tick) break;
        state->milestone_index = i;
    }
    return true;
}

const BallRigidCollisionVisualFrame3D*
ball_rigid_collision_scenario_visual_3d_frame(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallCollisionRepresentationRole3D role) {
    if (!state || role < 0 || role > 1) return NULL;
    return ball_rigid_collision_visual_stream_3d_frame(
        &state->roles[role].stream,
        (uint64_t)floor(state->role_playback_ticks[role]));
}

const BallRigidCollisionScenarioEvent3D*
ball_rigid_collision_scenario_visual_3d_event(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallCollisionRepresentationRole3D role) {
    if (!state || role < 0 || role > 1 ||
        state->milestone_index >= state->milestone_count) return NULL;
    return &state->roles[role].trace.events[state->milestone_index];
}

const char* ball_rigid_collision_scenario_visual_3d_milestone_name(
    BallRigidCollisionScenarioEventKind3D kind) {
    switch (kind) {
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED: return "initial state";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_QUERY_CLASSIFIED: return "query classified";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED: return "approach";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN: return "contact begin";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST: return "contact persist";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION: return "maximum compression";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED: return "response applied";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END: return "contact end";
        case BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE: return "postcondition";
        default: return "milestone";
    }
}

const char* ball_rigid_collision_scenario_visual_3d_semantic_name(
    BallRigidCollisionVisualSemanticPhase3D phase) {
    switch (phase) {
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_BEFORE_REGION: return "region before";
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_SEAM_REGION: return "semantic seam";
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_AFTER_REGION: return "region after";
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_CAVITY_CLEAR: return "cavity clear";
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_WALL_CONTACT: return "wall contact";
        case BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_C4_FACET_04: return "C4 authored facet 04";
        default: return "no semantic region";
    }
}
