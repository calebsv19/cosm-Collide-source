#ifndef BALL_RIGID_COMPLEX_COMPOUND_PAIR_SCENARIO_3D_H
#define BALL_RIGID_COMPLEX_COMPOUND_PAIR_SCENARIO_3D_H

#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/collision3d/collision_representation_manifest_3d.h"
#include "physics/collision3d/collision_representation_set_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

typedef struct BallRigidComplexCompoundPairDescriptor3D {
    BallRigidCollisionScenarioDescriptor3D base;
    double fixed_dt_s;
    uint32_t maximum_ticks;
    uint32_t separation_hold_ticks;
    uint32_t minimum_contact_frames;
    double initial_gap_m;
    double off_axis_offset_m;
    double c2_mass_kg;
    double c4_mass_kg;
    double c4_speed_mps;
    double restitution;
    double friction;
    double maximum_penetration_m;
    double maximum_energy_gain_relative;
    double maximum_momentum_error_kg_mps;
    double minimum_velocity_change_mps;
    double minimum_c4_angular_speed_radps;
    double minimum_separation_speed_mps;
} BallRigidComplexCompoundPairDescriptor3D;

typedef struct BallRigidComplexCompoundPairEvidence3D {
    uint64_t first_contact_tick;
    uint64_t contact_persist_tick;
    uint64_t maximum_compression_tick;
    uint64_t response_tick;
    uint64_t contact_end_tick;
    uint64_t completion_tick;
    uint32_t solved_contact_frames;
    uint32_t contiguous_contact_frames;
    uint32_t separation_hold_frames;
    size_t possible_child_pairs;
    size_t maximum_retained_contacts;
    bool capacity_pressure;
    double observed_initial_gap_m;
    double maximum_penetration_m;
    double maximum_normal_impulse_kg_mps;
    double maximum_position_correction_m;
    double initial_kinetic_energy_j;
    double maximum_kinetic_energy_j;
    double final_kinetic_energy_j;
    BallCollisionVec3 initial_linear_momentum_kg_mps;
    BallCollisionVec3 final_linear_momentum_kg_mps;
    double maximum_momentum_error_kg_mps;
    double c2_velocity_change_mps;
    double c4_velocity_change_mps;
    double c4_maximum_angular_speed_radps;
    double final_separation_speed_mps;
    char c2_contact_child_id[64];
    char c4_contact_child_id[64];
} BallRigidComplexCompoundPairEvidence3D;

typedef struct BallRigidComplexCompoundPairResult3D {
    BallRigidComplexCompoundPairDescriptor3D descriptor;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidComplexCompoundPairEvidence3D evidence;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidComplexCompoundPairResult3D;

bool ball_rigid_complex_compound_pair_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output);
bool ball_rigid_complex_compound_pair_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output);
bool ball_rigid_complex_compound_pair_descriptor_validate_3d(
    const BallRigidComplexCompoundPairDescriptor3D* descriptor);
bool ball_rigid_complex_compound_pair_run_3d(
    const BallRigidComplexCompoundPairDescriptor3D* descriptor,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    bool reverse_registration,
    BallRigidComplexCompoundPairResult3D* output);
bool ball_rigid_complex_compound_pair_run_z_up_3d(
    const BallRigidComplexCompoundPairDescriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* c2,
    const BallCollisionRepresentationSet3D* c4,
    bool reverse_registration,
    BallRigidComplexCompoundPairResult3D* output);

#endif
