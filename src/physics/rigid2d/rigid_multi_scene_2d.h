#ifndef BALL_BOUNCE_RIGID_MULTI_SCENE_2D_H
#define BALL_BOUNCE_RIGID_MULTI_SCENE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_shapes_2d.h"
#include "physics/rigid2d/rigid_pair_response_2d.h"

enum {
    BALL_RIGID_MULTI_SCENE_MAX_ALLOWED_FIXTURES = 5,
    BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS = 5,
    BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES = 10,
    BALL_RIGID_MULTI_SCENE_MAX_CONTACTS = 32,
    BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_SAMPLES = 8,
    BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_FRAMES = 128
};

typedef struct BallRigidAgentSceneExpectation2D {
    const char* set_name;
    const char* expectation_profile;
    const char* scene_name;
    const char* scene_class;
    int min_dynamic_body_count;
    int max_dynamic_body_count;
    int max_total_body_count;
    int timeline_frame_count;
    double fixed_dt_s;
    double density_kg_per_m2;
    double restitution;
    double friction;
    int allowed_fixture_count;
    const char* allowed_fixture_ids[BALL_RIGID_MULTI_SCENE_MAX_ALLOWED_FIXTURES];
    bool allow_generated_compound;
    bool allow_box_control;
    bool allow_convex_polygon_control;
    bool allow_static_room_bounds;
    bool require_scene_summary;
    bool require_timeline_summary;
    bool plan_contact_census;
    bool plan_response_summary;
    bool plan_review_artifacts;
    bool block_file_paths;
    bool block_remote_hosts;
    bool block_live_queue_ids;
    bool block_asset_imports;
    bool block_arbitrary_code;
    bool block_default_runtime_mutation;
    bool block_worker_schema_changes;
    bool block_visualizer_publication;
} BallRigidAgentSceneExpectation2D;

typedef struct BallRigidMultiSceneBodyDescriptor2D {
    int body_id;
    const char* role;
    const char* fixture_ref;
    const char* shape_family;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    double angle_rad;
    double angular_velocity_radps;
    double mass_kg;
    double inverse_mass;
    double inertia_kg_m2;
    double inverse_inertia;
    BallCollisionVec2 local_center_of_mass_m;
    BallCollisionAabb2D local_aabb;
    int compound_part_count;
    int polygon_vertex_count;
} BallRigidMultiSceneBodyDescriptor2D;

typedef struct BallRigidMultiSceneDescriptorSummary2D {
    BallRigidAgentSceneExpectation2D expectation;
    int body_count;
    BallRigidMultiSceneBodyDescriptor2D bodies[BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS];
    BallRigidPairResponseTolerances2D tolerances;
} BallRigidMultiSceneDescriptorSummary2D;

typedef struct BallRigidMultiSceneContactRecord2D {
    int pair_index;
    int body_a_index;
    int body_b_index;
    int part_a_index;
    int part_b_index;
    const char* body_a_role;
    const char* body_b_role;
    BallContactManifold2D contact;
} BallRigidMultiSceneContactRecord2D;

typedef struct BallRigidMultiSceneContactCensus2D {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    int pair_count;
    int contact_count;
    int generated_compound_contact_count;
    int control_contact_count;
    BallRigidMultiSceneContactRecord2D contacts[BALL_RIGID_MULTI_SCENE_MAX_CONTACTS];
} BallRigidMultiSceneContactCensus2D;

typedef struct BallRigidMultiScenePairCandidateRecord2D {
    int pair_index;
    int body_a_index;
    int body_b_index;
    int body_a_id;
    int body_b_id;
    const char* body_a_role;
    const char* body_b_role;
    const char* body_a_shape_family;
    const char* body_b_shape_family;
    bool broadphase_candidate;
    bool contact_present;
    bool response_deferred;
} BallRigidMultiScenePairCandidateRecord2D;

typedef struct BallRigidMultiScenePairCandidateSummary2D {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    int pair_count;
    int broadphase_candidate_count;
    int contact_candidate_count;
    int no_contact_candidate_count;
    int response_deferred_count;
    BallRigidMultiScenePairCandidateRecord2D pairs[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
} BallRigidMultiScenePairCandidateSummary2D;

typedef struct BallRigidMultiSceneBroadphaseFilterRecord2D {
    int pair_index;
    int body_a_index;
    int body_b_index;
    int body_a_id;
    int body_b_id;
    const char* body_a_role;
    const char* body_b_role;
    const char* body_a_shape_family;
    const char* body_b_shape_family;
    BallCollisionAabb2D body_a_world_aabb;
    BallCollisionAabb2D body_b_world_aabb;
    bool aabb_overlap;
    bool contact_present;
    bool lost_contact;
    bool response_deferred;
    const char* classification;
} BallRigidMultiSceneBroadphaseFilterRecord2D;

typedef struct BallRigidMultiSceneBroadphaseFilterReview2D {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    int pair_count;
    int broadphase_candidate_count;
    int broadphase_rejected_count;
    int contact_candidate_count;
    int lost_contact_count;
    int response_deferred_count;
    BallRigidMultiSceneBroadphaseFilterRecord2D pairs[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
} BallRigidMultiSceneBroadphaseFilterReview2D;

typedef struct BallRigidMultiSceneFilteredCandidateRecord2D {
    int candidate_index;
    int source_pair_index;
    int body_a_index;
    int body_b_index;
    int body_a_id;
    int body_b_id;
    const char* body_a_role;
    const char* body_b_role;
    const char* body_a_shape_family;
    const char* body_b_shape_family;
    BallCollisionAabb2D body_a_world_aabb;
    BallCollisionAabb2D body_b_world_aabb;
    bool contact_present;
    bool response_deferred;
} BallRigidMultiSceneFilteredCandidateRecord2D;

typedef struct BallRigidMultiSceneFilteredCandidateSummary2D {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    int oracle_pair_count;
    int candidate_count;
    int rejected_pair_count;
    int contact_candidate_count;
    int lost_contact_count;
    int response_deferred_count;
    BallRigidMultiSceneFilteredCandidateRecord2D candidates[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
    int rejected_pair_indexes[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
} BallRigidMultiSceneFilteredCandidateSummary2D;

typedef struct BallRigidMultiSceneFilteredContactCensus2D {
    BallRigidMultiSceneContactCensus2D census;
    int oracle_pair_count;
    int filtered_pair_count;
    int skipped_pair_count;
    int contact_count;
    int generated_compound_contact_count;
    int control_contact_count;
    bool all_pairs_parity;
    int filtered_source_pair_indexes[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
    int skipped_pair_indexes[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
} BallRigidMultiSceneFilteredContactCensus2D;

typedef struct BallRigidMultiScenePartCollectionRecord2D {
    int pair_index;
    int body_a_index;
    int body_b_index;
    const char* body_a_role;
    const char* body_b_role;
    const char* body_a_shape_family;
    const char* body_b_shape_family;
    int part_count_a;
    int part_count_b;
    int enumerated_part_pair_count;
    int stored_contact_count;
    bool compound_pair;
    bool app_local_helper_candidate;
} BallRigidMultiScenePartCollectionRecord2D;

typedef struct BallRigidMultiScenePartCollectionReview2D {
    BallRigidMultiSceneContactCensus2D census;
    int pair_count;
    int compound_pair_count;
    int control_pair_count;
    int enumerated_part_pair_count;
    int stored_contact_count;
    int generated_collection_count;
    int control_collection_count;
    bool app_local_helper_candidate;
    BallRigidMultiScenePartCollectionRecord2D pairs[BALL_RIGID_MULTI_SCENE_MAX_PAIR_CANDIDATES];
} BallRigidMultiScenePartCollectionReview2D;

typedef struct BallRigidMultiSceneResponseRecord2D {
    BallRigidMultiSceneContactRecord2D contact_record;
    BallRigidSolverFrictionResult2D solver_result;
    BallCollisionVec2 body_a_velocity_pre_mps;
    BallCollisionVec2 body_b_velocity_pre_mps;
    BallCollisionVec2 body_a_velocity_post_mps;
    BallCollisionVec2 body_b_velocity_post_mps;
    double body_a_angular_velocity_pre_radps;
    double body_b_angular_velocity_pre_radps;
    double body_a_angular_velocity_post_radps;
    double body_b_angular_velocity_post_radps;
} BallRigidMultiSceneResponseRecord2D;

typedef struct BallRigidMultiSceneResponseSummary2D {
    BallRigidMultiSceneContactCensus2D census;
    BallRigidSolverConfig2D solver_config;
    int response_count;
    BallRigidMultiSceneResponseRecord2D responses[BALL_RIGID_MULTI_SCENE_MAX_CONTACTS];
    BallCollisionVec2 linear_momentum_pre_kg_mps;
    BallCollisionVec2 linear_momentum_post_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_pre_kg_m2ps;
    double angular_momentum_post_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_pre_j;
    double kinetic_energy_post_j;
    double kinetic_energy_ratio;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    bool linear_momentum_within_tolerance;
    bool angular_momentum_within_tolerance;
    bool kinetic_energy_within_tolerance;
} BallRigidMultiSceneResponseSummary2D;

typedef struct BallRigidMultiSceneTimelineSample2D {
    int frame_index;
    double time_s;
    int contact_count;
    BallRigidBody2D bodies[BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS];
} BallRigidMultiSceneTimelineSample2D;

typedef struct BallRigidMultiSceneTimelineFrame2D {
    int frame_index;
    double time_s;
    int contact_count;
    BallRigidBody2D bodies[BALL_RIGID_MULTI_SCENE_MAX_BODY_DESCRIPTORS];
    BallRigidMultiSceneContactRecord2D contacts[BALL_RIGID_MULTI_SCENE_MAX_CONTACTS];
} BallRigidMultiSceneTimelineFrame2D;

typedef struct BallRigidMultiSceneTimelineSummary2D {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    BallRigidSolverConfig2D solver_config;
    int frame_count;
    int fixed_tick_hz;
    double fixed_dt_s;
    int sample_stride;
    int sample_count;
    BallRigidMultiSceneTimelineSample2D samples[BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_SAMPLES];
    int frame_record_count;
    BallRigidMultiSceneTimelineFrame2D frames[BALL_RIGID_MULTI_SCENE_TIMELINE_MAX_FRAMES];
    int first_contact_frame;
    double first_contact_time_s;
    int frames_with_contacts;
    int max_contact_count;
    int final_contact_count;
    double final_max_overlap_m;
    int total_contacts_solved;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    BallCollisionVec2 linear_momentum_initial_kg_mps;
    BallCollisionVec2 linear_momentum_final_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_initial_kg_m2ps;
    double angular_momentum_final_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_initial_j;
    double kinetic_energy_final_j;
    double kinetic_energy_ratio;
    bool linear_momentum_within_tolerance;
    bool angular_momentum_within_tolerance;
    bool kinetic_energy_within_tolerance;
    bool final_clear;
} BallRigidMultiSceneTimelineSummary2D;

bool ball_rigid_agent_scene_expectation_init(
    const char* set_name,
    BallRigidAgentSceneExpectation2D* out_expectation);
bool ball_rigid_agent_scene_expectation_validate(
    const BallRigidAgentSceneExpectation2D* expectation);
bool ball_rigid_agent_scene_expectation_write_summary(
    const BallRigidAgentSceneExpectation2D* expectation,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_multi_scene_descriptor_summary_init(
    const char* set_name,
    BallRigidMultiSceneDescriptorSummary2D* out_summary);
bool ball_rigid_multi_scene_descriptor_write_summary(
    const BallRigidMultiSceneDescriptorSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_multi_scene_contact_census_init(
    const char* set_name,
    BallRigidMultiSceneContactCensus2D* out_census);
bool ball_rigid_multi_scene_contact_census_write_summary(
    const BallRigidMultiSceneContactCensus2D* census,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_multi_scene_pair_candidate_summary_init(
    const char* set_name,
    BallRigidMultiScenePairCandidateSummary2D* out_summary);
bool ball_rigid_multi_scene_pair_candidate_write_summary(
    const BallRigidMultiScenePairCandidateSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_multi_scene_broadphase_filter_review_init(
    const char* set_name,
    BallRigidMultiSceneBroadphaseFilterReview2D* out_review);
bool ball_rigid_multi_scene_broadphase_filter_review_write_summary(
    const BallRigidMultiSceneBroadphaseFilterReview2D* review,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_multi_scene_filtered_candidate_summary_init(
    const char* set_name,
    BallRigidMultiSceneFilteredCandidateSummary2D* out_summary);
bool ball_rigid_multi_scene_filtered_candidate_write_summary(
    const BallRigidMultiSceneFilteredCandidateSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_multi_scene_filtered_contact_census_init(
    const char* set_name,
    BallRigidMultiSceneFilteredContactCensus2D* out_census);
bool ball_rigid_multi_scene_filtered_contact_census_write_summary(
    const BallRigidMultiSceneFilteredContactCensus2D* census,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_multi_scene_part_collection_review_init(
    const char* set_name,
    BallRigidMultiScenePartCollectionReview2D* out_review);
bool ball_rigid_multi_scene_part_collection_review_write_summary(
    const BallRigidMultiScenePartCollectionReview2D* review,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_multi_scene_response_summary_init(
    const char* set_name,
    BallRigidMultiSceneResponseSummary2D* out_summary);
bool ball_rigid_multi_scene_response_write_summary(
    const BallRigidMultiSceneResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_multi_scene_timeline_summary_init(
    const char* set_name,
    BallRigidMultiSceneTimelineSummary2D* out_summary);
bool ball_rigid_multi_scene_timeline_write_summary(
    const BallRigidMultiSceneTimelineSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
