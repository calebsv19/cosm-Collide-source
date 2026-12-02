#ifndef BALL_RIGID_SCENE_RUNTIME_H
#define BALL_RIGID_SCENE_RUNTIME_H
#include "core_sim.h"
#include "interop/rigid_scene_assets.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
/* Reduced-coordinate support identity; copied with the tick transaction. */
typedef struct BallRigidSceneAngularSupport {
  int mode, moving_id, fixed_id; /* 1: pinned edge, 2: supported torsion */
  BallCollisionVec3 up, tangent, axis, pivot, offset;
  BallCollisionQuat3D orientation;
  double theta, omega, inertia, mass, gravity, resistance, friction;
  double initial_energy, reference_energy, dissipated_energy;
} BallRigidSceneAngularSupport;
/* Planar sliding on a finite donor edge; no fixed material point is pinned. */
typedef struct BallRigidSceneSlidingEdgeState {
  bool active;
  int moving_id, fixed_id;
  BallCollisionVec3 up, tangent, axis, pivot;
  BallCollisionQuat3D orientation;
  double half_width, height, mass, inertia, gravity, friction;
  double x, vx, theta, omega;
  unsigned long switch_tick;
  double switch_time;
  bool detached;
  unsigned long departure_tick;
  double departure_time, flight_time;
} BallRigidSceneSlidingEdgeState;
/* Sliding leading-edge support after a retained detached landing. */
typedef struct BallRigidSceneLandingState {
  bool active;
  int receiver_id;
  unsigned long tick;
  double time, x, vx, theta, omega;
  bool flat;
  unsigned long face_tick;
  double face_time;
} BallRigidSceneLandingState;
/* Private continuation identity; staged and committed with its native tick. */
typedef struct BallRigidSceneGravityContactState {
  bool active;
  BallRigidSceneAngularSupport angular;
  BallRigidSceneSlidingEdgeState sliding_edge;
  BallRigidSceneLandingState landing;
  int body_a_id, body_b_id;
  size_t child_a, child_b;
  BallCollisionVec3 normal;
  double initial_energy_J, energy_reference_J, cumulative_work_J;
} BallRigidSceneGravityContactState;
typedef struct BallRigidSceneSubsegmentStats {
 unsigned segments,attempts,events;
 double integrated_seconds,maximum_segment_seconds,segment_seconds_squared,maximum_point_travel_m;
} BallRigidSceneSubsegmentStats;
enum { BALL_RIGID_SCENE_CONTACT_EVENT_CAPACITY = 64 };
typedef struct BallRigidSceneContactEvent {
  int body_a_id, body_b_id;
  double offset_s, separation_offset_s, gap_m;
  double following_separation_offset_s, following_gap_m;
  BallCollisionVec3 normal, manifold_point_m;
  BallRigid3DContactNormalRelease release;
} BallRigidSceneContactEvent;
typedef struct BallRigidSceneContactEvents {
  size_t count, distance_queries;
  double segment_offset_s;
  bool truncated;
  BallRigidSceneContactEvent events[BALL_RIGID_SCENE_CONTACT_EVENT_CAPACITY];
} BallRigidSceneContactEvents;
/* Owns stable asset addresses. Never copy this owner by value. */
typedef struct BallRigidSceneRuntime {
  BallRigidSceneAsset assets[BALL_RIGID_SCENE_MAX_ASSETS];
  size_t asset_count, body_count;
  CoreSceneRigidContract contract;
  size_t binding_indices[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  BallRigid3DCompoundBody bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  BallRigid3DCompoundConstraintWorld *world;
  BallRigid3DCompoundWorldConfig config;
  CoreSimLoopState loop;
  double displacement_limit_m, radius_m[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  BallRigidSceneGravityContactState gravity_contact;
  bool decomposition_energy_gate;
  double decomposition_initial_energy_J;
  bool bounded_subsegments;
  BallRigidSceneSubsegmentStats subsegments;
  BallRigidSceneContactEvents *contact_events;
  bool faulted;
  char error[192];
} BallRigidSceneRuntime;
BallRigidSceneRuntime *ball_rigid_scene_runtime_open(const char *scene,
                                                     const char *asset_set);
bool ball_rigid_scene_runtime_enable_subsegments(BallRigidSceneRuntime*);
void ball_rigid_scene_runtime_free(BallRigidSceneRuntime *owner);
bool ball_rigid_scene_runtime_step(BallRigidSceneRuntime *owner);
cJSON *ball_rigid_scene_runtime_snapshot(const BallRigidSceneRuntime *owner);
cJSON *ball_rigid_scene_verified_catalog(const char *asset_set, char *error,
                                         size_t size);
#endif
