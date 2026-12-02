#include "interop/rigid_scene_subsegments.h"
#include "core_scene_rigid_result.h"
#include "interop/rigid_scene_runtime.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_decomposition_gate.h"
#include "interop/rigid_scene_contact_advance.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include "interop/rigid_scene_contact_recovery.h"
#include "interop/rigid_scene_contact_resistance.h"
#include "core_scene_rigid_json.h"
#include "interop/collision_scene_owner.h"
#include "physics/rigid3d/rigid_gravity_frame_3d.h"
#include "interop/rigid_scene_proxy_asset.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool fail(BallRigidSceneRuntime *s, const char *message) {
  snprintf(s->error, sizeof(s->error), "%s", message);
  return false;
}
static cJSON *get(const cJSON *j, const char *k) {
  return cJSON_GetObjectItemCaseSensitive(j, k);
}
static const char *string(const cJSON *j) {
  return cJSON_IsString(j) ? j->valuestring : "";
}
static BallCollisionVec3 vec(const double *v) {
  return (BallCollisionVec3){v[0], v[1], v[2]};
}
static double norm(BallCollisionVec3 v) {
  return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}
static cJSON *vector(BallCollisionVec3 v) {
  double a[] = {v.x, v.y, v.z};
  return cJSON_CreateDoubleArray(a, 3);
}
static bool load_assets(BallRigidSceneRuntime *s, const char *set) {
  char *raw = ball_scene_read_file(set, 1048576);
  cJSON *j = raw ? ball_scene_json_parse(raw) : NULL;
  free(raw);
  cJSON *assets = get(j, "assets");
  bool ok = j && cJSON_GetArraySize(j) == 2 &&
            !strcmp(string(get(j, "schema")), "ball_rigid_asset_set_v1") &&
            cJSON_IsArray(assets) && cJSON_GetArraySize(assets) > 0 &&
            cJSON_GetArraySize(assets) <= BALL_RIGID_SCENE_MAX_ASSETS;
  char parent[1024];
  if (strlen(set) >= sizeof(parent))
    ok = false;
  else {
    strcpy(parent, set);
    char *slash = strrchr(parent, '/');
    if (slash)
      *slash = 0;
    else
      strcpy(parent, ".");
  }
  for (int i = 0; ok && i < cJSON_GetArraySize(assets); ++i) {
    const cJSON *a = cJSON_GetArrayItem(assets, i);
    const char *id = string(get(a, "asset_id"));
    const char *root = string(get(a, "root"));
    const cJSON *policy_item=get(a,"collision_model");
    const char *policy=policy_item?string(policy_item):NULL;
    ok = cJSON_IsObject(a) && (cJSON_GetArraySize(a) == 2 ||
         (cJSON_GetArraySize(a)==3&&policy&&(!strcmp(policy,"surface_parts_v1")||!strcmp(policy,"surface_fitted64_v1")||!strcmp(policy,"filled_envelope_v1")))) && *root &&
         strlen(root) < 64 && strcmp(root, ".") && strcmp(root, "..");
    for (const char *c = root; ok && *c; ++c)
      ok = (*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') ||
           (*c >= '0' && *c <= '9') || *c == '_' || *c == '-';
    for (size_t k = 0; ok && k < s->asset_count; ++k)
      ok = strcmp(id, s->assets[k].metadata.id) != 0;
    char directory[1200];
    snprintf(directory, sizeof(directory), "%s/%s", parent, root);
    if (ok)
      ok =
          ball_rigid_scene_asset_load_with_policy(directory, id, policy, &s->assets[s->asset_count],
                                      s->error, sizeof(s->error));
    if (ok)
      ++s->asset_count;
  }
  cJSON_Delete(j);
  return ok || fail(s, "asset_set_or_verified_asset");
}
static cJSON *catalog(const BallRigidSceneRuntime *s) {
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "schema", "core_rigid_asset_metadata_v1");
  cJSON *a = cJSON_AddArrayToObject(j, "assets");
  for (size_t i = 0; i < s->asset_count; ++i)
    cJSON_AddItemToArray(a, ball_rigid_scene_asset_metadata(&s->assets[i]));
  return j;
}
cJSON *ball_rigid_scene_verified_catalog(const char *path, char *error,
                                         size_t n) {
  BallRigidSceneRuntime *s = calloc(1, sizeof(*s));
  if (!s)
    return NULL;
  cJSON *result = load_assets(s, path) ? catalog(s) : NULL;
  if(result){
  cJSON *models=cJSON_CreateArray();
  for(size_t i=0;i<s->asset_count;i++){cJSON *m=ball_rigid_scene_proxy_metadata(&s->assets[i]);if(m)cJSON_AddItemToArray(models,m);}
  if(cJSON_GetArraySize(models))cJSON_AddItemToObject(result,"collision_models",models);else cJSON_Delete(models);
  }
  if (!result && error && n)
    snprintf(error, n, "%s", s->error);
  ball_rigid_scene_runtime_free(s);
  return result;
}
void ball_rigid_scene_runtime_free(BallRigidSceneRuntime *s) {
  if (!s)
    return;
  for (size_t i = 0; i < s->asset_count; ++i)
    ball_rigid_scene_asset_free(&s->assets[i]);
  free(s->world);
  free(s);
}
static bool admit(BallRigidSceneRuntime *s, const char *scene) {
  char *raw = ball_scene_read_file(scene, 1048576);
  cJSON *j = catalog(s);
  char *metadata = cJSON_PrintUnformatted(j);
  cJSON_Delete(j);
  CoreSceneRigidDiagnostic d = {0};
  CoreResult result = core_scene_rigid_json_read(
      raw, raw ? strlen(raw) : 0, metadata, metadata ? strlen(metadata) : 0,
      (CoreSceneRigidLimits){BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES,
                             BALL_RIGID3D_COMPOUND_WORLD_MAX_PAIRS, BALL_RIGID_SCENE_RUNTIME_CHILDREN},
      &s->contract, &d);
  free(raw);
  free(metadata);
  if (result.code != CORE_OK)
    return fail(s, d.code);
  const CoreSceneRigidContract *c = &s->contract;
  if (c->rate_numerator != 240 || c->rate_denominator != 1 ||
      c->end_tick > CORE_SCENE_RIGID_RESULT_TICKS)
    return fail(s, "native_rate_or_duration_budget");
  s->world = calloc(1, sizeof(*s->world));
  if (!s->world)
    return fail(s, "world_allocation");
  ball_rigid3d_compound_constraint_world_init(s->world);
  s->config = ball_rigid3d_compound_world_default_config();
  s->config.candidate_pair_limit = BALL_RIGID3D_COMPOUND_WORLD_MAX_PAIRS;
  /* Preserve rigid impulse response; the finite gravity-room overlap clamp
   * is a presentation/stabilization policy, not this adapter's contact law. */
  s->config.finalize_static_overlap_velocity = false;
  /* Imported rigid scenes require geometric contact witnesses; the legacy
   * gravity-room 25mm support band can apply impulses above the actual floor. */
  s->config.bound_static_support_to_contact_depth = true;
  /* Accepted angular drift is integrated from contact-solved velocity below;
   * this profile does not mix an independent angular position correction. */
  s->config.pair_solver.enable_angular_position_correction = false;
  if(c->contact_policy==CORE_SCENE_RIGID_CONTACT_ZERO_CUTOFF) {
    s->config.pair_solver.restitution_velocity_threshold_mps=0;
    s->config.orient_static_support_normal=false;
  }
  BallCollisionVec3 gravity = vec(c->gravity_mps2);
  if (norm(gravity) > 50)
    return fail(s, "gravity_budget");
  if (norm(gravity) > 0 &&
      !ball_rigid_gravity_support_up_3d(gravity, &s->config.support_up))
    return fail(s, "gravity_support_frame");
  s->displacement_limit_m = 1e100;
  for (size_t k = 0; k < c->binding_count; ++k) {
    const CoreSceneRigidBinding *b = &c->bindings[k];
    if (b->role == CORE_SCENE_RIGID_VISUAL_ONLY)
      continue;
    if (b->body_id > INT_MAX)
      return fail(s, "native_body_id_range");
    size_t ai = 0, oi = 0;
    while (ai < s->asset_count &&
           strcmp(s->assets[ai].metadata.id, b->asset_id))
      ++ai;
    while (oi < c->object_count && strcmp(c->objects[oi].id, b->object_id))
      ++oi;
    if (ai == s->asset_count || oi == c->object_count)
      return fail(s, "verified_reference");
    BallRigidSceneAsset *a = &s->assets[ai];
    size_t index = s->body_count;
    BallRigid3DCompoundBody *body = &s->bodies[index];
    BallCollisionQuat3D q = {b->orientation_wxyz[0], b->orientation_wxyz[1],
                             b->orientation_wxyz[2], b->orientation_wxyz[3]};
    BallRigidBodyMaterial3D material = {b->restitution, b->friction};
    bool ok = b->role == CORE_SCENE_RIGID_STATIC
                  ? ball_rigid3d_compound_body_init_static(
                        body, (int)b->body_id, &a->compound,
                        vec(c->objects[oi].position), q, material)
                  : ball_rigid3d_compound_body_init_dynamic(
                        body, (int)b->body_id, &a->compound,
                        vec(c->objects[oi].position),
                        vec(b->linear_velocity_mps), b->mass_kg, material);
    if (!ok)
      return fail(s, "native_body_admission");
    if(a->static_surface.source){if(b->role!=CORE_SCENE_RIGID_STATIC)return fail(s,"static_surface_dynamic_role");body->static_surface=&a->static_surface;}
    body->analytic_sphere_radius_m=a->sphere_radius_m;
    if(a->sphere_radius_m>0)body->body.shape=ball_collision_shape_3d_sphere(a->sphere_radius_m);
    if(a->sphere_radius_m>0 && !body->body.is_static) {
      double moment=.4*b->mass_kg*a->sphere_radius_m*a->sphere_radius_m;
      body->body.inertia_kg_m2=ball_collision_vec3(moment,moment,moment);
      body->body.inverse_inertia=ball_collision_vec3(1/moment,1/moment,1/moment);
    }
    body->body.orientation = q;
    body->body.angular_velocity_radps = vec(b->angular_velocity_radps);
    if (!ball_rigid3d_compound_body_validate(body) ||
        !ball_rigid3d_compound_constraint_world_add_body(s->world, body))
      return fail(s, "native_world_admission");
    s->binding_indices[index] = k;
    /* Limit per-tick swept distance to 1/4 of the thinnest source AABB.
     * This is a conservative admission budget, not continuous collision proof.
     */
    double lo[3] = {INFINITY, INFINITY, INFINITY},
           hi[3] = {-INFINITY, -INFINITY, -INFINITY};
    for (size_t v = 0; v < a->visible.vertex_count; ++v) {
      CoreObjectVec3 p = a->visible.vertices[v].position;
      double xyz[] = {p.x, p.y, p.z};
      for (int axis = 0; axis < 3; ++axis) {
        lo[axis] = fmin(lo[axis], xyz[axis]);
        hi[axis] = fmax(hi[axis], xyz[axis]);
      }
      BallCollisionVec3 delta = {p.x - a->frame.source_center_m.x,
                                 p.y - a->frame.source_center_m.y,
                                 p.z - a->frame.source_center_m.z};
      s->radius_m[index] = fmax(s->radius_m[index], norm(delta));
    }
    for (int axis = 0; axis < 3; ++axis)
      s->displacement_limit_m =
          fmin(s->displacement_limit_m, (hi[axis] - lo[axis]) / 4);
    if(a->approximate_collision){s->radius_m[index]=fmax(s->radius_m[index],a->proxy_radius_m);s->displacement_limit_m=fmin(s->displacement_limit_m,a->proxy_minimum_extent_m/4);}
    ++s->body_count;
  }
  const char *work_error = NULL;
  if (!ball_rigid_scene_candidate_work_admit(s->world, 0,
          s->config.child_aabb_padding_m, &work_error)) return fail(s, work_error);
  CoreSimStepPolicy policy = {1.0 / 240.0, 1, true};
  if (!core_sim_loop_init(&s->loop, &policy))
    return fail(s, "fixed_step_policy");
  ball_rigid_scene_decomposition_energy_init(s);
  core_sim_loop_set_paused(&s->loop, true);
  return true;
}
BallRigidSceneRuntime *ball_rigid_scene_runtime_open(const char *scene,
                                                     const char *assets) {
  BallRigidSceneRuntime *s = calloc(1, sizeof(*s));
  if (!s)
    return NULL;
  if (!load_assets(s, assets) || !admit(s, scene))
    s->faulted = true;
  if(!s->faulted && s->contract.integration_policy==CORE_SCENE_RIGID_INTEGRATION_BOUNDED_SUBSEGMENTS &&
     !ball_rigid_scene_runtime_enable_subsegments(s))s->faulted=true;
  return s;
}
static bool stage_tick(void *context, const CoreSimTickContext *tick,
                       CoreSimPassOutcome *outcome) {
  BallRigidSceneRuntime *s = context;
  BallRigid3DCompoundConstraintWorld *staged = malloc(sizeof(*staged));
  BallRigid3DCompoundBody bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  bool ok = staged != NULL;
  BallRigidSceneGravityContactState contact=s->gravity_contact;
  BallRigidSceneSubsegmentStats segments={0};
  if (ok) {
    *staged = *s->world;
    memcpy(bodies, s->bodies, sizeof(bodies));
    for (size_t i = 0; i < s->body_count; ++i)
      staged->bodies[i] = &bodies[s->world->bodies[i] - s->bodies];
  }
  if(ok) {
    const char *error=NULL;
    if(s->bounded_subsegments)ok=ball_rigid_scene_subsegments(s,staged,tick->dt_seconds,(unsigned long)tick->tick_index+1,&segments,&error);
    else ok=ball_rigid_scene_partitioned_advance(s,staged,tick->dt_seconds,
        (unsigned long)tick->tick_index+1,&contact,&error);
    if(!ok) fail(s,error);
  }
  if (ok) {
    const char *error=NULL;
    ok=ball_rigid_scene_decomposition_gate(s,staged,&error);
    if(!ok) fail(s,error);
  }
  for (size_t i = 0; ok && i < s->body_count; ++i) {
    ok = ball_rigid3d_compound_body_validate(&bodies[i]);
    if (ok && s->bodies[i].body.is_static)
      ok = !memcmp(&bodies[i], &s->bodies[i], sizeof(bodies[i]));
  }
  if (ok) {
    if(s->bounded_subsegments)s->subsegments=segments;
    s->gravity_contact=contact;
    memcpy(s->bodies, bodies, sizeof(bodies));
    *s->world = *staged;
    for (size_t i = 0; i < s->body_count; ++i)
      s->world->bodies[i] = &s->bodies[staged->bodies[i] - bodies];
  } else {
    if (!s->error[0])
      fail(s, "native_tick_refused");
    outcome->status = CORE_SIM_STATUS_PASS_FAILED;
  }
  free(staged);
  return ok;
}
bool ball_rigid_scene_runtime_enable_subsegments(BallRigidSceneRuntime *s){
 if(!s||s->faulted||s->loop.tick_index!=0)return false;
 s->bounded_subsegments=true;
 s->contract.integration_policy=CORE_SCENE_RIGID_INTEGRATION_BOUNDED_SUBSEGMENTS;return true;
}
bool ball_rigid_scene_runtime_step(BallRigidSceneRuntime *s) {
  if (!s || s->faulted || s->loop.tick_index >= s->contract.end_tick)
    return false;
  CoreSimLoopState before = s->loop;
  const CoreSimPassDescriptor pass = {1, "staged_native_world", stage_tick};
  const CoreSimPassOrder order = {&pass, 1};
  core_sim_loop_request_single_step(&s->loop);
  const CoreSimFrameRequest request = {0, s, &order};
  CoreSimFrameOutcome result = core_sim_loop_advance(&s->loop, &request);
  if (result.status != CORE_SIM_STATUS_OK || result.ticks_executed != 1) {
    s->loop = before;
    s->faulted = true;
    return false;
  }
  return true;
}
cJSON *ball_rigid_scene_runtime_snapshot(const BallRigidSceneRuntime *s) {
  cJSON *j = cJSON_CreateObject();
  cJSON_AddNumberToObject(j, "tick", (double)s->loop.tick_index);
  cJSON_AddNumberToObject(j, "time_s", s->loop.tick_index / 240.0);
  if(s->bounded_subsegments){
    cJSON *a=cJSON_AddObjectToObject(j,"integration");
    cJSON_AddNumberToObject(a,"segments",s->subsegments.segments);
    cJSON_AddNumberToObject(a,"attempts",s->subsegments.attempts);
    cJSON_AddNumberToObject(a,"events",s->subsegments.events);
    cJSON_AddNumberToObject(a,"integrated_seconds",s->subsegments.integrated_seconds);
    cJSON_AddNumberToObject(a,"maximum_segment_seconds",s->subsegments.maximum_segment_seconds);
    cJSON_AddNumberToObject(a,"segment_seconds_squared",s->subsegments.segment_seconds_squared);
    cJSON_AddNumberToObject(a,"maximum_point_travel_m",s->subsegments.maximum_point_travel_m);
  }
  cJSON *bodies = cJSON_AddArrayToObject(j, "bodies");
  for (size_t i = 0; i < s->body_count; ++i) {
    const BallRigidBody3D *b = &s->bodies[i].body;
    cJSON *a = cJSON_CreateObject();
    cJSON_AddStringToObject(
        a, "object_id", s->contract.bindings[s->binding_indices[i]].object_id);
    cJSON_AddNumberToObject(a, "body_id", b->id);
    cJSON_AddBoolToObject(a, "static", b->is_static);
    cJSON_AddItemToObject(a, "position_m", vector(b->position_m));
    double q[] = {b->orientation.w, b->orientation.x, b->orientation.y,
                  b->orientation.z};
    cJSON_AddItemToObject(a, "orientation_wxyz", cJSON_CreateDoubleArray(q, 4));
    cJSON_AddItemToObject(a, "velocity_mps", vector(b->velocity_mps));
    cJSON_AddItemToObject(a, "angular_velocity_radps",
                          vector(b->angular_velocity_radps));
    cJSON_AddItemToArray(bodies, a);
  }
  if (s->world) {
    const BallRigid3DCompoundWorldStepResult *r = &s->world->last_result;
    cJSON_AddNumberToObject(j, "constraints_solved", r->constraints_solved);
    cJSON_AddNumberToObject(j, "impulse_kg_mps", r->solved_impulse_kg_mps);
    cJSON_AddNumberToObject(j, "maximum_penetration_m",
                            r->maximum_penetration_m);
  }
  return j;
}
