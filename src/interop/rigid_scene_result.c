#include "interop/rigid_scene_result.h"
#include "core_scene_compile.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static const CoreSceneRigidBinding *binding(const BallRigidSceneRuntime *s,
                                            size_t i) {
  return &s->contract.bindings[s->binding_indices[i]];
}
static size_t ordered_index(const BallRigidSceneRuntime *s, size_t rank) {
  return (size_t)(s->world->bodies[rank] - s->bodies);
}
static cJSON *initial_body(const BallRigidSceneRuntime *s, size_t index) {
  const CoreSceneRigidBinding *b = binding(s, index);
  const BallRigidBody3D *state = &s->bodies[index].body;
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "object_id", b->object_id);
  cJSON_AddNumberToObject(j, "body_id", b->body_id);
  cJSON_AddStringToObject(j, "role", state->is_static ? "static" : "dynamic");
  cJSON_AddStringToObject(j, "collision_asset_id", b->asset_id);
  cJSON_AddStringToObject(j, "source_asset_id", b->source_id);
  cJSON_AddStringToObject(j, "mesh_asset_id", b->mesh_id);
  cJSON_AddStringToObject(j, "source_sha256", b->source_sha256);
  cJSON_AddStringToObject(j, "collision_sha256", b->collision_sha256);
  cJSON_AddItemToObject(j, "source_center_m",
                        cJSON_CreateDoubleArray(b->source_center_m, 3));
  cJSON_AddItemToObject(j, "principal_to_source",
                        cJSON_CreateDoubleArray(b->principal_to_source, 9));
  cJSON_AddItemToObject(j, "orientation_wxyz",
                        cJSON_CreateDoubleArray(b->orientation_wxyz, 4));
  cJSON_AddItemToObject(j, "linear_velocity_mps",
                        cJSON_CreateDoubleArray(b->linear_velocity_mps, 3));
  cJSON_AddItemToObject(j, "angular_velocity_radps",
                        cJSON_CreateDoubleArray(b->angular_velocity_radps, 3));
  double position[] = {state->position_m.x, state->position_m.y,
                       state->position_m.z};
  cJSON_AddItemToObject(j, "position_m", cJSON_CreateDoubleArray(position, 3));
  cJSON_AddNumberToObject(j, "mass_kg", b->mass_kg);
  cJSON_AddItemToObject(j, "principal_inertia_kgm2",
                        cJSON_CreateDoubleArray(b->principal_inertia_kgm2, 3));
  cJSON_AddNumberToObject(j, "restitution", b->restitution);
  cJSON_AddNumberToObject(j, "friction", b->friction);
  if (b->rolling_resistance_length_m > 0) cJSON_AddNumberToObject(j,"rolling_resistance_length_m",b->rolling_resistance_length_m);
  if (b->torsional_resistance_length_m > 0) cJSON_AddNumberToObject(j,"torsional_resistance_length_m",b->torsional_resistance_length_m);
  return j;
}
cJSON *ball_rigid_scene_result_describe(const BallRigidSceneRuntime *s) {
  if (!s || s->faulted || s->loop.tick_index || !s->body_count)
    return NULL;
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "schema", "core_rigid_physical_input_v1");
  cJSON_AddStringToObject(j, "scene_id", s->contract.scene_id);
  cJSON_AddStringToObject(j, "coordinate_system", "right_handed_z_up_meters");
  cJSON_AddStringToObject(j, "quaternion_order", "wxyz");
  cJSON_AddNumberToObject(j, "rate_numerator", s->contract.rate_numerator);
  cJSON_AddNumberToObject(j, "rate_denominator", s->contract.rate_denominator);
  cJSON_AddNumberToObject(j, "origin_tick", 0);
  cJSON_AddNumberToObject(j, "end_tick", s->contract.end_tick);
  cJSON_AddItemToObject(j, "gravity_mps2",
                        cJSON_CreateDoubleArray(s->contract.gravity_mps2, 3));
  cJSON_AddStringToObject(j, "contact_policy",
                          s->contract.contact_policy==CORE_SCENE_RIGID_CONTACT_ZERO_CUTOFF
                            ? "min_restitution_geometric_friction_zero_cutoff_v1"
                            : "min_restitution_geometric_friction_v1");
  if(s->contract.integration_policy==CORE_SCENE_RIGID_INTEGRATION_BOUNDED_SUBSEGMENTS)
    cJSON_AddStringToObject(j,"integration_policy","bounded_subsegments_v1");
  cJSON *bodies = cJSON_AddArrayToObject(j, "bindings");
  for (size_t rank = 0; rank < s->body_count; ++rank)
    cJSON_AddItemToArray(bodies, initial_body(s, ordered_index(s, rank)));
  char *bytes = cJSON_PrintUnformatted(j);
  if (!bytes) {
    cJSON_Delete(j);
    return NULL;
  }
  char digest[65];
  core_scene_compile_sha256(bytes, strlen(bytes), digest);
  cJSON *result = cJSON_CreateObject();
  cJSON_AddStringToObject(result, "schema", "ball_rigid_scene_description_v1");
  cJSON_AddStringToObject(result, "engine_sha256",
                          BALL_RIGID_SCENE_ENGINE_SHA256);
  cJSON_AddStringToObject(result, "physical_input_sha256", digest);
  cJSON_AddItemToObject(result, "physical_input", j);
  cJSON_AddStringToObject(result, "physical_input_canonical", bytes);
  free(bytes);
  return result;
}
static cJSON *frame(const BallRigidSceneRuntime *s, bool contact_release) {
  cJSON *j = ball_rigid_scene_runtime_snapshot(s);
  /* Portable poses/contacts retain the exact established frame contract.
   * Subsegment diagnostics remain available in the diagnostic producer. */
  cJSON_DeleteItemFromObjectCaseSensitive(j,"integration");
  /* cJSON's approximate 15-digit print check can lose a few ULPs after 8 s.
   * Result admission requires the exact rational tick's binary64 value. Emit
   * that numeric token with round-trip precision, without relaxing validation. */
  char time_token[32];
  snprintf(time_token, sizeof(time_token), "%.17g", s->loop.tick_index / 240.0);
  cJSON_ReplaceItemInObjectCaseSensitive(j, "time_s", cJSON_CreateRaw(time_token));
  cJSON *bodies = cJSON_DetachItemFromObjectCaseSensitive(j, "bodies");
  cJSON *sorted = cJSON_AddArrayToObject(j, "bodies");
  for (size_t rank = 0; rank < s->body_count; ++rank) {
    size_t index = ordered_index(s, rank);
    cJSON *original = cJSON_GetArrayItem(bodies, (int)index);
    cJSON_AddItemToArray(sorted, cJSON_Duplicate(original, true));
  }
  cJSON_Delete(bodies);
  cJSON *contacts = cJSON_AddArrayToObject(j, "contacts");
  if (s->contact_events) {
    const BallRigidSceneContactEvents *trace = s->contact_events;
    cJSON *events = cJSON_AddArrayToObject(j, "contact_events");
    for (size_t i = 0; i < trace->count; ++i) {
      const BallRigidSceneContactEvent *event = &trace->events[i];
      cJSON *row = cJSON_CreateObject();
      cJSON_AddItemToArray(events, row);
      cJSON_AddNumberToObject(row, "body_a_id", event->body_a_id);
      cJSON_AddNumberToObject(row, "body_b_id", event->body_b_id);
      cJSON_AddNumberToObject(row, "offset_s", event->offset_s);
      const double normal[] = {event->normal.x, event->normal.y, event->normal.z};
      cJSON_AddItemToObject(row, "normal_from_a_to_b", cJSON_CreateDoubleArray(normal, 3));
      const BallCollisionVec3 p = event->manifold_point_m;
      const double point[] = {p.x, p.y, p.z};
      cJSON_AddItemToObject(row, "manifold_point_m", cJSON_CreateDoubleArray(point, 3));
      cJSON_AddNumberToObject(row, "before_mps", event->release.before_mps);
      cJSON_AddNumberToObject(row, "after_mps", event->release.after_mps);
      if (event->gap_m > 0) {
        cJSON_AddNumberToObject(row, "separation_offset_s", event->separation_offset_s);
        cJSON_AddNumberToObject(row, "separation_gap_m", event->gap_m);
      }
    }
    if (trace->truncated)
      cJSON_AddBoolToObject(j, "contact_events_truncated", true);
  }
  const BallRigid3DCompoundWorldStepResult *r = &s->world->last_result;
  for (size_t i = 0; i < r->constraints_solved; ++i) {
    const BallRigid3DCompoundWorldConstraintResult *c = &r->constraints[i];
    cJSON *a = cJSON_CreateObject();
    cJSON_AddNumberToObject(a, "body_a_id", c->body_a_id);
    cJSON_AddNumberToObject(a, "body_b_id", c->body_b_id);
    cJSON_AddNumberToObject(a, "cluster", c->manifold_cluster_index);
    cJSON_AddNumberToObject(a, "points", c->manifold.point_count);
    cJSON_AddNumberToObject(a, "normal_impulse_kg_mps",
                            c->solver.solved_impulse_kg_mps);
    cJSON_AddNumberToObject(a, "tangent_impulse_kg_mps",
                            c->solver.solved_tangent_impulse_kg_mps);
    cJSON_AddNumberToObject(a, "maximum_penetration_m",
                            c->solver.max_penetration_depth_m);
    if (contact_release && c->solver.normal_release.samples) {
      const BallRigid3DContactNormalRelease *release = &c->solver.normal_release;
      cJSON *sample = cJSON_AddObjectToObject(a, "normal_release");
      cJSON_AddNumberToObject(sample, "samples", release->samples);
      cJSON_AddNumberToObject(sample, "before_mps", release->before_mps);
      cJSON_AddNumberToObject(sample, "after_mps", release->after_mps);
    }
    cJSON_AddItemToArray(contacts, a);
  }
  return j;
}
static cJSON *record(BallRigidSceneRuntime *s, unsigned ticks, bool contact_release) {
  if (!s || !ticks || ticks > s->contract.end_tick)
    return NULL;
  cJSON *j = ball_rigid_scene_result_describe(s);
  if (!j)
    return NULL;
  cJSON_ReplaceItemInObjectCaseSensitive(
      j, "schema", cJSON_CreateString(contact_release
          ? "ball_rigid_motion_contact_release_v1" : "core_rigid_motion_result_v1"));
  cJSON_AddNumberToObject(j, "endpoint_tick", ticks);
  BallRigidSceneContactEvents trace = {0};
  if (contact_release && s->bounded_subsegments)
    s->contact_events = &trace;
  cJSON *frames = cJSON_AddArrayToObject(j, "frames");
  cJSON_AddItemToArray(frames, frame(s, contact_release));
  for (unsigned i = 0; i < ticks; ++i) {
    if (!ball_rigid_scene_runtime_step(s)) {
      s->contact_events = NULL;
      cJSON_Delete(j);
      return NULL;
    }
    cJSON_AddItemToArray(frames, frame(s, contact_release));
  }
  s->contact_events = NULL;
  return j;
}

cJSON *ball_rigid_scene_result_record(BallRigidSceneRuntime *s, unsigned ticks) {
  return record(s, ticks, false);
}

cJSON *ball_rigid_scene_result_record_contact_release(BallRigidSceneRuntime *s, unsigned ticks) {
  return record(s, ticks, true);
}
