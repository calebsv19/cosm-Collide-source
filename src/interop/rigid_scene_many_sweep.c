#include "interop/rigid_scene_many_sweep.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_sweep_response.h"
#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static double norm(BallCollisionVec3 a) { return hypot(hypot(a.x, a.y), a.z); }
static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
  return ball_collision_geometry_vec3_add(a, b);
}
static BallCollisionVec3 mul(BallCollisionVec3 a, double k) {
  return ball_collision_geometry_vec3_scale(a, k);
}
static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
  return ball_collision_geometry_vec3_sub(a, b);
}
static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
  return ball_collision_geometry_vec3_dot(a, b);
}
typedef struct Audit {
  double energy;
  BallCollisionVec3 momentum, angular;
} Audit;
static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
  BallCollisionVec3 u = {q.x, q.y, q.z},
                    t = mul(ball_collision_geometry_vec3_cross(u, v), 2);
  return add(v, add(mul(t, q.w), ball_collision_geometry_vec3_cross(u, t)));
}
static Audit audit(const BallRigid3DCompoundConstraintWorld *w, size_t first,
                   size_t second) {
  Audit out = {0};
  for (size_t i = 0; i < w->body_count; i++) {
    if (first != SIZE_MAX && i != first && i != second)
      continue;
    const BallRigidBody3D *b = &w->bodies[i]->body;
    if (b->is_static)
      continue;
    BallCollisionQuat3D q = b->orientation, inverse = {q.w, -q.x, -q.y, -q.z};
    BallCollisionVec3 v = rotate(inverse, b->angular_velocity_radps),
                      p = mul(b->velocity_mps, b->mass_kg),
                      spin = rotate(
                          q, (BallCollisionVec3){v.x * b->inertia_kg_m2.x,
                                                 v.y * b->inertia_kg_m2.y,
                                                 v.z * b->inertia_kg_m2.z});
    out.energy +=
        .5 * (dot(p, b->velocity_mps) + dot(spin, b->angular_velocity_radps));
    out.momentum = add(out.momentum, p);
    out.angular =
        add(out.angular,
            add(spin, ball_collision_geometry_vec3_cross(b->position_m, p)));
  }
  return out;
}
static bool physical(Audit before, Audit after, bool conserve, bool isolated) {
  return isfinite(before.energy) && isfinite(after.energy) &&
         after.energy <= before.energy * (1 + .001) &&
         (!conserve ||
          fabs(after.energy - before.energy) <= before.energy * .001) &&
         (!isolated || (norm(sub(after.momentum, before.momentum)) <= 1e-8 &&
                        norm(sub(after.angular, before.angular)) <= 1e-8));
}
static bool advance(const BallRigidSceneRuntime *s,
                    BallRigid3DCompoundConstraintWorld *w, double dt,
                    double *used, const char **error) {
  if (!ball_rigid_scene_candidate_work_admit(
          w, s->displacement_limit_m,
          fmax(s->config.child_aabb_padding_m, 1e-6), error))
    return false;
  for (size_t i = 0; i < w->body_count; i++) {
    BallRigidBody3D *b = &w->bodies[i]->body;
    if (b->is_static)
      continue;
    size_t owner = ball_rigid_scene_owner_index(s, b->id);
    if (owner == s->body_count)
      return false;
    used[i] += dt * (norm(b->velocity_mps) +
                     (s->bounded_subsegments?ball_rigid_scene_sweep_energy_turn_bound(b):ball_rigid_scene_sweep_turn_bound(b)) * s->radius_m[owner]);
    if (used[i] > s->displacement_limit_m) {
      *error = "discrete_displacement_budget";
      return false;
    }
    b->position_m = add(b->position_m, mul(b->velocity_mps, dt));
    if (!ball_rigid3d_integrate_free_rotation(b, dt))
      return false;
  }
  return true;
}
bool ball_rigid_scene_many_sweep_segment(
    const BallRigidSceneRuntime *s, BallRigid3DCompoundConstraintWorld *w,
    double dt, unsigned long tick, unsigned *shared_events, bool warm_start,
    double *maximum_travel, const char **error) {
  *error = "many_sweep_scope";
  if (w->body_count < 1 ||
      w->body_count > BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES || !isfinite(dt) ||
      dt <= 0)
    return false;
  BallRigidBody3D original[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  BallCollisionAabb3D envelope[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  double used[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES] = {0};
  BallCollisionVec3 gravity = {s->contract.gravity_mps2[0],
                               s->contract.gravity_mps2[1],
                               s->contract.gravity_mps2[2]};
  for (size_t i = 0; i < w->body_count; i++) {
    original[i] = w->bodies[i]->body;
    BallRigidBody3D *b = &w->bodies[i]->body;
    if (!ball_rigid_scene_body_bounds(
            w->bodies[i], b->is_static ? 0 : s->displacement_limit_m,
            &envelope[i]))
      return false;
    if (!b->is_static)
      b->velocity_mps = add(b->velocity_mps, mul(gravity, dt));
  }
  BallRigid3DCompoundWorldStepResult *total = calloc(1, sizeof(*total));
  if (!total)
    return false;
  double remaining = dt;
  bool ok = false;
  unsigned events = shared_events ? *shared_events : 0;
  while (remaining > dt * 1e-12 && events < 64) {
    BallRigidSceneSweepImpact hit;
    if (!ball_rigid_scene_sweep_find(s, w, remaining,
                                     (BallCollisionVec3){0, 0, 0}, &hit, error))
      goto done;
    if (!hit.hit) {
      if (!ball_rigid_scene_contact_drift(s, w, remaining, tick, used, &events,
                                          warm_start, dt - remaining, error))
        goto done;
      if (!(s->bounded_subsegments?ball_rigid_scene_contact_result_append_connected(total,&w->last_result):ball_rigid_scene_contact_result_append(total,&w->last_result)))
        goto done;
      remaining = 0;
      break;
    }
    ++events;
    BallRigid3DCompoundBody *a = w->bodies[hit.body_a],
                            *b = w->bodies[hit.body_b];
    double closing = -dot(sub(b->body.velocity_mps, a->body.velocity_mps),
                          hit.decision.response_normal_from_a_to_b);
    double elapsed = remaining * hit.decision.toi_fraction +
                     hit.decision.support_gap_m / closing;
    *error = "many_sweep_impact_time";
    if (!isfinite(closing) || closing <= 0 || !isfinite(elapsed) ||
        elapsed <= 0 || elapsed > remaining)
      goto done;
    BallRigidBody3D trace_start[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    if (s->contact_events)
      for (size_t i = 0; i < w->body_count; ++i)
        trace_start[i] = w->bodies[i]->body;
    if (!advance(s, w, elapsed, used, error))
      goto done;
    Audit before = audit(w, SIZE_MAX, 0),
          pair_before = audit(w, hit.body_a, hit.body_b);
    BallRigid3DConvexManifoldSolverConfig config;
    if (!ball_rigid_scene_sweep_cold_impulse(s, w, tick, &hit, &config, error))
      goto done;
    Audit after = audit(w, SIZE_MAX, 0),
          pair_after = audit(w, hit.body_a, hit.body_b);
    bool elastic = config.restitution == 1 && !config.enable_friction,
         isolated = !a->body.is_static && !b->body.is_static;
    *error = "many_sweep_impulse_physics";
    if (!physical(before, after, elastic, isolated) ||
        !physical(pair_before, pair_after, elastic, isolated))
      goto done;
    if (s->contact_events)
      ball_rigid_scene_record_contact_events(s, w, trace_start, dt - remaining, elapsed);
    if (!(s->bounded_subsegments?ball_rigid_scene_contact_result_append_connected(total,&w->last_result):ball_rigid_scene_contact_result_append(total,&w->last_result)))
      goto done;
    remaining -= elapsed;
  }
  *error = "many_sweep_event_budget";
  if (remaining > dt * 1e-12)
    goto done;
  for (size_t i = 0; i < w->body_count; i++) {
    BallCollisionAabb3D bounds;
    *error = "contact_partition_envelope";
    if (!ball_rigid_scene_body_bounds(w->bodies[i], 0, &bounds) ||
        bounds.min_m.x < envelope[i].min_m.x - 1e-12 ||
        bounds.min_m.y < envelope[i].min_m.y - 1e-12 ||
        bounds.min_m.z < envelope[i].min_m.z - 1e-12 ||
        bounds.max_m.x > envelope[i].max_m.x + 1e-12 ||
        bounds.max_m.y > envelope[i].max_m.y + 1e-12 ||
        bounds.max_m.z > envelope[i].max_m.z + 1e-12)
      goto done;
    if (original[i].is_static &&
        memcmp(&original[i], &w->bodies[i]->body, sizeof(original[i])))
      goto done;
  }
  total->frame = tick;
  w->last_result = *total;
  w->frame_initialized = true;
  if (!shared_events || w->current_frame < tick)
    w->current_frame = tick;
  ok = true;
done:
  if (shared_events)
    *shared_events = events;
  if (maximum_travel) {
    *maximum_travel = 0;
    for (size_t i = 0; i < w->body_count; i++)
      *maximum_travel = fmax(*maximum_travel, used[i]);
  }
  free(total);
  return ok;
}

bool ball_rigid_scene_many_sweep_advance(const BallRigidSceneRuntime *s,
                                         BallRigid3DCompoundConstraintWorld *w,
                                         double dt, unsigned long tick,
                                         const char **error) {
  return ball_rigid_scene_many_sweep_segment(s, w, dt, tick, NULL, true, NULL,
                                             error);
}
