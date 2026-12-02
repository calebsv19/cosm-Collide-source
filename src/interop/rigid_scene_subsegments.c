#include "interop/rigid_scene_subsegments.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_decomposition_gate.h"
#include "interop/rigid_scene_many_sweep.h"
#include "interop/rigid_scene_sweep_response.h"
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { MAX_SEGMENTS = 64, MAX_ATTEMPTS = 64 };
/* Output time stays with core_sim. These epochs belong only to solver/cache
 * transactions and must not be reset to an output ordinal between segments. */
typedef struct TrialState {
  BallRigid3DCompoundBody bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
  BallRigid3DContactCache caches[BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR];
  bool frame_initialized;
  unsigned long frame;
} TrialState;
static double norm(BallCollisionVec3 v) { return hypot(hypot(v.x, v.y), v.z); }
static bool horizon(const BallRigidSceneRuntime *s,
                    const BallRigid3DCompoundConstraintWorld *w,
                    double remaining, double *dt, const char **error) {
  double speed = 0;
  for (size_t i = 0; i < w->body_count; i++) {
    const BallRigidBody3D *b = &w->bodies[i]->body;
    if (b->is_static)
      continue;
    size_t owner = ball_rigid_scene_owner_index(s, b->id);
    if (owner == s->body_count) {
      *error = "subsegment_owner";
      return false;
    }
    double v = norm(b->velocity_mps) +
               ball_rigid_scene_sweep_energy_turn_bound(b) * s->radius_m[owner];
    if (!isfinite(v) || v < 0) {
      *error = "subsegment_motion";
      return false;
    }
    speed = fmax(speed, v);
  }
  double gravity = norm((BallCollisionVec3){s->contract.gravity_mps2[0],
                                            s->contract.gravity_mps2[1],
                                            s->contract.gravity_mps2[2]});
  /* Reserve planning headroom for velocity redistribution by a contact solve.
   * The measured travel guard still uses the full original quarter-thickness
   * budget. No attempt, event or physical acceptance limit changes. */
  double limit = s->displacement_limit_m * .95 * (1 - 128 * DBL_EPSILON),
         h = remaining;
  if (!isfinite(limit) || limit <= 0 || !isfinite(gravity)) {
    *error = "subsegment_motion";
    return false;
  }
  if (gravity > 0)
    h = fmin(h, 2 * limit / (speed + hypot(speed, 2 * sqrt(gravity * limit))));
  else if (speed > 0)
    h = fmin(h, limit / speed);
  if (!isfinite(h) || h <= 0 || remaining - h == remaining) {
    *error = "subsegment_time_resolution";
    return false;
  }
  *dt = h;
  return true;
}
static void save(const BallRigid3DCompoundConstraintWorld *w, TrialState *out) {
  for (size_t i = 0; i < w->body_count; i++)
    out->bodies[i] = *w->bodies[i];
  memcpy(out->caches, w->manifold_caches, sizeof(out->caches));
  out->frame = w->current_frame;
  out->frame_initialized = w->frame_initialized;
}
static void restore(BallRigid3DCompoundConstraintWorld *w,
                    const TrialState *saved) {
  for (size_t i = 0; i < w->body_count; i++)
    *w->bodies[i] = saved->bodies[i];
  memcpy(w->manifold_caches, saved->caches, sizeof(saved->caches));
  w->current_frame = saved->frame;
  w->frame_initialized = saved->frame_initialized;
  /* Accepted output diagnostics live in total; a failed trial is never an input
   * to the next contact solve or a published prefix of this output tick. */
  memset(&w->last_result, 0, sizeof(w->last_result));
}
bool ball_rigid_scene_subsegments(const BallRigidSceneRuntime *s,
                                  BallRigid3DCompoundConstraintWorld *w,
                                  double dt, unsigned long tick,
                                  BallRigidSceneSubsegmentStats *stats,
                                  const char **error) {
  *error = "subsegment_input";
  if (!stats || !s || !w || !isfinite(dt) || dt <= 0 || w->body_count == 0 ||
      w->body_count > BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES)
    return false;
  BallRigid3DCompoundWorldStepResult *total = calloc(1, sizeof(*total));
  TrialState *trial = malloc(sizeof(*trial));
  if (!total || !trial) {
    free(total);
    free(trial);
    return false;
  }
  BallRigidSceneSubsegmentStats work = {0};
  BallRigidSceneContactEvents *trace = s->contact_events;
  if (trace)
    *trace = (BallRigidSceneContactEvents){0};
  unsigned events = 0;
  double remaining = dt;
  bool ok = false;
  while (remaining > 0) {
    *error = "subsegment_capacity";
    if (work.segments == MAX_SEGMENTS)
      goto done;
    *error = "subsegment_attempt_capacity";
    if (work.attempts == MAX_ATTEMPTS)
      goto done;
    *error = "subsegment_event_budget";
    if (events >= 64)
      goto done;
    double h;
    if (!horizon(s, w, remaining, &h, error))
      goto done;
    save(w, trial);
    double travel = 0;
    for (;;) {
      *error = "subsegment_attempt_capacity";
      if (work.attempts == MAX_ATTEMPTS)
        goto done;
      *error = "subsegment_event_budget";
      if (events >= 64)
        goto done;
      work.attempts++;
      if (w->frame_initialized && w->current_frame == ULONG_MAX) {
        *error = "subsegment_epoch_capacity";
        goto done;
      }
      unsigned long epoch = w->frame_initialized ? w->current_frame + 1 : 1;
      travel = 0;
      size_t event_mark = trace ? trace->count : 0;
      bool truncated = trace && trace->truncated;
      if (trace)
        trace->segment_offset_s = work.integrated_seconds;
      bool accepted = ball_rigid_scene_many_sweep_segment(
          s, w, h, epoch, &events, work.segments == 0, &travel, error);
      if (accepted)
        break;
      /* Only a motion-envelope failure is eligible for a smaller interval.
       * Every attempted event still consumes the SAME output-tick resource
       * budget. */
      if (!*error || strcmp(*error, "discrete_displacement_budget"))
        goto done;
      restore(w, trial);
      if (trace) {
        trace->count = event_mark;
        trace->truncated = truncated;
      }
      h *= .5;
      if (!isfinite(h) || h <= 0 || remaining - h == remaining) {
        *error = "subsegment_time_resolution";
        goto done;
      }
    }
    if (!ball_rigid_scene_decomposition_gate(s, w, error))
      goto done;
    /* Only a committed segment endpoint can become a witness for a later impact. */
    ball_rigid_scene_observe_contact_separation(trace, w, work.integrated_seconds + h);
    if (!ball_rigid_scene_contact_result_append_connected(total, &w->last_result)) {
      *error = "subsegment_contact_capacity";
      goto done;
    }
    work.segments++;
    work.maximum_segment_seconds = fmax(work.maximum_segment_seconds, h);
    work.segment_seconds_squared += h * h;
    work.maximum_point_travel_m = fmax(work.maximum_point_travel_m, travel);
    work.integrated_seconds += h;
    remaining -= h;
  }
  if (fabs(work.integrated_seconds - dt) > 128 * DBL_EPSILON * dt) {
    *error = "subsegment_time_ledger";
    goto done;
  }
  work.events = events;
  total->frame = tick;
  w->last_result = *total;
  *stats = work;
  ok = true;
done:
  free(total);
  free(trial);
  return ok;
}
