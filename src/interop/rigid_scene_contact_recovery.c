#include "interop/rigid_scene_contact_recovery.h"
#include "interop/rigid_scene_compound_query.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include <math.h>

/* Manifold witnesses can understate a tilted solid's full overlap. Recovery
 * uses the existing convex-pair query rather than the clipped contact points.
 * One micron above configured slop is only the convergence/query tolerance. */
static const double recovery_query_tolerance_m = 1.0e-6;


bool ball_rigid_scene_recover_contacts(
    BallRigid3DCompoundConstraintWorld *world,
    const BallRigid3DCompoundWorldConfig *config) {
  if (!world || !config || !isfinite(config->pair_solver.position_slop_m) ||
      config->pair_solver.position_slop_m < 0 ||
      !isfinite(config->split_correction_fraction) ||
      config->split_correction_fraction <= 0 || config->split_correction_fraction > 1 ||
      !isfinite(config->split_max_correction_m) || config->split_max_correction_m <= 0)
    return false;
  /* Global projected sweeps revisit contacts displaced by another pair. The
   * scene adapter's bounded 256-sweep budget is separate from the legacy world's
   * per-pair refresh budget. The final sweep validates without changing state.
   * Only positions change, weighted by inverse mass; no impulses, orientation,
   * velocity, sleep flags, or static-body bytes are altered. */
  /* A heavy coupled load on light supports converges more slowly under
   * inverse-mass projection. Keep the original overlap/query tolerances and
   * final validation; allow a bounded fourfold sweep budget before refusal. */
  enum { maximum_sweeps = 256 };
  bool work_checked = false;
  for (int pass = 0; pass <= maximum_sweeps; pass++) {
    bool recovered = false;
    for (size_t i = 0; i < world->body_count; i++) {
      for (size_t j = i + 1; j < world->body_count; j++) {
        BallRigid3DCompoundBody *a = world->bodies[i], *b = world->bodies[j];
        if (a->body.is_static && b->body.is_static)
          continue;
        /* A previous projection may expose new child candidates. Admit the
         * whole new posed batch before the next penetration query. */
        if (!work_checked) {
          if (!ball_rigid_scene_candidate_work_admit(world, 0, 0, NULL)) return false;
          work_checked = true;
        }
        BallConvexPenetrationResult3D p;
        if (!ball_rigid_scene_pair_penetration(a, b, &p))
          return false;
        if (p.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
            p.penetration_depth_m <= config->pair_solver.position_slop_m +
                                         recovery_query_tolerance_m)
          continue;
        if (pass == maximum_sweeps)
          return false; /* Last pass is validation only; no unconverged commit. */
        double distance = fmin(config->split_max_correction_m,
            (p.penetration_depth_m - config->pair_solver.position_slop_m) *
                config->split_correction_fraction);
        double inverse_mass = a->body.inverse_mass + b->body.inverse_mass;
        if (!(inverse_mass > 0.0))
          return false;
        if (!a->body.is_static)
          a->body.position_m = ball_collision_geometry_vec3_sub(
              a->body.position_m, ball_collision_geometry_vec3_scale(
                  p.normal_from_a_to_b, distance * a->body.inverse_mass / inverse_mass));
        if (!b->body.is_static)
          b->body.position_m = ball_collision_geometry_vec3_add(
              b->body.position_m, ball_collision_geometry_vec3_scale(
                  p.normal_from_a_to_b, distance * b->body.inverse_mass / inverse_mass));
        recovered = true;
        work_checked = false;
        world->last_result.split_corrections++;
        if (distance > world->last_result.maximum_split_correction_m)
          world->last_result.maximum_split_correction_m = distance;
      }
    }
    if (!recovered)
      return true;
    world->last_result.split_refresh_passes++;
  }
  return false;
}
