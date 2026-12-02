#include "physics/rigid3d/rigid_compound_ccd_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_convex_motion_3d.h"
#include <float.h>
#include <string.h>
static BallCollisionQuat3D mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
  return (BallCollisionQuat3D){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                               a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                               a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                               a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
  BallCollisionVec3 u = {q.x, q.y, q.z};
  BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v),
                    uuv = ball_collision_geometry_vec3_cross(u, uv);
  return ball_collision_geometry_vec3_add(
      v, ball_collision_geometry_vec3_add(
             ball_collision_geometry_vec3_scale(uv, 2 * q.w),
             ball_collision_geometry_vec3_scale(uuv, 2)));
}
static bool child_shape(const BallRigidCompoundMotion3D *m, size_t i, bool end,
                        BallGjkShape3D *out) {
  if (!m || !ball_collision_compound_asset_3d_validate(m->compound) ||
      i >= m->compound->child_count || !out)
    return false;
  const BallCollisionCompoundChild3D *c = &m->compound->children[i];
  BallCollisionQuat3D q = end ? m->end_orientation : m->start_orientation;
  BallCollisionVec3 p = end ? m->end_position_m : m->start_position_m;
  BallCollisionVec3 local = ball_collision_geometry_vec3_sub(
      c->local_position_m, m->compound->local_center_of_mass_m);
  *out = ball_gjk_shape_3d_convex_asset(
      c->asset, ball_collision_geometry_vec3_add(p, rotate(q, local)),
      mul(q, c->local_orientation));
  return ball_gjk_shape_3d_validate(out);
}
static bool motion(const BallRigidCompoundMotion3D *m, size_t i,
                   BallCollisionConvexMotion3D *out) {
  return child_shape(m, i, false, &out->start_shape) &&
         child_shape(m, i, true, &out->end_shape) &&
         ball_collision_convex_motion_3d_validate(out);
}
bool ball_rigid3d_compound_cast_3d(
    const BallRigidCompoundMotion3D *a, const BallRigidCompoundMotion3D *b,
    const BallCollisionConvexCastConfig3D *config,
    BallRigidCompoundCastResult3D *out) {
  if (!out)
    return false;
  if (!a || !b || !ball_collision_compound_asset_3d_validate(a->compound) ||
      !ball_collision_compound_asset_3d_validate(b->compound) ||
      !ball_collision_convex_cast_3d_config_validate(config))
    return false;
  BallRigidCompoundCastResult3D result = {
      .earliest_child_a = SIZE_MAX,
      .earliest_child_b = SIZE_MAX,
      .failed_child_a = SIZE_MAX,
      .failed_child_b = SIZE_MAX,
      .toi_fraction = 1};
  result.possible_child_pairs =
      a->compound->child_count * b->compound->child_count;
  double earliest = DBL_MAX;
  for (size_t i = 0; i < a->compound->child_count; ++i) {
    BallCollisionConvexMotion3D ma;
    BallCollisionConvexMotionEnvelope3D ea;
    if (!motion(a, i, &ma) ||
        !ball_collision_convex_motion_3d_envelope(&ma, 0, &ea))
      return false;
    for (size_t j = 0; j < b->compound->child_count; ++j) {
      BallCollisionConvexMotion3D mb;
      BallCollisionConvexMotionEnvelope3D eb;
      if (!motion(b, j, &mb) ||
          !ball_collision_convex_motion_3d_envelope(&mb, 0, &eb))
        return false;
      if (!ball_collision_convex_broadphase_3d_aabb_overlap(&ea.bounds,
                                                            &eb.bounds)) {
        ++result.pruned_child_pairs;
        continue;
      }
      ++result.cast_child_pairs;
      BallCollisionConvexCastResult3D cast;
      if (!ball_collision_convex_cast_3d(&ma, &mb, config, &cast) ||
          cast.failure_kind != BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE) {
        result.failed_child_a = i;
        result.failed_child_b = j;
        result.failure_kind = cast.failure_kind;
        result.earliest_cast = cast;
        *out = result;
        return false;
      }
      result.distance_queries += cast.distance_queries;
      result.interval_rescue_intervals += cast.interval_rescue_intervals;
      if (cast.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT &&
          (cast.toi_fraction < earliest ||
           (cast.toi_fraction == earliest &&
            (i < result.earliest_child_a ||
             (i == result.earliest_child_a && j < result.earliest_child_b))))) {
        earliest = cast.toi_fraction;
        result.earliest_child_a = i;
        result.earliest_child_b = j;
        result.earliest_cast = cast;
      }
    }
  }
  result.hit = earliest < DBL_MAX;
  if (result.hit)
    result.toi_fraction = earliest;
  if (result.cast_child_pairs + result.pruned_child_pairs !=
      result.possible_child_pairs)
    return false;
  *out = result;
  return true;
}
