#include "physics/collision3d/collision_static_mesh_cast_3d.h"

#include <math.h>
#include <stdlib.h>

static bool cast_hit(BallCollisionConvexCastKind3D kind) {
  return kind == BALL_COLLISION_CONVEX_CAST_3D_HIT ||
         kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING ||
         kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP;
}

static bool front_facing_motion(const BallCollisionConvexMotion3D *moving,
                                BallCollisionVec3 triangle_point,
                                BallCollisionVec3 triangle_normal) {
  const double start_side = ball_collision_geometry_vec3_dot(
      ball_collision_geometry_vec3_sub(moving->start_shape.position_m,
                                       triangle_point),
      triangle_normal);
  const double end_side = ball_collision_geometry_vec3_dot(
      ball_collision_geometry_vec3_sub(moving->end_shape.position_m,
                                       triangle_point),
      triangle_normal);
  return start_side >= -1e-9 && end_side < start_side + 1e-12;
}

bool ball_collision_static_mesh_cast_3d(
    const BallCollisionConvexMotion3D *moving,
    const BallCollisionStaticMesh3D *mesh,
    const BallCollisionConvexCastConfig3D *config,
    BallCollisionStaticMeshCastResult3D *out_result) {
  if (!out_result)
    return false;
  BallCollisionStaticMeshCastResult3D result = {
      .failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_INVALID_ARGUMENT,
      .triangle_index = (size_t)-1,
      .toi_fraction = 1.0};
  if (!moving || !mesh || !config ||
      !ball_collision_convex_motion_3d_validate(moving) ||
      !ball_collision_static_mesh_3d_validate(mesh) ||
      !ball_collision_convex_cast_3d_config_validate(config)) {
    *out_result = result;
    return false;
  }
  BallCollisionConvexMotionEnvelope3D envelope;
  if (!ball_collision_convex_motion_3d_envelope(
          moving, config->target_tolerance_m, &envelope)) {
    result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_ENVELOPE;
    *out_result = result;
    return false;
  }
  size_t *candidate_ids =
      malloc(mesh->source->triangle_count * sizeof(*candidate_ids));
  if (!candidate_ids) {
    result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_ALLOCATION;
    *out_result = result;
    return false;
  }
  if (!ball_collision_static_mesh_3d_query_aabb(
          mesh, &envelope.bounds, candidate_ids, mesh->source->triangle_count,
          &result.broadphase)) {
    free(candidate_ids);
    result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_QUERY;
    *out_result = result;
    return false;
  }
  for (size_t candidate = 0; candidate < result.broadphase.triangle_count;
       ++candidate) {
    const size_t triangle_index = candidate_ids[candidate];
    BallCollisionVec3 vertices[3], normal;
    if (!ball_collision_static_mesh_3d_triangle_world(
            mesh, triangle_index, vertices, &normal)) {
      free(candidate_ids);
      result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_TRIANGLE;
      *out_result = result;
      return false;
    }
    if (mesh->one_sided &&
        !front_facing_motion(moving, vertices[0], normal)) {
      ++result.one_sided_rejections;
      continue;
    }
    const BallGjkShape3D triangle = ball_gjk_shape_3d_triangle(
        vertices[0], vertices[1], vertices[2]);
    const BallCollisionConvexMotion3D stationary = {
        .start_shape = triangle, .end_shape = triangle};
    BallCollisionConvexCastResult3D cast;
    ++result.triangle_casts;
    if (!ball_collision_convex_cast_3d(moving, &stationary, config, &cast) ||
        cast.failure_kind != BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE) {
      free(candidate_ids);
      result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_CAST;
      *out_result = result;
      return false;
    }
    result.distance_queries += cast.distance_queries;
    result.interval_rescue_intervals += cast.interval_rescue_intervals;
    if (cast_hit(cast.kind) &&
        (!result.hit || cast.toi_fraction < result.toi_fraction - 1e-12 ||
         (fabs(cast.toi_fraction - result.toi_fraction) <= 1e-12 &&
          triangle_index < result.triangle_index))) {
      result.hit = true;
      result.triangle_index = triangle_index;
      result.toi_fraction = cast.toi_fraction;
      result.earliest_cast = cast;
    }
  }
  free(candidate_ids);
  result.failure_kind = BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_NONE;
  *out_result = result;
  return true;
}

const char *ball_collision_static_mesh_cast_3d_failure_name(
    BallCollisionStaticMeshCastFailure3D failure) {
  static const char *names[] = {"none",       "invalid_argument", "envelope",
                                "allocation", "query",            "triangle",
                                "cast"};
  return failure >= BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_NONE &&
                 failure <= BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_CAST
             ? names[failure]
             : "unknown";
}
