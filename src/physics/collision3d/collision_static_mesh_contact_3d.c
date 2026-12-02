#include "physics/collision3d/collision_static_mesh_contact_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_triangle_closest_point_3d.h"

static unsigned long long feature_id(size_t triangle_index) {
  unsigned long long value = (unsigned long long)triangle_index + 1u;
  value ^= value >> 30;
  value *= 0xbf58476d1ce4e5b9ULL;
  value ^= value >> 27;
  value *= 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}

static bool contact_for_triangle(
    const BallGjkShape3D *shape, const BallCollisionStaticMesh3D *mesh,
    size_t triangle_index, double margin,
    BallCollisionStaticMeshContactPoint3D *out_contact,
    bool *out_one_sided_rejection) {
  BallCollisionVec3 vertices[3], outward;
  *out_one_sided_rejection = false;
  if (!ball_collision_static_mesh_3d_triangle_world(
          mesh, triangle_index, vertices, &outward))
    return false;
  double side = ball_collision_geometry_vec3_dot(
      ball_collision_geometry_vec3_sub(shape->position_m, vertices[0]),
      outward);
  if (mesh->one_sided && side < -margin) {
    *out_one_sided_rejection = true;
    return true;
  }
  BallCollisionVec3 toward_mesh = side >= 0
                                     ? ball_collision_geometry_vec3_scale(
                                           outward, -1)
                                     : outward;
  BallCollisionStaticMeshContactPoint3D contact = {
      .normal_from_shape_to_mesh = toward_mesh,
      .triangle_index = triangle_index,
      .feature_id = feature_id(triangle_index),
      .welded_triangle_count = 1};
  if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) {
    const BallCollisionVec3 closest =
        ball_collision_triangle_closest_point_3d(
            shape->position_m, vertices[0], vertices[1], vertices[2]);
    const double distance = ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(shape->position_m, closest));
    contact.penetration_depth_m = shape->data.sphere_radius_m - distance;
    contact.point_m = closest;
    if (contact.penetration_depth_m < -margin)
      return true;
  } else {
    const BallGjkShape3D triangle = ball_gjk_shape_3d_triangle(
        vertices[0], vertices[1], vertices[2]);
    BallGjkDistanceConfig3D config = ball_gjk_distance_3d_default_config();
    config.distance_tolerance_m = fmin(config.distance_tolerance_m, margin);
    BallGjkDistanceResult3D distance;
    if (!ball_gjk_distance_3d(shape, &triangle, &config, &distance) ||
        distance.kind == BALL_GJK_DISTANCE_3D_INVALID ||
        distance.kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT)
      return false;
    if (distance.kind == BALL_GJK_DISTANCE_3D_SEPARATED &&
        distance.distance_m > margin)
      return true;
    contact.penetration_depth_m =
        distance.kind == BALL_GJK_DISTANCE_3D_SEPARATED
            ? -distance.distance_m
            : fmax(0.0, margin - distance.distance_m);
    contact.point_m = distance.closest_point_b_m;
  }
  *out_contact = contact;
  return true;
}

static bool same_welded_patch(
    const BallCollisionStaticMeshContactPoint3D *a,
    const BallCollisionStaticMeshContactPoint3D *b, double margin) {
  const double normal_dot = ball_collision_geometry_vec3_dot(
      a->normal_from_shape_to_mesh, b->normal_from_shape_to_mesh);
  const double point_distance = ball_collision_geometry_vec3_length(
      ball_collision_geometry_vec3_sub(a->point_m, b->point_m));
  return normal_dot >= .999999 && point_distance <= fmax(1e-8, 2 * margin);
}

bool ball_collision_static_mesh_contact_patch_3d(
    const BallGjkShape3D *shape, const BallCollisionStaticMesh3D *mesh,
    double margin, BallCollisionStaticMeshContactPatch3D *out_patch) {
  if (!out_patch)
    return false;
  BallCollisionStaticMeshContactPatch3D patch = {0};
  if (!shape || !mesh || !ball_gjk_shape_3d_validate(shape) ||
      !ball_collision_static_mesh_3d_validate(mesh) || !isfinite(margin) ||
      margin < 0) {
    *out_patch = patch;
    return false;
  }
  BallCollisionAabb3D bounds;
  if (!ball_collision_convex_broadphase_3d_shape_aabb(shape, margin, &bounds)) {
    *out_patch = patch;
    return false;
  }
  size_t *ids = malloc(mesh->source->triangle_count * sizeof(*ids));
  if (!ids) {
    *out_patch = patch;
    return false;
  }
  if (!ball_collision_static_mesh_3d_query_aabb(
          mesh, &bounds, ids, mesh->source->triangle_count,
          &patch.broadphase)) {
    free(ids);
    *out_patch = patch;
    return false;
  }
  for (size_t i = 0; i < patch.broadphase.triangle_count; ++i) {
    BallCollisionStaticMeshContactPoint3D contact = {0};
    bool rejected = false;
    ++patch.triangle_queries;
    if (!contact_for_triangle(shape, mesh, ids[i], margin, &contact,
                              &rejected)) {
      free(ids);
      *out_patch = (BallCollisionStaticMeshContactPatch3D){0};
      return false;
    }
    if (rejected) {
      ++patch.one_sided_rejections;
      continue;
    }
    if (contact.welded_triangle_count == 0)
      continue;
    bool merged = false;
    for (size_t j = 0; j < patch.contact_count; ++j) {
      if (same_welded_patch(&patch.contacts[j], &contact, margin)) {
        ++patch.contacts[j].welded_triangle_count;
        if (contact.penetration_depth_m >
            patch.contacts[j].penetration_depth_m)
          patch.contacts[j].penetration_depth_m =
              contact.penetration_depth_m;
        ++patch.seam_merges;
        merged = true;
        break;
      }
    }
    if (!merged) {
      if (patch.contact_count == BALL_COLLISION_STATIC_MESH_3D_MAX_CONTACTS) {
        ++patch.capacity_drops;
        continue;
      }
      patch.contacts[patch.contact_count++] = contact;
    }
  }
  free(ids);
  *out_patch = patch;
  return true;
}
