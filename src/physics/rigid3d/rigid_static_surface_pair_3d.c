#include "physics/rigid3d/rigid_static_surface_pair_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_gjk_distance_3d.h"
#include "physics/collision3d/collision_triangle_closest_point_3d.h"
#include "physics/rigid3d/rigid_compound_queries_validated_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
bool ball_rigid3d_static_surface_side(const BallGjkShape3D *shape,
                                      BallCollisionVec3 plane,
                                      BallCollisionVec3 normal, double *side) {
  BallCollisionVec3 hi, lo;
  if (!side || !ball_gjk_shape_support_3d(shape, normal, &hi) ||
      !ball_gjk_shape_support_3d(
          shape, ball_collision_geometry_vec3_scale(normal, -1), &lo))
    return false;
  *side = .5 * (ball_collision_geometry_vec3_dot(
                    ball_collision_geometry_vec3_sub(hi, plane), normal) +
                ball_collision_geometry_vec3_dot(
                    ball_collision_geometry_vec3_sub(lo, plane), normal));
  return isfinite(*side);
}
static bool pair(const BallRigid3DCompoundBody *a,
                 const BallRigid3DCompoundBody *b,
                 const BallRigid3DCompoundBody **solid,
                 BallCollisionStaticMesh3D *mesh, bool *first) {
  if (!a || !b || !a->compound || !b->compound ||
      !!a->static_surface == !!b->static_surface)
    return false;
  *first = a->static_surface != NULL;
  const BallRigid3DCompoundBody *s = *first ? a : b;
  *solid = *first ? b : a;
  *mesh = *s->static_surface;
  mesh->position_m = s->body.position_m;
  mesh->orientation = s->body.orientation;
  return true;
}
bool ball_rigid3d_static_surface_candidates_after_validation(
    const BallRigid3DCompoundBody *a, const BallRigid3DCompoundBody *b,
    double pad, BallRigidCompoundCandidateSet3D *out) {
  if (!out)
    return false;
  memset(out, 0, sizeof(*out));
  const BallRigid3DCompoundBody *solid;
  BallCollisionStaticMesh3D mesh;
  bool first;
  if (!isfinite(pad) || pad < 0 || !pair(a, b, &solid, &mesh, &first))
    return false;
  out->possible_pairs =
      solid->compound->child_count * mesh.source->triangle_count;
  size_t *ids = malloc(mesh.source->triangle_count * sizeof(*ids));
  if (!ids)
    return false;
  bool ok = false;
  for (size_t c = 0; c < solid->compound->child_count; c++) {
    BallGjkShape3D shape;
    BallCollisionAabb3D box;
    BallCollisionStaticMeshQuery3D q;
    if (!ball_rigid3d_compound_body_child_shape_after_validation(solid, c, &shape) ||
        !ball_collision_convex_broadphase_3d_shape_aabb(&shape, 2 * pad,
                                                        &box) ||
        !ball_collision_static_mesh_3d_query_aabb(
            &mesh, &box, ids, mesh.source->triangle_count, &q))
      goto done;
    for (size_t i = 0; i < q.triangle_count; i++) {
      if (out->pair_count == BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS)
        goto done;
      out->pairs[out->pair_count++] =
          first ? (BallRigidCompoundChildPair3D){ids[i], c}
                : (BallRigidCompoundChildPair3D){c, ids[i]};
    }
  }
  out->aabb_tests = out->possible_pairs;
  out->rejected_pairs = out->possible_pairs - out->pair_count;
  ok = true;
done:
  free(ids);
  return ok;
}
bool ball_rigid3d_static_surface_work_after_validation(const BallRigid3DCompoundBody *a,
                                      const BallRigid3DCompoundBody *b,
                                      double motion, double pad, size_t limit,
                                      size_t *count) {
  const BallRigid3DCompoundBody *solid;
  BallCollisionStaticMesh3D mesh;
  bool first;
  if (!count || !pair(a, b, &solid, &mesh, &first) || !isfinite(motion) ||
      motion < 0 || !isfinite(pad) || pad < 0)
    return false;
  size_t *ids = malloc(mesh.source->triangle_count * sizeof(*ids));
  if (!ids)
    return false;
  bool ok = false;
  *count = 0;
  for (size_t c = 0; c < solid->compound->child_count; c++) {
    BallGjkShape3D shape;
    BallCollisionAabb3D box;
    BallCollisionStaticMeshQuery3D q;
    if (!ball_rigid3d_compound_body_child_shape_after_validation(solid, c, &shape) ||
        !ball_collision_convex_broadphase_3d_shape_aabb(
            &shape, motion + 2 * pad, &box) ||
        !ball_collision_static_mesh_3d_query_aabb(
            &mesh, &box, ids, mesh.source->triangle_count, &q))
      goto done;
    *count += q.triangle_count;
    if (*count > limit)
      goto done;
  }
  ok = true;
done:
  free(ids);
  return ok;
}
static void append_contact(BallRigidCompoundContactSet3D *out,
                           BallRigidCompoundContactPoint3D point) {
  ++out->raw_points;
  for (size_t i = 0; i < out->contact_count; ++i) {
    BallRigidCompoundContactPoint3D *prior = &out->contacts[i];
    if (ball_collision_geometry_vec3_length(
            ball_collision_geometry_vec3_sub(prior->point_m, point.point_m)) <= 1e-6 &&
        ball_collision_geometry_vec3_dot(
            prior->normal_from_a_to_b, point.normal_from_a_to_b) > 1 - 1e-7) {
      ++out->merged_points;
      if (point.penetration_depth_m > prior->penetration_depth_m)
        *prior = point;
      return;
    }
  }
  ++out->unique_points;
  if (out->contact_count == BALL_RIGID_COMPOUND_3D_MAX_CONTACTS) {
    out->capacity_pressure = true;
    ++out->dropped_points;
    return;
  }
  out->contacts[out->contact_count++] = point;
}

static bool sphere_contact(const BallGjkShape3D *sphere,
    const BallCollisionVec3 vertices[3], BallCollisionVec3 outward,
    bool one_sided, bool mesh_first, size_t child, size_t triangle,
    BallRigidCompoundContactSet3D *out) {
  const BallCollisionVec3 center = sphere->position_m;
  const double side = ball_collision_geometry_vec3_dot(
      ball_collision_geometry_vec3_sub(center, vertices[0]), outward);
  if (!isfinite(side)) return false;
  if (one_sided && side < 0.0) return true;

  const BallCollisionVec3 closest = ball_collision_triangle_closest_point_3d(
      center, vertices[0], vertices[1], vertices[2]);
  const BallCollisionVec3 offset = ball_collision_geometry_vec3_sub(center, closest);
  const double distance = ball_collision_geometry_vec3_length(offset);
  if (!isfinite(distance)) return false;
  const double depth = sphere->data.sphere_radius_m - distance;
  if (depth <= 0.0) return true;
  /* The radial witness remains correct at an edge or vertex, where a face
   * normal would create a tangential lever arm on the analytic sphere. */
  const BallCollisionVec3 normal = distance > 0.0
      ? ball_collision_geometry_vec3_scale(offset, 1.0 / distance)
      : outward;
  ++out->overlapping_child_pairs;
  append_contact(out, (BallRigidCompoundContactPoint3D){
      .feature_key = ((uint64_t)(triangle + 1) << 32) | (uint64_t)(child + 1),
      .child_a = mesh_first ? 0 : child,
      .child_b = mesh_first ? child : 0,
      .point_m = closest,
      .normal_from_a_to_b = ball_collision_geometry_vec3_scale(
          normal, mesh_first ? 1.0 : -1.0),
      .penetration_depth_m = depth,
  });
  return true;
}

bool ball_rigid3d_static_surface_contacts_after_validation(
    const BallRigid3DCompoundBody *a, const BallRigid3DCompoundBody *b,
    const BallRigidCompoundCandidateSet3D *candidates,
    BallRigidCompoundContactSet3D *out) {
  if (!out || !candidates)
    return false;
  memset(out, 0, sizeof(*out));
  const BallRigid3DCompoundBody *solid;
  BallCollisionStaticMesh3D mesh;
  bool first;
  if (!pair(a, b, &solid, &mesh, &first))
    return false;
  for (size_t i = 0; i < candidates->pair_count; i++) {
    size_t child = first ? candidates->pairs[i].child_b
                         : candidates->pairs[i].child_a,
           tri = first ? candidates->pairs[i].child_a
                       : candidates->pairs[i].child_b;
    BallGjkShape3D shape;
    BallCollisionVec3 v[3], outward;
    if (!ball_rigid3d_compound_body_child_shape_after_validation(solid, child, &shape) ||
        !ball_collision_static_mesh_3d_triangle_world(&mesh, tri, v, &outward))
      return false;
    ++out->child_pairs_tested;
    if (shape.kind == BALL_GJK_SHAPE_3D_SPHERE) {
      if (!sphere_contact(&shape, v, outward, mesh.one_sided, first, child, tri, out))
        return false;
      continue;
    }
    BallGjkShape3D triangle = ball_gjk_shape_3d_triangle(v[0], v[1], v[2]);
    BallGjkDistanceResult3D d;
    BallGjkDistanceConfig3D config = ball_gjk_distance_3d_default_config();
    if (!ball_gjk_distance_3d(&shape, &triangle, &config, &d) ||
        d.kind == BALL_GJK_DISTANCE_3D_INVALID ||
        d.kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT)
      return false;
    if (d.kind == BALL_GJK_DISTANCE_3D_SEPARATED && d.distance_m > 1e-8)
      continue;
    double side;
    if (!ball_rigid3d_static_surface_side(&shape, v[0], outward, &side))
      return false;
    if (mesh.one_sided && side < 0)
      continue;
    BallCollisionVec3 toward =
        ball_collision_geometry_vec3_scale(outward, side >= 0 ? -1 : 1);
    BallConvexSupportManifold3D patch;
    if (!ball_convex_face_contact_patch_3d(&shape, &triangle, toward, &patch)) {
      BallConvexTriangleContact3D contact;
      if (!ball_convex_triangle_contact_3d(&shape, &triangle, &contact))
        return false;
      if (!contact.hit)
        continue;
      if (mesh.one_sided &&
          ball_collision_geometry_vec3_dot(contact.normal_from_solid_to_triangle,
                                           outward) > 1e-8)
        continue;
      toward = contact.normal_from_solid_to_triangle;
      patch.points[0] = (BallConvexManifoldPoint3D){
          .point_m = contact.point_on_triangle_m,
          .penetration_depth_m = contact.penetration_depth_m,
          .feature_id = (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK << 28 | 1u};
      patch.point_count = 1;
    }
    out->overlapping_child_pairs++;
    for (int k = 0; k < patch.point_count; k++) {
      BallRigidCompoundContactPoint3D p = {
          .feature_key = ((uint64_t)(tri + 1) << 32) ^
                         patch.points[k].feature_id ^ (uint64_t)(child + 1),
          .child_a = first ? 0 : child,
          .child_b = first ? child : 0,
          .point_m = patch.points[k].point_m,
          .normal_from_a_to_b =
              ball_collision_geometry_vec3_scale(toward, first ? -1 : 1),
          .penetration_depth_m = patch.points[k].penetration_depth_m};
      append_contact(out, p);
    }
  }
  return true;
}

/* Public entry points establish validation for the entire read-only query.
 * Internal callers may share an immediately preceding full-batch validation. */
bool ball_rigid3d_static_surface_candidates(const BallRigid3DCompoundBody*a,
 const BallRigid3DCompoundBody*b,double pad,BallRigidCompoundCandidateSet3D*out){
 if(!out)return false;
 memset(out,0,sizeof(*out));
 if(!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b))return false;
 return ball_rigid3d_static_surface_candidates_after_validation(a,b,pad,out);
}
bool ball_rigid3d_static_surface_contacts(const BallRigid3DCompoundBody*a,
 const BallRigid3DCompoundBody*b,const BallRigidCompoundCandidateSet3D*c,
 BallRigidCompoundContactSet3D*out){
 if(!out||!c)return false;
 memset(out,0,sizeof(*out));
 if(!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b))return false;
 return ball_rigid3d_static_surface_contacts_after_validation(a,b,c,out);
}
bool ball_rigid3d_static_surface_work(const BallRigid3DCompoundBody*a,
 const BallRigid3DCompoundBody*b,double motion,double pad,size_t limit,size_t*count){
 if(!count||!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b))return false;
 return ball_rigid3d_static_surface_work_after_validation(a,b,motion,pad,limit,count);
}
