#include "physics/collision3d/collision_convex_asset_principal_3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static BallCollisionMat3D identity(void) {
  BallCollisionMat3D r = {0};
  r.m[0][0] = r.m[1][1] = r.m[2][2] = 1;
  return r;
}
static BallCollisionVec3 transpose_mul(BallCollisionMat3D m,
                                       BallCollisionVec3 v) {
  return ball_collision_vec3(
      m.m[0][0] * v.x + m.m[1][0] * v.y + m.m[2][0] * v.z,
      m.m[0][1] * v.x + m.m[1][1] * v.y + m.m[2][1] * v.z,
      m.m[0][2] * v.x + m.m[1][2] * v.y + m.m[2][2] * v.z);
}
static double determinant(BallCollisionMat3D m) {
  return m.m[0][0] * (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1]) -
         m.m[0][1] * (m.m[1][0] * m.m[2][2] - m.m[1][2] * m.m[2][0]) +
         m.m[0][2] * (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]);
}
static void swap_columns(BallCollisionMat3D *v, int a, int b) {
  for (int r = 0; r < 3; ++r) {
    double t = v->m[r][a];
    v->m[r][a] = v->m[r][b];
    v->m[r][b] = t;
  }
}
static bool eigen(BallCollisionMat3D input, BallCollisionMat3D *vectors,
                  BallCollisionVec3 *values) {
  BallCollisionMat3D a = input, v = identity();
  for (int iteration = 0; iteration < 48; ++iteration) {
    int p = 0, q = 1;
    double largest = fabs(a.m[0][1]);
    if (fabs(a.m[0][2]) > largest) {
      p = 0;
      q = 2;
      largest = fabs(a.m[0][2]);
    }
    if (fabs(a.m[1][2]) > largest) {
      p = 1;
      q = 2;
      largest = fabs(a.m[1][2]);
    }
    if (largest <=
        1e-14 * (1 + fabs(a.m[0][0]) + fabs(a.m[1][1]) + fabs(a.m[2][2])))
      break;
    double angle = .5 * atan2(2 * a.m[p][q], a.m[q][q] - a.m[p][p]),
           c = cos(angle), s = sin(angle);
    for (int k = 0; k < 3; ++k) {
      double apk = a.m[p][k], aqk = a.m[q][k];
      a.m[p][k] = c * apk - s * aqk;
      a.m[q][k] = s * apk + c * aqk;
    }
    for (int k = 0; k < 3; ++k) {
      double akp = a.m[k][p], akq = a.m[k][q];
      a.m[k][p] = c * akp - s * akq;
      a.m[k][q] = s * akp + c * akq;
    }
    for (int k = 0; k < 3; ++k) {
      double vkp = v.m[k][p], vkq = v.m[k][q];
      v.m[k][p] = c * vkp - s * vkq;
      v.m[k][q] = s * vkp + c * vkq;
    }
  }
  double d[3] = {a.m[0][0], a.m[1][1], a.m[2][2]};
  for (int i = 0; i < 2; ++i)
    for (int j = i + 1; j < 3; ++j)
      if (d[j] < d[i]) {
        double t = d[i];
        d[i] = d[j];
        d[j] = t;
        swap_columns(&v, i, j);
      }
  for (int col = 0; col < 3; ++col) {
    int pivot = 0;
    for (int r = 1; r < 3; ++r)
      if (fabs(v.m[r][col]) > fabs(v.m[pivot][col]))
        pivot = r;
    if (v.m[pivot][col] < 0)
      for (int r = 0; r < 3; ++r)
        v.m[r][col] *= -1;
  }
  if (determinant(v) < 0)
    for (int r = 0; r < 3; ++r)
      v.m[r][2] *= -1;
  if (!(d[0] > 0 && d[1] > 0 && d[2] > 0))
    return false;
  *vectors = v;
  *values = ball_collision_vec3(d[0], d[1], d[2]);
  return true;
}
bool ball_collision_principal_frame_3d_validate(
    const BallCollisionPrincipalFrame3D *f) {
  if (!f || !(f->unit_mass_moments_m2.x > 0 && f->unit_mass_moments_m2.y > 0 &&
              f->unit_mass_moments_m2.z > 0))
    return false;
  double det = determinant(f->principal_to_source);
  if (fabs(det - 1) > 1e-8)
    return false;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double dot = 0;
      for (int r = 0; r < 3; ++r)
        dot += f->principal_to_source.m[r][i] * f->principal_to_source.m[r][j];
      if (fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-8)
        return false;
    }
  return true;
}
bool ball_collision_principal_frame_3d_from_inertia(
    BallCollisionVec3 center, BallCollisionMat3D tensor,
    BallCollisionPrincipalFrame3D *out) {
  if (!out || !isfinite(center.x) || !isfinite(center.y) ||
      !isfinite(center.z))
    return false;
  BallCollisionPrincipalFrame3D frame = {.source_center_m = center};
  if (!eigen(tensor, &frame.principal_to_source,
             &frame.unit_mass_moments_m2) ||
      !ball_collision_principal_frame_3d_validate(&frame))
    return false;
  *out = frame;
  return true;
}
bool ball_collision_convex_asset_principalize_3d(
    const BallCollisionConvexAsset3D *source, const char *id,
    BallCollisionConvexAsset3D *out, BallCollisionPrincipalFrame3D *out_frame) {
  if (!ball_collision_convex_asset_3d_validate(source) || !id || !id[0] ||
      !out || !out_frame)
    return false;
  BallCollisionPrincipalFrame3D frame;
  if (!ball_collision_principal_frame_3d_from_inertia(
          source->local_centroid_m, source->unit_mass_inertia_center_m2,
          &frame))
    return false;
  BallCollisionConvexAsset3D result = {0};
  result.local_vertices =
      malloc(source->vertex_count * sizeof(*result.local_vertices));
  result.faces = malloc(source->face_count * sizeof(*result.faces));
  if (!result.local_vertices || !result.faces) {
    ball_collision_convex_asset_3d_free(&result);
    return false;
  }
  strncpy(result.asset_id, id, sizeof(result.asset_id) - 1);
  result.vertex_count = source->vertex_count;
  result.face_count = source->face_count;
  result.volume_m3 = source->volume_m3;
  result.local_centroid_m = ball_collision_vec3(0, 0, 0);
  result.unit_mass_inertia_center_m2 =
      (BallCollisionMat3D){.m = {{frame.unit_mass_moments_m2.x, 0, 0},
                                 {0, frame.unit_mass_moments_m2.y, 0},
                                 {0, 0, frame.unit_mass_moments_m2.z}}};
  for (size_t i = 0; i < source->vertex_count; ++i)
    result.local_vertices[i] =
        transpose_mul(frame.principal_to_source,
                      ball_collision_geometry_vec3_sub(
                          source->local_vertices[i], source->local_centroid_m));
  result.local_aabb =
      (BallCollisionAabb3D){result.local_vertices[0], result.local_vertices[0]};
  for (size_t i = 1; i < result.vertex_count; ++i) {
    BallCollisionVec3 p = result.local_vertices[i];
    result.local_aabb.min_m.x = fmin(result.local_aabb.min_m.x, p.x);
    result.local_aabb.min_m.y = fmin(result.local_aabb.min_m.y, p.y);
    result.local_aabb.min_m.z = fmin(result.local_aabb.min_m.z, p.z);
    result.local_aabb.max_m.x = fmax(result.local_aabb.max_m.x, p.x);
    result.local_aabb.max_m.y = fmax(result.local_aabb.max_m.y, p.y);
    result.local_aabb.max_m.z = fmax(result.local_aabb.max_m.z, p.z);
  }
  for (size_t f = 0; f < result.face_count; ++f) {
    result.faces[f] = source->faces[f];
    result.faces[f].outward_normal = transpose_mul(
        frame.principal_to_source, source->faces[f].outward_normal);
  }
  if (!ball_collision_convex_asset_3d_build_adjacency(&result)) {
    ball_collision_convex_asset_3d_free(&result);
    return false;
  }
  if (!ball_collision_convex_asset_3d_validate(&result)) {
    ball_collision_convex_asset_3d_free(&result);
    return false;
  }
  *out = result;
  *out_frame = frame;
  return true;
}
