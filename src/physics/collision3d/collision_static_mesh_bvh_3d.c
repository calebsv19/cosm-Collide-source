#include "physics/collision3d/collision_static_mesh_bvh_3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
enum { LEAF_TRIANGLES = 4 };
static const size_t NONE = (size_t)-1;
static BallCollisionVec3 point(const BallCollisionMeshSource3D *s, size_t i) {
  CoreObjectVec3 p = s->vertices[i].position;
  return ball_collision_vec3(p.x, p.y, p.z);
}
static BallCollisionAabb3D tri_bounds(const BallCollisionMeshSource3D *s,
                                      size_t i) {
  CoreMeshAssetRuntimeTriangle t = s->triangles[i];
  BallCollisionVec3 a = point(s, t.a), b = point(s, t.b), c = point(s, t.c);
  return (BallCollisionAabb3D){
      .min_m = {fmin(a.x, fmin(b.x, c.x)), fmin(a.y, fmin(b.y, c.y)),
                fmin(a.z, fmin(b.z, c.z))},
      .max_m = {fmax(a.x, fmax(b.x, c.x)), fmax(a.y, fmax(b.y, c.y)),
                fmax(a.z, fmax(b.z, c.z))}};
}
static BallCollisionAabb3D merge(BallCollisionAabb3D a, BallCollisionAabb3D b) {
  return (BallCollisionAabb3D){
      .min_m = {fmin(a.min_m.x, b.min_m.x), fmin(a.min_m.y, b.min_m.y),
                fmin(a.min_m.z, b.min_m.z)},
      .max_m = {fmax(a.max_m.x, b.max_m.x), fmax(a.max_m.y, b.max_m.y),
                fmax(a.max_m.z, b.max_m.z)}};
}
static double centroid(const BallCollisionMeshSource3D *s, size_t i, int axis) {
  CoreMeshAssetRuntimeTriangle t = s->triangles[i];
  BallCollisionVec3 a = point(s, t.a), b = point(s, t.b), c = point(s, t.c);
  double v[3] = {a.x + b.x + c.x, a.y + b.y + c.y, a.z + b.z + c.z};
  return v[axis] / 3;
}
static bool centroid_before(const BallCollisionMeshSource3D *s, size_t a,
                            size_t b, int axis) {
  const double ca = centroid(s, a, axis), cb = centroid(s, b, axis);
  return ca < cb || (ca == cb && a < b);
}
static void sort_range(const BallCollisionMeshSource3D *s, size_t *ids,
                       size_t *scratch, size_t start, size_t count, int axis) {
  for (size_t width = 1; width < count; width *= 2u) {
    for (size_t base = 0; base < count; base += 2u * width) {
      const size_t middle = base + width < count ? base + width : count;
      const size_t end = base + 2u * width < count ? base + 2u * width : count;
      size_t left = base, right = middle, output = base;
      while (left < middle && right < end) {
        if (centroid_before(s, ids[start + left], ids[start + right], axis))
          scratch[output++] = ids[start + left++];
        else
          scratch[output++] = ids[start + right++];
      }
      while (left < middle)
        scratch[output++] = ids[start + left++];
      while (right < end)
        scratch[output++] = ids[start + right++];
    }
    memcpy(ids + start, scratch, count * sizeof(*ids));
    if (width > count / 2u)
      break;
  }
}
static size_t build_node(BallCollisionStaticMesh3D *m, size_t start,
                         size_t count, size_t capacity, size_t *scratch) {
  if (m->node_count >= capacity)
    return NONE;
  size_t index = m->node_count++;
  BallCollisionAabb3D bounds =
      tri_bounds(m->source, m->triangle_indices[start]);
  for (size_t i = 1; i < count; ++i)
    bounds =
        merge(bounds, tri_bounds(m->source, m->triangle_indices[start + i]));
  BallCollisionStaticMeshBvhNode3D node = {.bounds = bounds,
                                           .left = NONE,
                                           .right = NONE,
                                           .start = start,
                                           .count = count};
  if (count <= LEAF_TRIANGLES) {
    node.leaf = true;
    m->nodes[index] = node;
    return index;
  }
  BallCollisionVec3 span =
      ball_collision_geometry_vec3_sub(bounds.max_m, bounds.min_m);
  int axis = span.y > span.x ? 1 : 0;
  if ((axis == 0 ? span.x : span.y) < span.z)
    axis = 2;
  sort_range(m->source, m->triangle_indices, scratch, start, count, axis);
  size_t left_count = count / 2;
  node.count = 0;
  node.left = build_node(m, start, left_count, capacity, scratch);
  node.right =
      build_node(m, start + left_count, count - left_count, capacity, scratch);
  if (node.left == NONE || node.right == NONE)
    return NONE;
  m->nodes[index] = node;
  return index;
}
static bool quat_ok(BallCollisionQuat3D q) {
  double l = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  return isfinite(l) && fabs(l - 1) < 1e-8;
}
static bool vec3_ok(BallCollisionVec3 v) {
  return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}
void ball_collision_static_mesh_3d_init(BallCollisionStaticMesh3D *m) {
  if (m)
    *m = (BallCollisionStaticMesh3D){0};
}
void ball_collision_static_mesh_3d_free(BallCollisionStaticMesh3D *m) {
  if (!m)
    return;
  free(m->nodes);
  free(m->triangle_indices);
  *m = (BallCollisionStaticMesh3D){0};
}
bool ball_collision_static_mesh_3d_build(const BallCollisionMeshSource3D *s,
                                         BallCollisionVec3 position,
                                         BallCollisionQuat3D orientation,
                                         bool one_sided,
                                         BallCollisionStaticMesh3D *out) {
  if (!out || !ball_collision_mesh_source_3d_validate_for_static_surface(s) ||
      !vec3_ok(position) || !quat_ok(orientation))
    return false;
  BallCollisionStaticMesh3D r = {.source = s,
                                 .position_m = position,
                                 .orientation = orientation,
                                 .one_sided = one_sided};
  strncpy(r.asset_id, s->asset_id, sizeof(r.asset_id) - 1);
  r.nodes = calloc(2 * s->triangle_count, sizeof(*r.nodes));
  r.triangle_indices = malloc(s->triangle_count * sizeof(*r.triangle_indices));
  size_t *scratch = malloc(s->triangle_count * sizeof(*scratch));
  if (!r.nodes || !r.triangle_indices || !scratch) {
    free(scratch);
    ball_collision_static_mesh_3d_free(&r);
    return false;
  }
  for (size_t i = 0; i < s->triangle_count; ++i)
    r.triangle_indices[i] = i;
  if (build_node(&r, 0, s->triangle_count, 2 * s->triangle_count, scratch) ==
          NONE ||
      !ball_collision_static_mesh_3d_validate(&r)) {
    free(scratch);
    ball_collision_static_mesh_3d_free(&r);
    return false;
  }
  free(scratch);
  *out = r;
  return true;
}
bool ball_collision_static_mesh_3d_validate(
    const BallCollisionStaticMesh3D *m) {
  if (!m || !m->asset_id[0] ||
      !ball_collision_mesh_source_3d_validate_for_static_surface(m->source) ||
      !m->nodes || !m->triangle_indices || m->node_count == 0 ||
      !vec3_ok(m->position_m) || !quat_ok(m->orientation))
    return false;
  bool *seen = calloc(m->source->triangle_count, sizeof(*seen));
  if (!seen)
    return false;
  size_t covered = 0;
  for (size_t i = 0; i < m->node_count; ++i) {
    const BallCollisionStaticMeshBvhNode3D *n = &m->nodes[i];
    if (!ball_collision_aabb_3d_validate(&n->bounds)) {
      free(seen);
      return false;
    }
    if (n->leaf) {
      if (n->count == 0 || n->count > LEAF_TRIANGLES ||
          n->start + n->count > m->source->triangle_count) {
        free(seen);
        return false;
      }
      for (size_t j = 0; j < n->count; ++j) {
        size_t id = m->triangle_indices[n->start + j];
        if (id >= m->source->triangle_count || seen[id]) {
          free(seen);
          return false;
        }
        seen[id] = true;
        ++covered;
      }
    } else {
      if (n->count != 0 || n->left >= m->node_count ||
          n->right >= m->node_count || n->left == n->right) {
        free(seen);
        return false;
      }
      const BallCollisionAabb3D left = m->nodes[n->left].bounds;
      const BallCollisionAabb3D right = m->nodes[n->right].bounds;
      const BallCollisionAabb3D child_bounds = merge(left, right);
      if (memcmp(&n->bounds, &child_bounds, sizeof(child_bounds)) != 0) {
        free(seen);
        return false;
      }
    }
  }
  free(seen);
  return covered == m->source->triangle_count;
}
static BallCollisionVec3 invrot(BallCollisionQuat3D q, BallCollisionVec3 v) {
  q = (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
  BallCollisionVec3 u = {q.x, q.y, q.z};
  BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v),
                    uuv = ball_collision_geometry_vec3_cross(u, uv);
  return ball_collision_geometry_vec3_add(
      v, ball_collision_geometry_vec3_add(
             ball_collision_geometry_vec3_scale(uv, 2 * q.w),
             ball_collision_geometry_vec3_scale(uuv, 2)));
}
static BallCollisionVec3 rot(BallCollisionQuat3D q, BallCollisionVec3 v) {
  BallCollisionVec3 u = {q.x, q.y, q.z};
  BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v),
                    uuv = ball_collision_geometry_vec3_cross(u, uv);
  return ball_collision_geometry_vec3_add(
      v, ball_collision_geometry_vec3_add(
             ball_collision_geometry_vec3_scale(uv, 2 * q.w),
             ball_collision_geometry_vec3_scale(uuv, 2)));
}
bool ball_collision_static_mesh_3d_triangle_world(
    const BallCollisionStaticMesh3D *m, size_t triangle_index,
    BallCollisionVec3 out_vertices_m[3], BallCollisionVec3 *out_normal) {
  if (!m || !m->source || !out_vertices_m || !out_normal ||
      triangle_index >= m->source->triangle_count ||
      !vec3_ok(m->position_m) || !quat_ok(m->orientation))
    return false;
  const CoreMeshAssetRuntimeTriangle triangle =
      m->source->triangles[triangle_index];
  const size_t indices[3] = {triangle.a, triangle.b, triangle.c};
  for (size_t i = 0; i < 3; ++i)
    out_vertices_m[i] = ball_collision_geometry_vec3_add(
        m->position_m, rot(m->orientation, point(m->source, indices[i])));
  return ball_collision_geometry_vec3_normalize(
      ball_collision_geometry_vec3_cross(
          ball_collision_geometry_vec3_sub(out_vertices_m[1],
                                           out_vertices_m[0]),
          ball_collision_geometry_vec3_sub(out_vertices_m[2],
                                           out_vertices_m[0])),
      out_normal);
}
static bool overlap(BallCollisionAabb3D a, BallCollisionAabb3D b) {
  return a.min_m.x <= b.max_m.x && a.max_m.x >= b.min_m.x &&
         a.min_m.y <= b.max_m.y && a.max_m.y >= b.min_m.y &&
         a.min_m.z <= b.max_m.z && a.max_m.z >= b.min_m.z;
}
static bool query_node(const BallCollisionStaticMesh3D *m, size_t node,
                       BallCollisionAabb3D q, size_t *ids, size_t cap,
                       BallCollisionStaticMeshQuery3D *r) {
  ++r->nodes_visited;
  const BallCollisionStaticMeshBvhNode3D *n = &m->nodes[node];
  if (!overlap(n->bounds, q))
    return true;
  if (n->leaf) {
    ++r->leaves_visited;
    r->triangles_considered += n->count;
    for (size_t i = 0; i < n->count; ++i) {
      const size_t triangle_id = m->triangle_indices[n->start + i];
      if (!overlap(tri_bounds(m->source, triangle_id), q))
        continue;
      if (r->triangle_count >= cap)
        return false;
      ids[r->triangle_count++] = triangle_id;
    }
    return true;
  }
  return query_node(m, n->left, q, ids, cap, r) &&
         query_node(m, n->right, q, ids, cap, r);
}
bool ball_collision_static_mesh_3d_query_aabb(
    const BallCollisionStaticMesh3D *m, const BallCollisionAabb3D *world,
    size_t *ids, size_t cap, BallCollisionStaticMeshQuery3D *out) {
  if (!out)
    return false;
  memset(out, 0, sizeof(*out));
  if (!m || !m->source || !m->nodes || !m->triangle_indices ||
      m->node_count == 0 || !vec3_ok(m->position_m) ||
      !quat_ok(m->orientation) || !ball_collision_aabb_3d_validate(world) ||
      !ids || cap == 0)
    return false;
  BallCollisionAabb3D local = {.min_m = {INFINITY, INFINITY, INFINITY},
                               .max_m = {-INFINITY, -INFINITY, -INFINITY}};
  for (int mask = 0; mask < 8; ++mask) {
    BallCollisionVec3 p = {mask & 1 ? world->max_m.x : world->min_m.x,
                           mask & 2 ? world->max_m.y : world->min_m.y,
                           mask & 4 ? world->max_m.z : world->min_m.z};
    p = invrot(m->orientation,
               ball_collision_geometry_vec3_sub(p, m->position_m));
    local.min_m.x = fmin(local.min_m.x, p.x);
    local.min_m.y = fmin(local.min_m.y, p.y);
    local.min_m.z = fmin(local.min_m.z, p.z);
    local.max_m.x = fmax(local.max_m.x, p.x);
    local.max_m.y = fmax(local.max_m.y, p.y);
    local.max_m.z = fmax(local.max_m.z, p.z);
  }
  if (!query_node(m, 0, local, ids, cap, out)) {
    memset(out, 0, sizeof(*out));
    return false;
  }
  for (size_t i = 1; i < out->triangle_count; ++i) {
    size_t v = ids[i], j = i;
    while (j && ids[j - 1] > v) {
      ids[j] = ids[j - 1];
      --j;
    }
    ids[j] = v;
  }
  return true;
}
