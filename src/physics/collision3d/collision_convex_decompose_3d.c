#include "physics/collision3d/collision_convex_decompose_3d.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void setf(BallCollisionConvexDecompose3DFailure v,
                 BallCollisionConvexDecompose3DFailure *out) {
  if (out)
    *out = v;
}
static uint64_t hash_bytes(uint64_t h, const void *p, size_t n) {
  const unsigned char *b = p;
  for (size_t i = 0; i < n; ++i) {
    h ^= b[i];
    h *= UINT64_C(1099511628211);
  }
  return h;
}
static bool config_ok(const BallCollisionConvexDecomposeConfig3D *c) {
  return c && c->resolution >= 2 && c->resolution <= 32 &&
         c->maximum_parts >= 1 &&
         c->maximum_parts <= BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN &&
         isfinite(c->maximum_relative_volume_error) &&
         c->maximum_relative_volume_error >= 0 &&
         c->maximum_relative_volume_error <= 2;
}
BallCollisionConvexDecomposeConfig3D
ball_collision_convex_decompose_3d_default_config(void) {
  return (BallCollisionConvexDecomposeConfig3D){.resolution = 12,
                                                .maximum_parts = 64,
                                                .maximum_relative_volume_error =
                                                    .35};
}
void ball_collision_convex_decomposition_3d_init(
    BallCollisionConvexDecomposition3D *r) {
  if (r)
    *r = (BallCollisionConvexDecomposition3D){0};
}
void ball_collision_convex_decomposition_3d_free(
    BallCollisionConvexDecomposition3D *r) {
  if (!r)
    return;
  ball_collision_compound_asset_3d_free(&r->compound);
  if (r->parts)
    for (size_t i = 0; i < r->part_count; ++i)
      ball_collision_convex_asset_3d_free(&r->parts[i]);
  free(r->parts);
  *r = (BallCollisionConvexDecomposition3D){0};
}
static BallCollisionVec3 vertex(const BallCollisionMeshSource3D *s, size_t i) {
  CoreObjectVec3 p = s->vertices[i].position;
  return ball_collision_vec3(p.x, p.y, p.z);
}
static bool ray_triangle(BallCollisionVec3 o, BallCollisionVec3 d,
                         BallCollisionVec3 a, BallCollisionVec3 b,
                         BallCollisionVec3 c, double *out_t) {
  BallCollisionVec3 e1 = ball_collision_geometry_vec3_sub(b, a),
                    e2 = ball_collision_geometry_vec3_sub(c, a),
                    h = ball_collision_geometry_vec3_cross(d, e2);
  double det = ball_collision_geometry_vec3_dot(e1, h);
  if (fabs(det) < 1e-12)
    return false;
  double inv = 1 / det;
  BallCollisionVec3 s = ball_collision_geometry_vec3_sub(o, a);
  double u = inv * ball_collision_geometry_vec3_dot(s, h);
  if (u < 0 || u > 1)
    return false;
  BallCollisionVec3 q = ball_collision_geometry_vec3_cross(s, e1);
  double v = inv * ball_collision_geometry_vec3_dot(d, q);
  if (v < 0 || u + v > 1)
    return false;
  double t = inv * ball_collision_geometry_vec3_dot(e2, q);
  if (t <= 1e-10)
    return false;
  *out_t = t;
  return true;
}
static bool inside(const BallCollisionMeshSource3D *s, BallCollisionVec3 p) {
  BallCollisionVec3 d = {1, .000123, .000271};
  int hits = 0;
  for (size_t i = 0; i < s->triangle_count; ++i) {
    CoreMeshAssetRuntimeTriangle t = s->triangles[i];
    double distance;
    if (ray_triangle(p, d, vertex(s, t.a), vertex(s, t.b), vertex(s, t.c),
                     &distance))
      ++hits;
  }
  return (hits & 1) != 0;
}
static size_t index3(int r, int x, int y, int z) {
  return (size_t)x + (size_t)r * ((size_t)y + (size_t)r * (size_t)z);
}
static bool build_box(const char *id, BallCollisionVec3 half,
                      BallCollisionConvexAsset3D *out) {
  BallCollisionVec3 p[8] = {
      {-half.x, -half.y, -half.z}, {half.x, -half.y, -half.z},
      {half.x, half.y, -half.z},   {-half.x, half.y, -half.z},
      {-half.x, -half.y, half.z},  {half.x, -half.y, half.z},
      {half.x, half.y, half.z},    {-half.x, half.y, half.z}};
  BallCollisionConvexHullBuild3DFailure failure;
  return ball_collision_convex_hull_build_3d_from_points(id, p, 8, out,
                                                         &failure);
}

typedef enum ExactComponentResult {
  EXACT_COMPONENT_RESULT_NOT_APPLICABLE = 0,
  EXACT_COMPONENT_RESULT_SUCCESS,
  EXACT_COMPONENT_RESULT_FAILURE,
} ExactComponentResult;

typedef struct ExactComponentInfo {
  size_t root;
  size_t vertex_count;
  size_t triangle_count;
} ExactComponentInfo;

static size_t component_root(size_t *parents, size_t value) {
  size_t root = value;
  while (parents[root] != root)
    root = parents[root];
  while (parents[value] != value) {
    const size_t next = parents[value];
    parents[value] = root;
    value = next;
  }
  return root;
}

static void component_join(size_t *parents, size_t a, size_t b) {
  a = component_root(parents, a);
  b = component_root(parents, b);
  if (a == b)
    return;
  if (a < b)
    parents[b] = a;
  else
    parents[a] = b;
}

static void free_exact_component_parts(BallCollisionConvexDecomposition3D *r) {
  for (size_t i = 0; i < r->part_count; ++i)
    ball_collision_convex_asset_3d_free(&r->parts[i]);
  r->part_count = 0;
  r->decomposed_volume_m3 = 0.0;
  r->relative_volume_error = 0.0;
}

static ExactComponentResult build_exact_convex_components(
    const BallCollisionMeshSource3D *source,
    const BallCollisionConvexDecomposeConfig3D *config,
    BallCollisionConvexDecomposition3D *result) {
  if (source->connected_component_count <= 1u ||
      source->connected_component_count > config->maximum_parts)
    return EXACT_COMPONENT_RESULT_NOT_APPLICABLE;

  size_t *parents = malloc(source->vertex_count * sizeof(*parents));
  size_t *component_by_vertex = malloc(source->vertex_count * sizeof(*component_by_vertex));
  size_t *local_index_by_vertex = malloc(source->vertex_count * sizeof(*local_index_by_vertex));
  ExactComponentInfo *components = calloc(source->connected_component_count, sizeof(*components));
  BallCollisionCompoundChild3D *children = calloc(source->connected_component_count, sizeof(*children));
  if (parents == NULL || component_by_vertex == NULL || local_index_by_vertex == NULL ||
      components == NULL || children == NULL) {
    free(parents);
    free(component_by_vertex);
    free(local_index_by_vertex);
    free(components);
    free(children);
    return EXACT_COMPONENT_RESULT_FAILURE;
  }

  for (size_t i = 0; i < source->vertex_count; ++i) {
    parents[i] = i;
    component_by_vertex[i] = SIZE_MAX;
    local_index_by_vertex[i] = SIZE_MAX;
  }
  for (size_t i = 0; i < source->triangle_count; ++i) {
    const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
    component_join(parents, triangle.a, triangle.b);
    component_join(parents, triangle.b, triangle.c);
  }

  size_t component_count = 0;
  for (size_t i = 0; i < source->vertex_count; ++i) {
    const size_t root = component_root(parents, i);
    size_t component_index = SIZE_MAX;
    for (size_t j = 0; j < component_count; ++j)
      if (components[j].root == root) {
        component_index = j;
        break;
      }
    if (component_index == SIZE_MAX) {
      if (component_count >= source->connected_component_count) {
        free(parents); free(component_by_vertex); free(local_index_by_vertex);
        free(components); free(children);
        return EXACT_COMPONENT_RESULT_FAILURE;
      }
      component_index = component_count++;
      components[component_index].root = root;
    }
    component_by_vertex[i] = component_index;
    ++components[component_index].vertex_count;
  }
  if (component_count != source->connected_component_count) {
    free(parents); free(component_by_vertex); free(local_index_by_vertex);
    free(components); free(children);
    return EXACT_COMPONENT_RESULT_FAILURE;
  }
  for (size_t i = 0; i < source->triangle_count; ++i) {
    const CoreMeshAssetRuntimeTriangle triangle = source->triangles[i];
    const size_t component_index = component_by_vertex[triangle.a];
    if (component_index != component_by_vertex[triangle.b] ||
        component_index != component_by_vertex[triangle.c]) {
      free(parents); free(component_by_vertex); free(local_index_by_vertex);
      free(components); free(children);
      return EXACT_COMPONENT_RESULT_FAILURE;
    }
    ++components[component_index].triangle_count;
  }

  ExactComponentResult outcome = EXACT_COMPONENT_RESULT_SUCCESS;
  for (size_t component_index = 0; component_index < component_count; ++component_index) {
    CoreMeshAssetRuntimeVertex *vertices = calloc(
        components[component_index].vertex_count, sizeof(*vertices));
    CoreMeshAssetRuntimeTriangle *triangles = calloc(
        components[component_index].triangle_count, sizeof(*triangles));
    if (vertices == NULL || triangles == NULL) {
      free(vertices);
      free(triangles);
      outcome = EXACT_COMPONENT_RESULT_FAILURE;
      break;
    }
    BallCollisionVec3 minimum = {INFINITY, INFINITY, INFINITY};
    BallCollisionVec3 maximum = {-INFINITY, -INFINITY, -INFINITY};
    size_t vertex_count = 0;
    for (size_t i = 0; i < source->vertex_count; ++i) {
      if (component_by_vertex[i] != component_index)
        continue;
      local_index_by_vertex[i] = vertex_count;
      vertices[vertex_count] = source->vertices[i];
      const CoreObjectVec3 point = vertices[vertex_count].position;
      if (point.x < minimum.x) minimum.x = point.x;
      if (point.y < minimum.y) minimum.y = point.y;
      if (point.z < minimum.z) minimum.z = point.z;
      if (point.x > maximum.x) maximum.x = point.x;
      if (point.y > maximum.y) maximum.y = point.y;
      if (point.z > maximum.z) maximum.z = point.z;
      ++vertex_count;
    }
    size_t triangle_count = 0;
    for (size_t i = 0; i < source->triangle_count; ++i) {
      const CoreMeshAssetRuntimeTriangle source_triangle = source->triangles[i];
      if (component_by_vertex[source_triangle.a] != component_index)
        continue;
      CoreMeshAssetRuntimeTriangle triangle = source_triangle;
      triangle.a = local_index_by_vertex[source_triangle.a];
      triangle.b = local_index_by_vertex[source_triangle.b];
      triangle.c = local_index_by_vertex[source_triangle.c];
      triangles[triangle_count++] = triangle;
    }
    char component_id[64];
    snprintf(component_id, sizeof(component_id), "part_%04zu", component_index);
    BallCollisionMeshSource3D component_source = {
        .vertices = vertices,
        .vertex_count = vertex_count,
        .triangles = triangles,
        .triangle_count = triangle_count,
        .local_bounds = {minimum, maximum},
        .connected_component_count = 1,
        .closed_manifold = true,
        .consistently_wound = true,
    };
    strncpy(component_source.asset_id, component_id,
            sizeof(component_source.asset_id) - 1u);
    BallCollisionConvexAsset3DFailure asset_failure;
    if (!ball_collision_convex_asset_3d_from_mesh_source(
            &component_source, &result->parts[component_index], &asset_failure)) {
      outcome = asset_failure == BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NON_CONVEX
                    ? EXACT_COMPONENT_RESULT_NOT_APPLICABLE
                    : EXACT_COMPONENT_RESULT_FAILURE;
      free(vertices);
      free(triangles);
      break;
    }
    free(vertices);
    free(triangles);
    children[component_index] = (BallCollisionCompoundChild3D){
        .asset = &result->parts[component_index],
        .local_orientation = {1, 0, 0, 0},
    };
    strcpy(children[component_index].child_id, component_id);
    result->decomposed_volume_m3 += result->parts[component_index].volume_m3;
    ++result->part_count;
  }

  if (outcome == EXACT_COMPONENT_RESULT_SUCCESS) {
    result->relative_volume_error = fabs(
        result->decomposed_volume_m3 - result->source_volume_m3) /
        result->source_volume_m3;
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (result->relative_volume_error > config->maximum_relative_volume_error ||
        !ball_collision_compound_asset_3d_build(
            source->asset_id, children, component_count, true,
            &result->compound, &compound_failure))
      outcome = EXACT_COMPONENT_RESULT_FAILURE;
    else
      result->exact_convex_fast_path = true;
  }
  if (outcome != EXACT_COMPONENT_RESULT_SUCCESS)
    free_exact_component_parts(result);
  free(parents);
  free(component_by_vertex);
  free(local_index_by_vertex);
  free(components);
  free(children);
  return outcome;
}

bool ball_collision_convex_decompose_3d(
    const BallCollisionMeshSource3D *s,
    const BallCollisionConvexDecomposeConfig3D *c,
    BallCollisionConvexDecomposition3D *out,
    BallCollisionConvexDecompose3DFailure *f) {
  setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_NONE, f);
  if (!out || !ball_collision_mesh_source_3d_validate_for_decomposition(s)) {
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_INVALID_INPUT, f);
    return false;
  }
  if (!config_ok(c)) {
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_CONFIG, f);
    return false;
  }
  BallCollisionPolyhedronMass3D mass;
  if (!ball_collision_polyhedron_mass_3d_compute(s, 1, &mass)) {
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET, f);
    return false;
  }
  BallCollisionConvexDecomposition3D r = {0};
  strncpy(r.asset_id, s->asset_id, sizeof(r.asset_id) - 1);
  r.config = *c;
  r.source_volume_m3 = mass.volume_m3;
  r.source_hash = UINT64_C(1469598103934665603);
  for (size_t i = 0; i < s->vertex_count; ++i)
    r.source_hash = hash_bytes(r.source_hash, &s->vertices[i].position,
                               sizeof(s->vertices[i].position));
  for (size_t i = 0; i < s->triangle_count; ++i) {
    size_t ids[3] = {s->triangles[i].a, s->triangles[i].b, s->triangles[i].c};
    r.source_hash = hash_bytes(r.source_hash, ids, sizeof(ids));
  }
  r.settings_hash = UINT64_C(1469598103934665603);
  r.settings_hash =
      hash_bytes(r.settings_hash, &c->resolution, sizeof(c->resolution));
  r.settings_hash =
      hash_bytes(r.settings_hash, &c->maximum_parts, sizeof(c->maximum_parts));
  r.settings_hash =
      hash_bytes(r.settings_hash, &c->maximum_relative_volume_error,
                 sizeof(c->maximum_relative_volume_error));
  r.parts = calloc(c->maximum_parts, sizeof(*r.parts));
  if (!r.parts) {
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ALLOCATION, f);
    return false;
  }
  BallCollisionConvexAsset3DFailure af;
  if (s->connected_component_count == 1 &&
      ball_collision_convex_asset_3d_from_mesh_source(s, &r.parts[0], &af)) {
    r.part_count = 1;
    r.exact_convex_fast_path = true;
    r.decomposed_volume_m3 = r.parts[0].volume_m3;
    r.relative_volume_error = 0;
    BallCollisionCompoundChild3D child = {.child_id = "part_0000",
                                          .asset = &r.parts[0],
                                          .local_orientation = {1, 0, 0, 0}};
    BallCollisionCompoundAsset3DFailure cf;
    if (!ball_collision_compound_asset_3d_build(s->asset_id, &child, 1, true,
                                                &r.compound, &cf)) {
      ball_collision_convex_decomposition_3d_free(&r);
      setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET, f);
      return false;
    }
    *out = r;
    return true;
  }
  const ExactComponentResult exact_components =
      build_exact_convex_components(s, c, &r);
  if (exact_components == EXACT_COMPONENT_RESULT_SUCCESS) {
    *out = r;
    return true;
  }
  if (exact_components == EXACT_COMPONENT_RESULT_FAILURE) {
    ball_collision_convex_decomposition_3d_free(&r);
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET, f);
    return false;
  }
  int n = c->resolution;
  size_t cells = (size_t)n * n * n;
  bool *occupied = calloc(cells, sizeof(*occupied)),
       *used = calloc(cells, sizeof(*used));
  BallCollisionCompoundChild3D *children =
      calloc(c->maximum_parts, sizeof(*children));
  if (!occupied || !used || !children) {
    free(occupied);
    free(used);
    free(children);
    ball_collision_convex_decomposition_3d_free(&r);
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ALLOCATION, f);
    return false;
  }
  BallCollisionVec3 span = ball_collision_geometry_vec3_sub(
                        s->local_bounds.max_m, s->local_bounds.min_m),
                    cell = {span.x / n, span.y / n, span.z / n};
  for (int z = 0; z < n; ++z)
    for (int y = 0; y < n; ++y)
      for (int x = 0; x < n; ++x) {
        BallCollisionVec3 p = {s->local_bounds.min_m.x + (x + .5) * cell.x,
                               s->local_bounds.min_m.y + (y + .5) * cell.y,
                               s->local_bounds.min_m.z + (z + .5) * cell.z};
        if (inside(s, p)) {
          occupied[index3(n, x, y, z)] = true;
          ++r.occupied_cells;
        }
      }
  if (!r.occupied_cells) {
    free(occupied);
    free(used);
    free(children);
    ball_collision_convex_decomposition_3d_free(&r);
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_EMPTY, f);
    return false;
  }
  for (int z = 0; z < n; ++z)
    for (int y = 0; y < n; ++y)
      for (int x = 0; x < n; ++x) {
        size_t base = index3(n, x, y, z);
        if (!occupied[base] || used[base])
          continue;
        int x2 = x + 1;
        while (x2 < n && occupied[index3(n, x2, y, z)] &&
               !used[index3(n, x2, y, z)])
          ++x2;
        int y2 = y + 1;
        bool grow = true;
        while (y2 < n && grow) {
          for (int xx = x; xx < x2; ++xx)
            if (!occupied[index3(n, xx, y2, z)] || used[index3(n, xx, y2, z)])
              grow = false;
          if (grow)
            ++y2;
        }
        int z2 = z + 1;
        grow = true;
        while (z2 < n && grow) {
          for (int yy = y; yy < y2; ++yy)
            for (int xx = x; xx < x2; ++xx)
              if (!occupied[index3(n, xx, yy, z2)] ||
                  used[index3(n, xx, yy, z2)])
                grow = false;
          if (grow)
            ++z2;
        }
        if (r.part_count >= c->maximum_parts) {
          free(occupied);
          free(used);
          free(children);
          ball_collision_convex_decomposition_3d_free(&r);
          setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_PART_CAPACITY, f);
          return false;
        }
        for (int zz = z; zz < z2; ++zz)
          for (int yy = y; yy < y2; ++yy)
            for (int xx = x; xx < x2; ++xx)
              used[index3(n, xx, yy, zz)] = true;
        char id[64];
        snprintf(id, sizeof(id), "part_%04zu", r.part_count);
        BallCollisionVec3 half = {.5 * (x2 - x) * cell.x,
                                  .5 * (y2 - y) * cell.y,
                                  .5 * (z2 - z) * cell.z};
        if (!build_box(id, half, &r.parts[r.part_count])) {
          free(occupied);
          free(used);
          free(children);
          ball_collision_convex_decomposition_3d_free(&r);
          setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET, f);
          return false;
        }
        BallCollisionVec3 center = {
            s->local_bounds.min_m.x + .5 * (x + x2) * cell.x,
            s->local_bounds.min_m.y + .5 * (y + y2) * cell.y,
            s->local_bounds.min_m.z + .5 * (z + z2) * cell.z};
        children[r.part_count] =
            (BallCollisionCompoundChild3D){.asset = &r.parts[r.part_count],
                                           .local_position_m = center,
                                           .local_orientation = {1, 0, 0, 0}};
        strcpy(children[r.part_count].child_id, id);
        ++r.part_count;
      }
  r.decomposed_volume_m3 = r.occupied_cells * cell.x * cell.y * cell.z;
  r.relative_volume_error =
      fabs(r.decomposed_volume_m3 - r.source_volume_m3) / r.source_volume_m3;
  free(occupied);
  free(used);
  if (r.relative_volume_error > c->maximum_relative_volume_error) {
    free(children);
    ball_collision_convex_decomposition_3d_free(&r);
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_VOLUME_BUDGET, f);
    return false;
  }
  BallCollisionCompoundAsset3DFailure cf;
  if (!ball_collision_compound_asset_3d_build(
          s->asset_id, children, r.part_count, true, &r.compound, &cf)) {
    free(children);
    ball_collision_convex_decomposition_3d_free(&r);
    setf(BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET, f);
    return false;
  }
  free(children);
  *out = r;
  return true;
}
const char *ball_collision_convex_decompose_3d_failure_name(
    BallCollisionConvexDecompose3DFailure f) {
  switch (f) {
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_NONE:
    return "none";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_INVALID_INPUT:
    return "invalid_input";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_CONFIG:
    return "config";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ALLOCATION:
    return "allocation";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_EMPTY:
    return "empty";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_PART_CAPACITY:
    return "part_capacity";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_VOLUME_BUDGET:
    return "volume_budget";
  case BALL_COLLISION_CONVEX_DECOMPOSE_3D_FAILURE_ASSET:
    return "asset";
  }
  return "unknown";
}
