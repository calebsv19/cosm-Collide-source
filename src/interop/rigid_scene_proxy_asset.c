#define _DARWIN_C_SOURCE
#include "interop/rigid_scene_proxy_asset.h"
#include "interop/rigid_scene_proxy_partition.h"
#include "core_scene_compile.h"
#include "physics/collision3d/collision_compound_principal_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/collision3d/collision_convex_overlap_3d.h"
#include "physics/collision3d/collision_source_capacity_3d.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static bool fail(char *e, size_t n, const char *why) {
  if (e && n)
    snprintf(e, n, "%s", why);
  return false;
}
static const char *text(const cJSON *j, const char *k) {
  const cJSON *v = cJSON_GetObjectItemCaseSensitive(j, k);
  return cJSON_IsString(v) ? v->valuestring : "";
}
static bool digest(const char *p) {
  return strlen(p) == 64 && strspn(p, "0123456789abcdef") == 64;
}
static bool fields(const cJSON *j, const char **keys, size_t count) {
  if (!cJSON_IsObject(j))
    return false;
  size_t seen = 0;
  for (const cJSON *v = j->child; v; v = v->next) {
    size_t k = 0;
    while (k < count && strcmp(keys[k], v->string))
      k++;
    if (k == count)
      return false;
    for (const cJSON *b = j->child; b != v; b = b->next)
      if (!strcmp(b->string, v->string))
        return false;
    seen++;
  }
  return seen == count;
}
static char *read_pin(const char *p, const char *expected, size_t limit,
                      size_t *n) {
  int fd = open(p, O_RDONLY | O_NOFOLLOW);
  struct stat s;
  if (fd < 0)
    return NULL;
  if (fstat(fd, &s) || !S_ISREG(s.st_mode) || s.st_size <= 0 ||
      (uint64_t)s.st_size > limit) {
    close(fd);
    return NULL;
  }
  char *b = malloc((size_t)s.st_size + 1);
  size_t done = 0;
  while (b && done < (size_t)s.st_size) {
    ssize_t z = read(fd, b + done, (size_t)s.st_size - done);
    if (z <= 0)
      break;
    done += (size_t)z;
  }
  char extra;
  bool ok = b && done == (size_t)s.st_size && read(fd, &extra, 1) == 0;
  close(fd);
  char hash[65] = {0};
  if (ok) {
    b[done] = 0;
    core_scene_compile_sha256(b, done, hash);
    ok = !expected || !strcmp(expected, hash);
  }
  if (!ok) {
    free(b);
    return NULL;
  }
  *n = done;
  return b;
}
static bool snapshot(const char *p, const char *b, size_t n) {
  int fd = open(p, O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0)
    return false;
  size_t done = 0;
  while (done < n) {
    ssize_t z = write(fd, b + done, n - done);
    if (z <= 0)
      break;
    done += (size_t)z;
  }
  bool ok = done == n && !fsync(fd);
  if (close(fd))
    ok = false;
  return ok;
}

/* Authored facets are proposals: the existing native closed-source, winding,
 * degeneracy, convexity, positive mass and inertia checks decide acceptance.
 * This avoids discarding a valid tessellation and reconstructing it from points.
 */
static bool mesh_cell(const BallCollisionVec3 *points, size_t count,
                      const cJSON *faces, const char *name,
                      BallCollisionConvexAsset3D *out) {
  int fc = cJSON_IsArray(faces) ? cJSON_GetArraySize(faces) : 0;
  if (count < 4 || count > 128 || fc < 4 || fc > 256)
    return false;
  CoreMeshAssetRuntimeVertex vertices[128] = {0};
  CoreMeshAssetRuntimeTriangle triangles[256] = {0};
  CoreMeshAssetRuntimeDocument document = {0};
  snprintf(document.contract.asset_id, sizeof(document.contract.asset_id), "%s", name);
  document.contract.asset_type = CORE_MESH_ASSET_TYPE_SOLID_MESH;
  document.vertices = vertices;
  document.triangles = triangles;
  document.vertex_count = document.contract.vertex_count = count;
  document.triangle_count = document.contract.triangle_count = (size_t)fc;
  CoreObjectVec3 low = {INFINITY, INFINITY, INFINITY};
  CoreObjectVec3 high = {-INFINITY, -INFINITY, -INFINITY};
  for (size_t i = 0; i < count; i++) {
    vertices[i].position = (CoreObjectVec3){points[i].x, points[i].y, points[i].z};
    low.x = fmin(low.x, points[i].x); low.y = fmin(low.y, points[i].y); low.z = fmin(low.z, points[i].z);
    high.x = fmax(high.x, points[i].x); high.y = fmax(high.y, points[i].y); high.z = fmax(high.z, points[i].z);
  }
  document.contract.local_bounds = (CoreMeshAssetBounds3){.min=low, .max=high};
  for (int i = 0; i < fc; i++) {
    const cJSON *face = cJSON_GetArrayItem(faces, i);
    if (!cJSON_IsArray(face) || cJSON_GetArraySize(face) != 3)
      return false;
    size_t ids[3];
    for (int k = 0; k < 3; k++) {
      const cJSON *index = cJSON_GetArrayItem(face, k);
      if (!cJSON_IsNumber(index) || !isfinite(index->valuedouble) ||
          index->valuedouble < 0 || index->valuedouble >= (double)count ||
          floor(index->valuedouble) != index->valuedouble)
        return false;
      ids[k] = (size_t)index->valuedouble;
    }
    triangles[i].a = ids[0]; triangles[i].b = ids[1]; triangles[i].c = ids[2];
    strcpy(triangles[i].surface_group_id, "collision");
  }
  BallCollisionMeshSource3D source = {0};
  BallCollisionMeshSource3DFailure sf;
  BallCollisionConvexAsset3DFailure cf;
  return ball_collision_mesh_source_3d_from_runtime_document(&document, &source, &sf) &&
         ball_collision_convex_asset_3d_from_mesh_source(&source, out, &cf);
}

typedef BallRigidProxyDomain Domain;
static bool number(const cJSON *x, double *out) {
  if (!cJSON_IsNumber(x) || !isfinite(x->valuedouble))
    return false;
  *out = x->valuedouble;
  return true;
}
static bool vector(const cJSON *j, double *out, size_t count) {
  if (!cJSON_IsArray(j) || cJSON_GetArraySize(j) != (int)count)
    return false;
  for (size_t i = 0; i < count; i++)
    if (!number(cJSON_GetArrayItem(j, (int)i), &out[i]))
      return false;
  return true;
}
static double dot4(const double p[4], BallCollisionVec3 v) {
  return p[0] * v.x + p[1] * v.y + p[2] * v.z - p[3];
}
static bool separated(const Domain *a, const Domain *b) {
  for (size_t i = 0; i < a->count; i++)
    for (size_t j = 0; j < b->count; j++) {
      bool opposite = true;
      for (size_t k = 0; k < 4; k++)
        opposite &= fabs(a->planes[i][k] + b->planes[j][k]) <= 1e-12;
      if (opposite)
        return true;
    }
  return false;
}
static bool in_hull(const BallCollisionConvexAsset3D *a, BallCollisionVec3 p,
                    uint64_t *work) {
  for (size_t i = 0; i < a->face_count; i++) {
    if (++*work > UINT64_C(1000000000))
      return false;
    const BallCollisionConvexAssetFace3D *f = &a->faces[i];
    double d = ball_collision_geometry_vec3_dot(
        f->outward_normal, ball_collision_geometry_vec3_sub(
                               p, a->local_vertices[f->vertex_indices[0]]));
    if (!isfinite(d) || d > 1e-6)
      return false;
  }
  return true;
}
static double area(const BallCollisionVec3 *p, size_t count) {
  double a = 0;
  for (size_t i = 1; i + 1 < count; i++) {
    BallCollisionVec3 c = ball_collision_geometry_vec3_cross(
        ball_collision_geometry_vec3_sub(p[i], p[0]),
        ball_collision_geometry_vec3_sub(p[i + 1], p[0]));
    a += sqrt(ball_collision_geometry_vec3_dot(c, c)) * .5;
  }
  return a;
}
/* Clip original visual triangles into disjoint declared cells. Every clipped
 * convex polygon must fit its native hull, and the pieces cover the triangle.
 * Boundary ownership avoids counting a coplanar triangle twice. This models
 * conservative geometry, not exact source-volume fidelity. */
static bool covered(const CoreMeshAssetRuntimeDocument *v,
                    const BallCollisionConvexAsset3D *parts,
                    const Domain *domains, size_t count) {
  uint64_t work = 0;
  for (size_t t = 0; t < v->triangle_count; t++) {
    CoreMeshAssetRuntimeTriangle f = v->triangles[t];
    if (f.a >= v->vertex_count || f.b >= v->vertex_count ||
        f.c >= v->vertex_count)
      return false;
    size_t ids[] = {f.a, f.b, f.c};
    BallCollisionVec3 original[3];
    for (size_t k = 0; k < 3; k++) {
      CoreObjectVec3 p = v->vertices[ids[k]].position;
      original[k] = (BallCollisionVec3){p.x, p.y, p.z};
    }
    double full = area(original, 3), total = 0;
    if (!isfinite(full))
      return false;
    for (size_t i = 0; i < count; i++) {
      BallCollisionVec3 polygon[32], next[32];
      memcpy(polygon, original, sizeof(original));
      size_t pc = 3;
      for (size_t plane = 0; plane < domains[i].count && pc; plane++) {
        const double *h = domains[i].planes[plane];
        bool coplanar = true;
        for (size_t k = 0; k < pc; k++)
          coplanar &= fabs(dot4(h, polygon[k])) <= 1e-10;
        if (coplanar) {
          size_t k = 0;
          while (k < 3 && fabs(h[k]) <= 1e-12)
            k++;
          if (k < 3 && h[k] < 0) {
            pc = 0;
            break;
          }
          continue;
        }
        size_t nc = 0;
        for (size_t k = 0; k < pc; k++) {
          if ((work += 2) > UINT64_C(1000000000))
            return false;
          BallCollisionVec3 a = polygon[k], b = polygon[(k + 1) % pc];
          double da = dot4(h, a), db = dot4(h, b);
          if (da <= 0) {
            if (nc == 32)
              return false;
            next[nc++] = a;
          }
          if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
            if (nc == 32)
              return false;
            next[nc++] = ball_collision_geometry_vec3_add(
                a, ball_collision_geometry_vec3_scale(
                       ball_collision_geometry_vec3_sub(b, a), da / (da - db)));
          }
        }
        pc = nc;
        memcpy(polygon, next, pc * sizeof(*polygon));
      }
      if (pc < 3)
        continue;
      /* Clipping may retain [A,B,A]: three entries but only an edge.
       * Exact coordinate equality only; do not discard thin positive-area
       * polygons using an area tolerance. Other cells must still cover the
       * complete original triangle below. Stop counting at three distinct
       * points; hull checks and area arithmetic otherwise remain unchanged. */
      size_t distinct[3], distinct_count = 0;
      for (size_t k = 0; k < pc && distinct_count < 3; k++) {
        bool seen = false;
        for (size_t j = 0; j < distinct_count; j++) {
          if (++work > UINT64_C(1000000000))
            return false;
          BallCollisionVec3 a = polygon[k], b = polygon[distinct[j]];
          seen |= a.x == b.x && a.y == b.y && a.z == b.z;
        }
        if (!seen)
          distinct[distinct_count++] = k;
      }
      if (distinct_count < 3)
        continue;
      for (size_t k = 0; k < pc; k++)
        if (!in_hull(&parts[i], polygon[k], &work))
          return false;
      total += area(polygon, pc);
    }
    if (total + 1e-7 * full + 1e-13 < full)
      return false;
  }
  return true;
}
static bool load_document(const char *root, const char *name, const char *hash,
                          CoreMeshAssetRuntimeDocument *out) {
  char file[2048], stage[] = "/private/tmp/ball-proxy-document-XXXXXX",
                   temp[2048];
  snprintf(file, sizeof(file), "%s/%s", root, name);
  size_t z = 0;
  char *raw = read_pin(file, hash, BALL_COLLISION_SOURCE_PROFILE_MAX_BYTES, &z);
  if (!raw)
    return false;
  bool made = mkdtemp(stage) != NULL, ok = made;
  if (ok) {
    snprintf(temp, sizeof(temp), "%s/document.json", stage);
    ok = snapshot(temp, raw, z) &&
         core_mesh_asset_runtime_document_load_file(temp, out).code == CORE_OK;
    unlink(temp);
  }
  if (made)
    rmdir(stage);
  free(raw);
  return ok;
}
static bool same_scaled(const CoreMeshAssetRuntimeDocument *original,
                        const CoreMeshAssetRuntimeDocument *visual,
                        const double scale[3]) {
  if (original->vertex_count != visual->vertex_count ||
      original->triangle_count != visual->triangle_count)
    return false;
  for (size_t i = 0; i < visual->vertex_count; i++) {
    CoreObjectVec3 a = original->vertices[i].position,
                   b = visual->vertices[i].position;
    double x[] = {a.x, a.y, a.z}, y[] = {b.x, b.y, b.z};
    for (size_t k = 0; k < 3; k++)
      if (!isfinite(y[k]) ||
          fabs(x[k] * scale[k] - y[k]) > 1e-12 * fmax(1, fabs(y[k])))
        return false;
  }
  for (size_t i = 0; i < visual->triangle_count; i++) {
    CoreMeshAssetRuntimeTriangle a = original->triangles[i],
                                 b = visual->triangles[i];
    if (a.a != b.a || a.b != b.b || a.c != b.c)
      return false;
  }
  return true;
}
bool ball_rigid_scene_proxy_load(const char *root, const char *id,
                                 const char *policy, BallRigidSceneAsset *out,
                                 char *error, size_t n) {
  const char *keys[] = {"schema",       "asset_id",
                        "profile",      "visual_sha256",
                        "model_sha256", "original_input_sha256",
                        "scale_xyz"};
  char file[2048];
  snprintf(file, sizeof(file), "%s/proxy-collision.json", root);
  size_t z = 0;
  char *raw = read_pin(file, NULL, 1048576, &z);
  cJSON *j = raw ? cJSON_ParseWithLengthOpts(raw, z + 1, NULL, 1) : NULL;
  char manifest_hash[65] = {0};
  if (raw)
    core_scene_compile_sha256(raw, z, manifest_hash);
  free(raw);
  double scale[3];
  bool ok = policy && fields(j, keys, 7) &&
            !strcmp(text(j, "schema"), "ball_convex_cell_proxy_scene_v1") &&
            !strcmp(text(j, "asset_id"), id) &&
            !strcmp(text(j, "profile"), policy) &&
            (!strcmp(policy, "surface_parts_v1") ||
             !strcmp(policy, "surface_fitted64_v1") ||
             !strcmp(policy, "filled_envelope_v1")) &&
            vector(cJSON_GetObjectItemCaseSensitive(j, "scale_xyz"), scale, 3);
  for (size_t k = 0; ok && k < 3; k++)
    ok = scale[k] > 0;
  for (size_t i = 3; ok && i < 6; i++)
    ok = digest(text(j, keys[i]));
  if (!ok) {
    cJSON_Delete(j);
    return fail(error, n, "proxy_explicit_policy_or_manifest");
  }
  snprintf(file, sizeof(file), "%s/model.json", root);
  raw = read_pin(file, text(j, "model_sha256"), 2097152, &z);
  cJSON *model = raw ? cJSON_ParseWithLengthOpts(raw, z + 1, NULL, 1) : NULL;
  free(raw);
  const char *model_keys[] = {"schema", "parts"};
  cJSON *parts = cJSON_GetObjectItemCaseSensitive(model, "parts");
  size_t count = cJSON_IsArray(parts) ? (size_t)cJSON_GetArraySize(parts) : 0;
  bool mesh_cells = !strcmp(text(model, "schema"), "ball_authored_convex_cells_v2");
  ok = fields(model, model_keys, 2) &&
       ((!mesh_cells && !strcmp(text(model, "schema"), "ball_authored_convex_cells_v1")) ||
        (mesh_cells && !strcmp(policy, "surface_fitted64_v1"))) &&
       count > 0 && count <= (!strcmp(policy, "surface_fitted64_v1") ? 64u : 32u) &&
       (strcmp(policy, "filled_envelope_v1") || count == 1);
  out->proxy_mesh_cells = mesh_cells;
  const char *reason = "proxy_native_hulls_or_domains";
  Domain domains[64] = {0};
  out->proxy_parts = ok ? calloc(count, sizeof(*out->proxy_parts)) : NULL;
  ok = ok && out->proxy_parts;
  out->proxy_part_count = ok ? count : 0;
  BallCollisionCompoundChild3D children[64] = {0};
  double volume = 0;
  for (size_t i = 0; ok && i < count; i++) {
    cJSON *part = cJSON_GetArrayItem(parts, (int)i),
          *points = cJSON_GetObjectItemCaseSensitive(part, "points"),
          *planes = cJSON_GetObjectItemCaseSensitive(part, "planes");
    const char *part_keys[] = {"points", "planes", "triangles"};
    int vertices = cJSON_IsArray(points) ? cJSON_GetArraySize(points) : 0;
    int plane_count = cJSON_IsArray(planes) ? cJSON_GetArraySize(planes) : -1;
    ok = fields(part, part_keys, mesh_cells ? 3 : 2) && vertices >= 4 && vertices <= 128 &&
         plane_count >= 0 && plane_count <= 10;
    BallCollisionVec3 cloud[128];
    for (int k = 0; ok && k < vertices; k++) {
      double p[3];
      ok = vector(cJSON_GetArrayItem(points, k), p, 3);
      if (ok)
        cloud[k] = (BallCollisionVec3){p[0], p[1], p[2]};
    }
    domains[i].count = (size_t)(plane_count < 0 ? 0 : plane_count);
    for (int k = 0; ok && k < plane_count; k++) {
      double *h = domains[i].planes[k];
      ok = vector(cJSON_GetArrayItem(planes, k), h, 4) &&
           fabs(h[0] * h[0] + h[1] * h[1] + h[2] * h[2] - 1) < 1e-8;
      for (int v = 0; ok && v < vertices; v++)
        ok = dot4(h, cloud[v]) <= 1e-8;
    }
    BallCollisionConvexHullBuild3DFailure failure;
    char name[64];
    snprintf(name, sizeof(name), "proxy_%03zu", i);
    if (ok)
      ok = mesh_cells ? mesh_cell(cloud, (size_t)vertices,
               cJSON_GetObjectItemCaseSensitive(part, "triangles"), name, &out->proxy_parts[i]) :
           ball_collision_convex_hull_build_3d_from_points(
               name, cloud, (size_t)vertices, &out->proxy_parts[i], &failure);
    if (ok) {
      strcpy(children[i].child_id, name);
      children[i].asset = &out->proxy_parts[i];
      children[i].local_orientation.w = 1;
      volume += out->proxy_parts[i].volume_m3;
    }
  }
  if (!ok) {
    cJSON_Delete(model);
    cJSON_Delete(j);
    return fail(error, n, mesh_cells ? "proxy_closed_convex_mesh_or_domains" : reason);
  }
  reason = "proxy_minimum_volume_or_disjoint_domains";
  for (size_t i = 0; ok && i < count; i++) {
    ok = out->proxy_parts[i].volume_m3 >= volume * .0025;
    for (size_t k = i + 1; ok && k < count; k++)
      ok = separated(&domains[i], &domains[k]);
  }
  if (!ok) {
    cJSON_Delete(model);
    cJSON_Delete(j);
    return fail(error, n, reason);
  }
  reason = "proxy_overlap_certificate";
  BallConvexOverlap3D overlap = {0};
  if (ok)
    ok = (mesh_cells ? ball_rigid_proxy_partition_overlap(out->proxy_parts, domains,
                   count, UINT64_C(100000000), &overlap) :
             ball_collision_convex_overlap_3d_measure(out->proxy_parts, count,
                   UINT64_C(100000000), &overlap)) &&
         overlap.pairwise_volume_upper_m3 <= volume * 1e-8;
  if (!ok) {
    cJSON_Delete(model);
    cJSON_Delete(j);
    return fail(error, n, reason);
  }
  out->proxy_overlap_upper_m3 = overlap.pairwise_volume_upper_m3;
  out->proxy_overlap_work = overlap.work;
  reason = "proxy_compound_principal_frame";
  BallCollisionCompoundAsset3D compound = {0};
  BallCollisionCompoundAsset3DFailure failure;
  if (ok)
    ok = ball_collision_compound_asset_3d_build(id, children, count, true,
                                                &compound, &failure) &&
         ball_collision_compound_asset_principalize_3d(
             &compound, id, &out->compound, &out->frame);
  ball_collision_compound_asset_3d_free(&compound);
  cJSON_Delete(model);
  if (!ok) {
    cJSON_Delete(j);
    return fail(error, n, reason);
  }
  reason = "proxy_visual_documents_scale_or_triangle_coverage";
  CoreMeshAssetRuntimeDocument original;
  core_mesh_asset_runtime_document_init(&original);
  if (ok)
    ok = load_document(root, "original.json", text(j, "original_input_sha256"),
                       &original) &&
         load_document(root, "visible.json", text(j, "visual_sha256"),
                       &out->visible);
  if (ok)
    ok = out->visible.vertex_count > 0 &&
         out->visible.vertex_count <=
             BALL_COLLISION_SOURCE_PROFILE_MAX_VERTICES &&
         out->visible.triangle_count > 0 &&
         out->visible.triangle_count <=
             BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES &&
         strlen(out->visible.contract.asset_id) < 64 &&
         same_scaled(&original, &out->visible, scale) &&
         covered(&out->visible, out->proxy_parts, domains, count);
  core_mesh_asset_runtime_document_free(&original);
  if (!ok) {
    cJSON_Delete(j);
    return fail(error, n, reason);
  }
  reason = "proxy_bounds";
  double low[3] = {INFINITY, INFINITY, INFINITY},
         high[3] = {-INFINITY, -INFINITY, -INFINITY},
         model_low[3] = {INFINITY, INFINITY, INFINITY},
         model_high[3] = {-INFINITY, -INFINITY, -INFINITY};
  for (size_t i = 0; ok && i < out->visible.vertex_count; i++) {
    CoreObjectVec3 p = out->visible.vertices[i].position;
    double a[] = {p.x, p.y, p.z};
    for (size_t k = 0; k < 3; k++) {
      low[k] = fmin(low[k], a[k]);
      high[k] = fmax(high[k], a[k]);
    }
  }
  double diagonal = 0;
  for (size_t k = 0; k < 3; k++)
    diagonal += (high[k] - low[k]) * (high[k] - low[k]);
  diagonal = sqrt(diagonal);
  for (size_t i = 0; ok && i < count; i++)
    for (size_t v = 0; v < out->proxy_parts[i].vertex_count; v++) {
      BallCollisionVec3 p = out->proxy_parts[i].local_vertices[v],
                        delta = ball_collision_geometry_vec3_sub(
                            p, out->frame.source_center_m);
      double a[] = {p.x, p.y, p.z};
      out->proxy_radius_m =
          fmax(out->proxy_radius_m,
               sqrt(ball_collision_geometry_vec3_dot(delta, delta)));
      for (size_t k = 0; k < 3; k++) {
        model_low[k] = fmin(model_low[k], a[k]);
        model_high[k] = fmax(model_high[k], a[k]);
      }
    }
  out->proxy_minimum_extent_m = INFINITY;
  for (size_t k = 0; ok && k < 3; k++) {
    ok = isfinite(diagonal) && diagonal > 0 &&
         model_low[k] >= low[k] - .1 * diagonal &&
         model_high[k] <= high[k] + .1 * diagonal;
    out->proxy_minimum_extent_m =
        fmin(out->proxy_minimum_extent_m, model_high[k] - model_low[k]);
  }
  if (ok) {
    snprintf(out->metadata.id, 64, "%s", id);
    snprintf(out->metadata.source_id, 64, "%s_proxy_source", id);
    snprintf(out->metadata.mesh_id, 64, "%s", out->visible.contract.asset_id);
    strcpy(out->metadata.source_sha256, text(j, "model_sha256"));
    strcpy(out->metadata.mesh_sha256, text(j, "visual_sha256"));
    strcpy(out->metadata.collision_sha256, manifest_hash);
    out->metadata.shape = CORE_SCENE_RIGID_CONVEX_COMPOUND;
    out->metadata.child_count = (uint32_t)count;
    memcpy(out->metadata.source_center_m, &out->frame.source_center_m,
           3 * sizeof(double));
    memcpy(out->metadata.principal_to_source, out->frame.principal_to_source.m,
           9 * sizeof(double));
    memcpy(out->metadata.inertia_per_kg, &out->frame.unit_mass_moments_m2,
           3 * sizeof(double));
    out->approximate_collision = true;
    snprintf(out->proxy_profile, sizeof(out->proxy_profile), "%s", policy);
    strcpy(out->proxy_original_sha256, text(j, "original_input_sha256"));
  }
  cJSON_Delete(j);
  return ok || fail(error, n, reason);
}
cJSON *ball_rigid_scene_proxy_metadata(const BallRigidSceneAsset *a) {
  if (!a->approximate_collision)
    return NULL;
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "asset_id", a->metadata.id);
  cJSON_AddStringToObject(j, "fidelity", "approximate");
  cJSON_AddStringToObject(j, "profile", a->proxy_profile);
  if (a->proxy_mesh_cells) {
    cJSON_AddStringToObject(j, "overlap_certificate", "partition_support_slab_v1");
    cJSON_AddNumberToObject(j, "overlap_volume_upper_m3", a->proxy_overlap_upper_m3);
    cJSON_AddNumberToObject(j, "overlap_work", (double)a->proxy_overlap_work);
  }
  cJSON_AddStringToObject(j, "source_contract", a->proxy_mesh_cells ? "authored_convex_cells_v2" : "authored_convex_cells_v1");
  cJSON_AddStringToObject(j, "mass_basis", "disjoint_cell_volumes");
  cJSON_AddStringToObject(j, "original_input_sha256", a->proxy_original_sha256);
  cJSON_AddStringToObject(j, "collision_model_source_sha256",
                          a->metadata.source_sha256);
  cJSON_AddStringToObject(j, "visual_sha256", a->metadata.mesh_sha256);
  return j;
}
