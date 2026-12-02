#include "physics/collision3d/collision_source_capacity_3d.h"
#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "core_mesh_compile.h"
#include "core_scene_compile.h"
#include "interop/rigid_scene_static_asset.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"
#include "physics/collision3d/collision_vhacd_sidecar_3d.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif
#include "physics/collision3d/collision_convex_hull_build_3d.h"
static bool fail(char *e, size_t n, const char *why) {
  if (e && n)
    snprintf(e, n, "%s", why);
  return false;
}
static const char *text(const cJSON *j, const char *k) {
  const cJSON *v = cJSON_GetObjectItemCaseSensitive(j, k);
  return cJSON_IsString(v) ? v->valuestring : "";
}
static bool token(const char *s) {
  size_t n = strlen(s);
  return n && n <= 48 &&
         strspn(s, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456"
                   "789_-") == n;
}
static bool digest(const char *s) {
  return strlen(s) == 64 && strspn(s, "0123456789abcdef") == 64;
}
static bool fields(const cJSON *j, const char **keys, size_t count) {
  if (!cJSON_IsObject(j))
    return false;
  size_t actual = 0;
  for (const cJSON *v = j->child; v; v = v->next) {
    size_t k = 0;
    while (k < count && strcmp(v->string, keys[k]))
      k++;
    if (k == count)
      return false;
    for (const cJSON *p = j->child; p != v; p = p->next)
      if (!strcmp(p->string, v->string))
        return false;
    actual++;
  }
  return actual == count;
}
static void path(char out[2048], const char *root, const char *name) {
  snprintf(out, 2048, "%s/%s", root, name);
}
static char *read_bytes(const char *p, size_t *n) {
  int fd = open(p, O_RDONLY | O_NOFOLLOW);
  struct stat st;
  if (fd < 0)
    return NULL;
  if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < 1 ||
      st.st_size > BALL_COLLISION_SOURCE_PROFILE_MAX_BYTES) {
    close(fd);
    return NULL;
  }
  char *b = malloc((size_t)st.st_size + 1);
  size_t done = 0;
  while (b && done < (size_t)st.st_size) {
    ssize_t got = read(fd, b + done, (size_t)st.st_size - done);
    if (got <= 0)
      break;
    done += (size_t)got;
  }
  char extra;
  bool ok = b && done == (size_t)st.st_size && read(fd, &extra, 1) == 0;
  close(fd);
  if (!ok) {
    free(b);
    return NULL;
  }
  b[done] = 0;
  *n = done;
  return b;
}
static bool write_new(const char *p, const char *b, size_t n) {
  int fd = open(p, O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0)
    return false;
  size_t done = 0;
  while (done < n) {
    ssize_t got = write(fd, b + done, n - done);
    if (got <= 0)
      break;
    done += (size_t)got;
  }
  bool ok = done == n && !fsync(fd);
  if (close(fd))
    ok = false;
  return ok;
}
static void clean(const char *root) {
  const char *names[] = {"source.stl", "authoring.json", "visible.json",
                         "static-surface.json"};
  char p[2048];
  for (size_t i = 0; i < 4; i++) {
    path(p, root, names[i]);
    unlink(p);
  }
  rmdir(root);
}
static bool copy_pin(const char *input, const char *output,
                     const char *expected) {
  size_t n = 0;
  char *raw = read_bytes(input, &n), hash[65] = {0};
  if (raw)
    core_scene_compile_sha256(raw, n, hash);
  bool ok = raw && !strcmp(hash, expected) && write_new(output, raw, n);
  free(raw);
  return ok;
}
static bool same_visible(const char *root,
                         const CoreMeshAssetRuntimeDocument *a) {
  char p[2048];
  path(p, root, "visible.json");
  CoreMeshAssetRuntimeDocument v;
  core_mesh_asset_runtime_document_init(&v);
  bool ok = core_mesh_asset_runtime_document_load_file(p, &v).code == CORE_OK &&
            v.vertex_count == a->vertex_count &&
            v.triangle_count == a->triangle_count &&
            !strcmp(v.contract.asset_id, a->contract.asset_id) &&
            !strcmp(v.contract.source_asset_id, a->contract.source_asset_id);
  ok =
      ok &&
      !memcmp(&v.contract.pivot, &a->contract.pivot,
              sizeof(v.contract.pivot)) &&
      !memcmp(&v.contract.local_bounds, &a->contract.local_bounds,
              sizeof(v.contract.local_bounds)) &&
      v.contract.topology_closed_volume == a->contract.topology_closed_volume &&
      v.contract.topology_manifold_expected ==
          a->contract.topology_manifold_expected;
  for (size_t i = 0; ok && i < v.vertex_count; i++)
    ok = !memcmp(&v.vertices[i].position, &a->vertices[i].position,
                 sizeof(CoreObjectVec3));
  for (size_t i = 0; ok && i < v.triangle_count; i++)
    ok = v.triangles[i].a == a->triangles[i].a &&
         v.triangles[i].b == a->triangles[i].b &&
         v.triangles[i].c == a->triangles[i].c;
  core_mesh_asset_runtime_document_free(&v);
  return ok;
}
static bool source_capacity(const char *root) {
  char p[2048];
  path(p, root, "source.stl");
  size_t n = 0;
  char *raw = read_bytes(p, &n);
  if (!raw)
    return false;
  uint32_t facets = 0;
  bool binary = false;
  if (n >= 84) {
    const unsigned char *u = (const unsigned char *)raw;
    facets = (uint32_t)u[80] | (uint32_t)u[81] << 8 | (uint32_t)u[82] << 16 |
             (uint32_t)u[83] << 24;
    binary = n == 84u + (uint64_t)facets * 50u;
  }
  if (!binary) {
    facets = 0;
    if (memchr(raw, 0, n)) {
      free(raw);
      return false;
    }
    for (size_t i = 0; i + 6 < n; i++)
      if (!memcmp(raw + i, "facet ", 6))
        facets++;
  }
  free(raw);
  return facets > 0 && facets <= BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES;
}
static bool publish(const char *stage, const char *dest) {
#ifdef __APPLE__
  return renamex_np(stage, dest, RENAME_EXCL) == 0;
#elif defined(__linux__)
  return syscall(SYS_renameat2, AT_FDCWD, stage, AT_FDCWD, dest, 1) == 0;
#else
  (void)stage;
  (void)dest;
  return false;
#endif
}
static bool derive(const char *root, const char *id, BallRigidSceneAsset *out,
                   char *e, size_t n) {
  if (!source_capacity(root))
    return fail(e, n, "static_source_framing_or_capacity");
  char p[2048];
  CoreMeshAssetAuthoringDocument author;
  core_mesh_asset_authoring_document_init(&author);
  path(p, root, "authoring.json");
  bool ok = core_mesh_asset_authoring_document_load_file(p, &author).code ==
                CORE_OK &&
            author.has_imported_mesh_source &&
            !strcmp(author.imported_mesh_source.source_uri, "source.stl") &&
            author.imported_mesh_source.source_format ==
                CORE_MESH_ASSET_IMPORTED_MESH_SOURCE_FORMAT_STL;
  if (ok) {
    snprintf(out->metadata.id, 64, "%s", id);
    snprintf(out->metadata.source_id, 64, "%s_source", id);
    snprintf(out->metadata.mesh_id, 64, "%s_mesh", id);
    core_mesh_asset_runtime_document_init(&out->visible);
    ok = core_mesh_compile_imported_mesh_to_runtime_document(
             &author, root, out->metadata.mesh_id, &out->visible)
             .code == CORE_OK;
  }
  core_mesh_asset_authoring_document_free(&author);
  if (!ok)
    return fail(e, n, "static_source_authoring_or_compile");
  snprintf(out->metadata.source_id, 64, "%s",
           out->visible.contract.source_asset_id);
  if (out->visible.vertex_count > BALL_COLLISION_SOURCE_PROFILE_MAX_VERTICES ||
      out->visible.triangle_count > BALL_COLLISION_SOURCE_PROFILE_MAX_TRIANGLES)
    return fail(e, n, "static_source_capacity");
  BallCollisionMeshSource3DFailure mf;
  if (!ball_collision_mesh_source_3d_from_runtime_document_for_static_surface(
          &out->visible, &out->static_source, &mf))
    return fail(e, n, ball_collision_mesh_source_3d_failure_name(mf));
  if (!ball_collision_static_mesh_3d_build(
          &out->static_source, (BallCollisionVec3){0},
          (BallCollisionQuat3D){1, 0, 0, 0}, false, &out->static_surface))
    return fail(e, n, "static_bvh_build");
  /* A carrier serves bounds and the static-body ABI only. Every collision query
   * dispatches to original source triangles. It never supplies solver support.
   */
  BallCollisionVec3 points[8];
  BallCollisionAabb3D bounds = out->static_source.local_bounds;
  double lo[] = {bounds.min_m.x, bounds.min_m.y, bounds.min_m.z},
         hi[] = {bounds.max_m.x, bounds.max_m.y, bounds.max_m.z};
  for (size_t i = 0; i < 8; i++)
    points[i] = (BallCollisionVec3){
        i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1], i & 4 ? hi[2] : lo[2]};
  BallCollisionConvexHullBuild3DFailure hf;
  if (!ball_collision_convex_hull_build_3d_from_points(id, points, 8,
                                                       &out->principal, &hf))
    return fail(e, n, "static_bound_carrier");
  BallCollisionCompoundChild3D child = {.asset = &out->principal,
                                        .local_orientation = {1, 0, 0, 0}};
  strcpy(child.child_id, "bounds_only");
  BallCollisionCompoundAsset3DFailure cf;
  if (!ball_collision_compound_asset_3d_build(id, &child, 1, true,
                                              &out->compound, &cf))
    return fail(e, n, "static_bound_compound");
  out->compound.local_center_of_mass_m = (BallCollisionVec3){0};
  out->frame = (BallCollisionPrincipalFrame3D){
      .principal_to_source = {.m = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}},
      .unit_mass_moments_m2 = {
          out->principal.unit_mass_inertia_center_m2.m[0][0],
          out->principal.unit_mass_inertia_center_m2.m[1][1],
          out->principal.unit_mass_inertia_center_m2.m[2][2]}};
  out->compound.unit_mass_inertia_center_m2 =
      (BallCollisionMat3D){.m = {{out->frame.unit_mass_moments_m2.x, 0, 0},
                                 {0, out->frame.unit_mass_moments_m2.y, 0},
                                 {0, 0, out->frame.unit_mass_moments_m2.z}}};
  out->metadata.shape = CORE_SCENE_RIGID_STATIC_TRIANGLES;
  out->metadata.child_count = 1;
  memcpy(out->metadata.principal_to_source, out->frame.principal_to_source.m,
         9 * sizeof(double));
  memcpy(out->metadata.inertia_per_kg, &out->frame.unit_mass_moments_m2,
         3 * sizeof(double));
  return true;
}
bool ball_rigid_scene_static_load(const char *root, const char *id,
                                  BallRigidSceneAsset *out, char *e, size_t n) {
  const char *keys[] = {"schema", "asset_id", "source_sha256",
                        "authoring_sha256", "visible_sha256"};
  char p[2048];
  size_t z = 0;
  path(p, root, "static-surface.json");
  char *raw = read_bytes(p, &z);
  char manifest_hash[65] = {0};
  if (raw)
    core_scene_compile_sha256(raw, z, manifest_hash);
  cJSON *j = raw ? cJSON_ParseWithLengthOpts(raw, z + 1, NULL, 1) : NULL;
  free(raw);
  bool ok = token(id) && fields(j, keys, 5) &&
            !strcmp(text(j, "schema"), "ball_static_surface_scene_v1") &&
            !strcmp(text(j, "asset_id"), id);
  for (size_t i = 2; ok && i < 5; i++)
    ok = digest(text(j, keys[i]));
  if (!ok) {
    cJSON_Delete(j);
    return fail(e, n, "static_manifest");
  }
  char stage[] = "/private/tmp/ball-static-scene-XXXXXX";
  if (!mkdtemp(stage)) {
    cJSON_Delete(j);
    return fail(e, n, "static_stage");
  }
  const char *names[] = {"source.stl", "authoring.json", "visible.json"};
  char dst[2048];
  for (size_t i = 0; ok && i < 3; i++) {
    path(p, root, names[i]);
    path(dst, stage, names[i]);
    ok = copy_pin(p, dst, text(j, keys[i + 2]));
  }
  if (!ok)
    fail(e, n, "static_input_digest_or_bytes");
  if (ok) {
    ok = derive(stage, id, out, e, n);
    if (ok && !same_visible(stage, &out->visible))
      ok = fail(e, n, "static_visible_mismatch");
  }
  if (ok) {
    strcpy(out->metadata.source_sha256, text(j, "source_sha256"));
    strcpy(out->metadata.mesh_sha256, text(j, "visible_sha256"));
    strcpy(out->metadata.collision_sha256, manifest_hash);
  }
  clean(stage);
  cJSON_Delete(j);
  return ok;
}
bool ball_rigid_scene_static_prepare(const char *request, const char *dest,
                                     char *e, size_t n) {
  const char *keys[] = {"schema",         "asset_id",      "source_path",
                        "authoring_path", "source_sha256", "authoring_sha256"};
  size_t z = 0;
  char *raw = read_bytes(request, &z);
  cJSON *j = raw ? cJSON_ParseWithLengthOpts(raw, z + 1, NULL, 1) : NULL;
  free(raw);
  bool ok = fields(j, keys, 6) &&
            !strcmp(text(j, "schema"), "ball_static_surface_request_v1") &&
            token(text(j, "asset_id")) && strlen(dest) < 900 &&
            strlen(request) < 900;
  for (size_t i = 4; ok && i < 6; i++)
    ok = digest(text(j, keys[i]));
  if (!ok) {
    cJSON_Delete(j);
    return fail(e, n, "static_request");
  }
  struct stat st;
  if (!lstat(dest, &st)) {
    cJSON_Delete(j);
    return fail(e, n, "occupied_asset_output");
  }
  char stage[1100];
  snprintf(stage, sizeof(stage), "%s.static-XXXXXX", dest);
  if (!mkdtemp(stage)) {
    cJSON_Delete(j);
    return fail(e, n, "static_stage");
  }
  const char *names[] = {"source.stl", "authoring.json"};
  char p[2048], input[2048], parent[1024];
  snprintf(parent, sizeof(parent), "%s", request);
  char *slash = strrchr(parent, '/');
  if (slash)
    *slash = 0;
  else
    strcpy(parent, ".");
  for (size_t i = 0; ok && i < 2; i++) {
    const char *src = text(j, keys[i + 2]);
    ok = *src && strlen(src) < 900;
    if (!ok)
      break;
    if (*src == '/')
      snprintf(input, sizeof(input), "%s", src);
    else
      snprintf(input, sizeof(input), "%s/%s", parent, src);
    path(p, stage, names[i]);
    ok = copy_pin(input, p, text(j, keys[i + 4]));
  }
  if (!ok)
    fail(e, n, "static_input_digest_or_bytes");
  BallRigidSceneAsset *a = calloc(1, sizeof(*a));
  if (ok)
    ok = a && derive(stage, text(j, "asset_id"), a, e, n);
  if (ok) {
    path(p, stage, "visible.json");
    ok = core_mesh_asset_runtime_document_save_file(&a->visible, p).code ==
         CORE_OK;
    char hash[65] = {0};
    raw = ok ? read_bytes(p, &z) : NULL;
    if (raw)
      core_scene_compile_sha256(raw, z, hash);
    free(raw);
    ok = ok && *hash;
    cJSON *manifest = cJSON_CreateObject();
    cJSON_AddStringToObject(manifest, "schema", "ball_static_surface_scene_v1");
    cJSON_AddStringToObject(manifest, "asset_id", text(j, "asset_id"));
    for (size_t i = 4; i < 6; i++)
      cJSON_AddStringToObject(manifest, keys[i], text(j, keys[i]));
    cJSON_AddStringToObject(manifest, "visible_sha256", hash);
    char *encoded = cJSON_PrintUnformatted(manifest);
    path(p, stage, "static-surface.json");
    ok = ok && encoded && write_new(p, encoded, strlen(encoded));
    free(encoded);
    cJSON_Delete(manifest);
  }
  if (ok && !publish(stage, dest))
    ok = fail(e, n, "static_publication_refused");
  if (!ok)
    clean(stage);
  if (a) {
    ball_rigid_scene_asset_free(a);
    free(a);
  }
  cJSON_Delete(j);
  return ok;
}
