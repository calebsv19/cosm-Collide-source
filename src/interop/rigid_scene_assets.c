#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_assets.h"
#include "interop/rigid_scene_exact_asset.h"
#include "interop/rigid_scene_decomposition.h"
#include "interop/rigid_scene_sphere.h"
#include "interop/rigid_scene_accepted_asset.h"
#include "interop/rigid_scene_static_asset.h"
#include "interop/rigid_scene_uniform_asset.h"
#include "interop/rigid_scene_proxy_asset.h"
#include "core_mesh_compile.h"
#include "core_scene_compile.h"
#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/collision3d/collision_representation_manifest_3d.h"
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
static bool fail(char *out, size_t n, const char *why) {
  if (out && n)
    snprintf(out, n, "%s", why);
  return false;
}
static bool identifier(const char *id) {
  size_t n = id ? strlen(id) : 0;
  if (!n || n > 48)
    return false;
  for (size_t i = 0; i < n; ++i)
    if (!((id[i] >= 'a' && id[i] <= 'z') || (id[i] >= 'A' && id[i] <= 'Z') ||
          (id[i] >= '0' && id[i] <= '9') || id[i] == '_' || id[i] == '-'))
      return false;
  return true;
}
static unsigned char *bytes(const char *path, size_t *count) {
  int fd = open(path, O_RDONLY | O_NOFOLLOW);
  struct stat st;
  if (fd < 0)
    return NULL;
  if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < 1 ||
      st.st_size > BALL_RIGID_SCENE_ASSET_BYTES) {
    close(fd);
    return NULL;
  }
  unsigned char *data = malloc((size_t)st.st_size + 1);
  size_t done = 0;
  while (data && done < (size_t)st.st_size) {
    ssize_t n = read(fd, data + done, (size_t)st.st_size - done);
    if (n <= 0)
      break;
    done += (size_t)n;
  }
  unsigned char extra;
  bool ok = data && done == (size_t)st.st_size && read(fd, &extra, 1) == 0;
  close(fd);
  if (!ok) {
    free(data);
    return NULL;
  }
  data[done] = 0;
  *count = done;
  return data;
}
static bool write_new(const char *path, const void *data, size_t n) {
  int fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0)
    return false;
  size_t done = 0;
  while (done < n) {
    ssize_t got = write(fd, (const char *)data + done, n - done);
    if (got <= 0)
      break;
    done += (size_t)got;
  }
  bool ok = done == n && !fsync(fd);
  if (close(fd))
    ok = false;
  return ok;
}
static void path(char out[2048], const char *root, const char *name) {
  snprintf(out, 2048, "%s/%s", root, name);
}
static void clean_stage(const char *root) {
  const char *names[] = {"source.stl", "visible.json", "collision.bcr3d",
                         "expected.bcr3d"};
  char p[2048];
  for (unsigned i = 0; i < 4; ++i) {
    path(p, root, names[i]);
    unlink(p);
  }
  rmdir(root);
}
void ball_rigid_scene_asset_free(BallRigidSceneAsset *a) {
  if (!a)
    return;
  for (size_t i=0;i<a->source_region_count;i++)
    ball_collision_convex_asset_3d_free(&a->source_regions[i]);
  free(a->source_regions);
  for(size_t i=0;i<a->proxy_part_count;i++)ball_collision_convex_asset_3d_free(&a->proxy_parts[i]);
  free(a->proxy_parts);
  ball_collision_static_mesh_3d_free(&a->static_surface);
  ball_collision_compound_asset_3d_free(&a->compound);
  ball_collision_convex_asset_3d_free(&a->principal);
  if(a->accepted){ball_collision_vhacd_asset_3d_free(a->accepted);free(a->accepted);}
  if(a->exact) {ball_collision_representation_artifact_3d_free(a->exact);free(a->exact);}
  core_mesh_asset_runtime_document_free(&a->visible);
  memset(a, 0, sizeof(*a));
}
bool ball_rigid_scene_asset_import_source(const char *root, const char *id, BallRigidSceneAsset *a,
                   char *error, size_t size) {
  char source[2048];
  path(source, root, "source.stl");
  size_t n = 0;
  unsigned char *raw = bytes(source, &n);
  if (!raw)
    return fail(error, size, "source_bytes");
  /* Bound work before the imported-STL compiler allocates topology. */
  bool binary = false;
  uint32_t facets = 0;
  if (n >= 84) {
    facets = (uint32_t)raw[80] | (uint32_t)raw[81] << 8 |
             (uint32_t)raw[82] << 16 | (uint32_t)raw[83] << 24;
    binary = n == 84u + (uint64_t)facets * 50u;
  }
  if (!binary) {
    if (memchr(raw, 0, n)) {
      free(raw);
      return fail(error, size, "stl_framing");
    }
    facets = 0;
    for (size_t i = 0; i + 6 < n; ++i)
      if (!memcmp(raw + i, "facet ", 6))
        ++facets;
  }
  if (!facets || facets > 512) {
    free(raw);
    return fail(error, size, "stl_triangle_budget");
  }
  memset(a, 0, sizeof(*a));
  core_mesh_asset_runtime_document_init(&a->visible);
  snprintf(a->metadata.id, 64, "%s", id);
  snprintf(a->metadata.source_id, 64, "%s_source", id);
  snprintf(a->metadata.mesh_id, 64, "%s_mesh", id);
  core_scene_compile_sha256(raw, n, a->metadata.source_sha256);
  free(raw);
  CoreMeshAssetAuthoringDocument author;
  core_mesh_asset_authoring_document_init(&author);
  strcpy(author.contract.asset_id, a->metadata.source_id);
  author.contract.asset_type = CORE_MESH_ASSET_TYPE_SOLID_MESH;
  author.contract.source_mode = CORE_MESH_ASSET_SOURCE_MODE_IMPORTED_MESH;
  author.contract.topology_closed_volume_expected = true;
  author.contract.topology_manifold_expected = true;
  author.has_imported_mesh_source = true;
  core_mesh_asset_imported_mesh_source_init(&author.imported_mesh_source);
  strcpy(author.imported_mesh_source.import_id, "br2_stl");
  strcpy(author.imported_mesh_source.source_uri, "source.stl");
  author.imported_mesh_source.source_format =
      CORE_MESH_ASSET_IMPORTED_MESH_SOURCE_FORMAT_STL;
  author.imported_mesh_source.topology_closed_volume_observed = true;
  author.imported_mesh_source.topology_manifold_observed = true;
  CoreResult r = core_mesh_compile_imported_mesh_to_runtime_document(
      &author, root, a->metadata.mesh_id, &a->visible);
  core_mesh_asset_authoring_document_free(&author);
  if (r.code != CORE_OK)
    return fail(error, size, r.message);
  if (a->visible.vertex_count > 256 || a->visible.triangle_count > 512)
    return fail(error, size, "mesh_capacity");
  return true;
}
static bool derive(const char *root, const char *id, BallRigidSceneAsset *a,
                   char *error, size_t size) {
  if (!ball_rigid_scene_asset_import_source(root, id, a, error, size))
    return false;
  BallCollisionMeshSource3D mesh;
  BallCollisionMeshSource3DFailure mf;
  BallCollisionConvexAsset3D convex = {0};
  BallCollisionConvexAsset3DFailure cf;
  if (!ball_collision_mesh_source_3d_from_runtime_document(&a->visible, &mesh,
                                                           &mf) ||
      !ball_collision_convex_asset_3d_from_mesh_source(&mesh, &convex, &cf))
    return fail(error, size, "closed_convex_source_required");
  bool ok = ball_collision_convex_asset_principalize_3d(
      &convex, id, &a->principal, &a->frame);
  ball_collision_convex_asset_3d_free(&convex);
  if (!ok)
    return fail(error, size, "principal_frame");
  BallCollisionCompoundChild3D child = {0};
  strcpy(child.child_id, "source_convex");
  child.asset = &a->principal;
  child.local_orientation.w = 1;
  BallCollisionCompoundAsset3DFailure f;
  if (!ball_collision_compound_asset_3d_build(id, &child, 1, true, &a->compound,
                                              &f))
    return fail(error, size, "compound_build");
  a->metadata.shape = CORE_SCENE_RIGID_CONVEX_COMPOUND;
  a->metadata.child_count = 1;
  memcpy(a->metadata.source_center_m, &a->frame.source_center_m,
         3 * sizeof(double));
  memcpy(a->metadata.principal_to_source, a->frame.principal_to_source.m,
         9 * sizeof(double));
  memcpy(a->metadata.inertia_per_kg, &a->frame.unit_mass_moments_m2,
         3 * sizeof(double));
  return true;
}
static bool artifact(const char *root, const char *name,
                     BallRigidSceneAsset *a) {
  if(a->sphere_radius_m>0) {
    char record[1024],p[2048];path(p,root,name);
    return ball_rigid_scene_sphere_record(a,record,sizeof(record)) && write_new(p,record,strlen(record));
  }
  BallCollisionMeshSource3D mesh;
  BallCollisionMeshSource3DFailure f;
  BallCollisionPolyhedronMass3D mass;
  if (!ball_collision_mesh_source_3d_from_runtime_document(&a->visible, &mesh,
                                                           &f) ||
      !ball_collision_polyhedron_mass_3d_compute(&mesh, 1, &mass))
    return false;
  BallCollisionRepresentationArtifactMetadata3D meta = {0};
  strcpy(meta.manifest_sha256, a->metadata.source_sha256);
  strcpy(meta.calibration_id, "br2_convex_stl");
  strcpy(meta.source_asset_id, a->metadata.source_id);
  strcpy(meta.source_sha256, a->metadata.source_sha256);
  strcpy(meta.role_id, "authored_reference");
  strcpy(meta.status, "accepted");
  meta.capabilities =
      BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
      BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;
  meta.compiler_source_hash =
      core_hash64_fnv1a(BALL_RIGID_SCENE_ENGINE_SHA256, 64);
  meta.compiler_settings_hash = core_hash64_fnv1a(
      "meters_z_up_source_axes", strlen("meters_z_up_source_axes"));
  meta.geometry_hash =
      ball_collision_representation_geometry_hash_3d(&a->compound);
  meta.body_hash = ball_collision_representation_body_hash_3d(&mass, &a->frame);
  meta.compiler_output_hash = meta.geometry_hash;
  char p[2048];
  path(p, root, name);
  return ball_collision_representation_artifact_3d_write(
      p, &meta, &mass, &a->frame, &a->compound);
}
static bool prepare(const char *input, double sphere_radius, const char *id,
                                    const char *out, char *error, size_t size) {
  if (error && size) error[0] = 0;
  if (!identifier(id) || !out || strlen(out) > 900)
    return fail(error, size, "asset_id_or_path");
  struct stat st;
  if (!lstat(out, &st))
    return fail(error, size, "occupied_asset_output");
  char stage[1100];
  snprintf(stage, sizeof(stage), "%s.br2-XXXXXX", out);
  if (!mkdtemp(stage))
    return fail(error, size, "asset_stage");
  size_t n = 0;
  unsigned char *data = bytes(input, &n);
  char p[2048];
  path(p, stage, "source.stl");
  bool ok = data && write_new(p, data, n);
  free(data);
  BallRigidSceneAsset *a = calloc(1, sizeof(*a));
  if (ok && a)
    ok = derive(stage, id, a, error, size) &&
         (sphere_radius==0 || ball_rigid_scene_sphere_apply(a,sphere_radius));
  else
    ok = false;
  path(p, stage, "visible.json");
  if (ok)
    ok = core_mesh_asset_runtime_document_save_file(&a->visible, p).code ==
             CORE_OK &&
         artifact(stage, "collision.bcr3d", a);
  if (ok) {
#ifdef __APPLE__
    ok = renamex_np(stage, out, RENAME_EXCL) == 0;
#elif defined(__linux__)
    ok = syscall(SYS_renameat2, AT_FDCWD, stage, AT_FDCWD, out, 1) == 0;
#else
    ok = false;
#endif
  }
  if (!ok)
    clean_stage(stage);
  ball_rigid_scene_asset_free(a);
  free(a);
  return ok || (error && *error ? false : fail(error, size, "asset_preparation_or_publication"));
}
bool ball_rigid_scene_asset_prepare(const char *input,const char *id,const char *out,char *error,size_t size) {
  return prepare(input,0,id,out,error,size);
}
bool ball_rigid_scene_asset_prepare_sphere(const char *input,double radius,const char *id,const char *out,char *error,size_t size) {
  if(!isfinite(radius)||radius<=0)return fail(error,size,"sphere_radius");
  return prepare(input,radius,id,out,error,size);
}
bool ball_rigid_scene_asset_load_with_policy(const char *directory, const char *id,
                                 const char *proxy_policy,
                                 BallRigidSceneAsset *out, char *error,
                                 size_t size) {
  if (!out || !identifier(id) || !directory || strlen(directory) > 900)
    return fail(error, size, "asset_id_or_path");
  memset(out, 0, sizeof(*out));
  struct stat st;
  if (lstat(directory, &st) || !S_ISDIR(st.st_mode))
    return fail(error, size, "asset_directory");
  char accepted_manifest[2048];
  path(accepted_manifest,directory,"proxy-collision.json");
  if(!lstat(accepted_manifest,&st)){
    bool ok=proxy_policy&&ball_rigid_scene_proxy_load(directory,id,proxy_policy,out,error,size);
    if(!proxy_policy)fail(error,size,"proxy_requires_explicit_policy");
    if(!ok)ball_rigid_scene_asset_free(out);
    return ok;
  }
  if(proxy_policy)return fail(error,size,"proxy_policy_requires_proxy_asset");
  path(accepted_manifest,directory,"static-surface.json");
  if(!lstat(accepted_manifest,&st)){
    bool ok=ball_rigid_scene_static_load(directory,id,out,error,size);
    if(!ok)ball_rigid_scene_asset_free(out);
    return ok;
  }
  path(accepted_manifest,directory,"accepted-vhacd.json");
  if(!lstat(accepted_manifest,&st)) {
    bool ok=ball_rigid_scene_accepted_load(directory,id,out,error,size);
    if(!ok)ball_rigid_scene_asset_free(out);
    return ok;
  }
  const char *temporary = getenv("TMPDIR");
  if (!temporary || !*temporary) temporary = "/private/tmp";
  char stage[2048];
  if (snprintf(stage, sizeof(stage), "%s/ball-br2-asset-XXXXXX", temporary) >= (int)sizeof(stage))
    return fail(error, size, "private_asset_stage_path");
  if (!mkdtemp(stage))
    return fail(error, size, "private_asset_stage");
  const char *names[] = {"source.stl", "visible.json", "collision.bcr3d"};
  unsigned char *data[3] = {0};
  size_t counts[3] = {0};
  bool ok = true;
  char p[2048], dst[2048];
  for (unsigned i = 0; i < 3 && ok; ++i) {
    path(p, directory, names[i]);
    data[i] = bytes(p, &counts[i]);
    path(dst, stage, names[i]);
    ok = data[i] && write_new(dst, data[i], counts[i]);
  }
  if (ok && strstr((const char *)data[2], "\ncalibration uniform_") || (ok && strstr((const char *)data[2], "\ncalibration u2"))) {
    ok=ball_rigid_scene_uniform_load(stage,id,out,error,size);
    for(unsigned i=0;i<3;++i)free(data[i]);
    clean_stage(stage);
    if(!ok)ball_rigid_scene_asset_free(out);
    return ok;
  }
  if (ok && strstr((const char *)data[2], "\ncalibration native_decomposition_v1\n")) {
    ok = ball_rigid_scene_decomposition_load(stage, id, out, error, size);
    for (unsigned i=0;i<3;++i) free(data[i]);
    clean_stage(stage);
    if (!ok) ball_rigid_scene_asset_free(out);
    return ok;
  }
  if (ok && strstr((const char *)data[2], "\ncalibration exact_")) {
    ok=ball_rigid_scene_exact_load(stage,id,out,error,size);
    for(unsigned i=0;i<3;++i)free(data[i]);
    clean_stage(stage);
    if(!ok)ball_rigid_scene_asset_free(out);
    return ok;
  }
  if (ok)
    ok = derive(stage, id, out, error, size);
  if(ok && counts[2]>=strlen(BALL_RIGID_SPHERE_MAGIC) &&
      !memcmp(data[2],BALL_RIGID_SPHERE_MAGIC,strlen(BALL_RIGID_SPHERE_MAGIC))) {
    double radius=0;
    ok=sscanf((const char*)data[2],BALL_RIGID_SPHERE_MAGIC "radius_m %la",&radius)==1 &&
       ball_rigid_scene_sphere_apply(out,radius);
  }
  CoreMeshAssetRuntimeDocument visible;
  core_mesh_asset_runtime_document_init(&visible);
  path(p, stage, "visible.json");
  if (ok)
    ok =
        core_mesh_asset_runtime_document_load_file(p, &visible).code == CORE_OK;
  if (ok)
    ok = !strcmp(visible.contract.asset_id, out->metadata.mesh_id) &&
         !strcmp(visible.contract.source_asset_id, out->metadata.source_id) &&
         visible.vertex_count == out->visible.vertex_count &&
         visible.triangle_count == out->visible.triangle_count &&
         visible.contract.asset_type == out->visible.contract.asset_type &&
         visible.contract.topology_closed_volume ==
             out->visible.contract.topology_closed_volume &&
         visible.contract.topology_manifold_expected ==
             out->visible.contract.topology_manifold_expected &&
         !memcmp(&visible.contract.pivot, &out->visible.contract.pivot,
                 sizeof(CoreMeshAssetFrame3)) &&
         !memcmp(&visible.contract.local_bounds,
                 &out->visible.contract.local_bounds,
                 sizeof(CoreMeshAssetBounds3));
  for (size_t i = 0; ok && i < visible.vertex_count; ++i)
    ok = !memcmp(&visible.vertices[i].position,
                 &out->visible.vertices[i].position, sizeof(CoreObjectVec3));
  for (size_t i = 0; ok && i < visible.triangle_count; ++i)
    ok = visible.triangles[i].a == out->visible.triangles[i].a &&
         visible.triangles[i].b == out->visible.triangles[i].b &&
         visible.triangles[i].c == out->visible.triangles[i].c;
  if (ok)
    ok = artifact(stage, "expected.bcr3d", out);
  size_t expected_count = 0;
  path(p, stage, "expected.bcr3d");
  unsigned char *expected = ok ? bytes(p, &expected_count) : NULL;
  if (ok)
    ok = expected && expected_count == counts[2] &&
         !memcmp(expected, data[2], expected_count);
  if (ok) {
    core_scene_compile_sha256(data[1], counts[1], out->metadata.mesh_sha256);
    core_scene_compile_sha256(data[2], counts[2],
                              out->metadata.collision_sha256);
  }
  free(expected);
  core_mesh_asset_runtime_document_free(&visible);
  for (unsigned i = 0; i < 3; ++i)
    free(data[i]);
  clean_stage(stage);
  if (!ok) {
    ball_rigid_scene_asset_free(out);
    return fail(error, size, "asset_source_visible_collision_mismatch");
  }
  return true;
}
cJSON *ball_rigid_scene_asset_metadata(const BallRigidSceneAsset *a) {
  const CoreSceneRigidAsset *m = &a->metadata;
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "asset_id", m->id);
  cJSON_AddStringToObject(j, "source_asset_id", m->source_id);
  cJSON_AddStringToObject(j, "mesh_asset_id", m->mesh_id);
  cJSON_AddStringToObject(j, "source_sha256", m->source_sha256);
  cJSON_AddStringToObject(j, "mesh_sha256", m->mesh_sha256);
  cJSON_AddStringToObject(j, "collision_sha256", m->collision_sha256);
  cJSON_AddStringToObject(j, "shape", a->static_surface.source?"static_triangles":a->sphere_radius_m>0?"analytic_sphere":"convex_compound");
  cJSON_AddNumberToObject(j, "child_count", m->child_count);
  cJSON_AddItemToObject(j, "source_center_m",
                        cJSON_CreateDoubleArray(m->source_center_m, 3));
  cJSON_AddItemToObject(j, "principal_to_source",
                        cJSON_CreateDoubleArray(m->principal_to_source, 9));
  cJSON_AddItemToObject(j, "inertia_per_kg",
                        cJSON_CreateDoubleArray(m->inertia_per_kg, 3));
  return j;
}

bool ball_rigid_scene_asset_load(const char *directory,const char *id,BallRigidSceneAsset *out,char *error,size_t size){
 return ball_rigid_scene_asset_load_with_policy(directory,id,NULL,out,error,size);
}
