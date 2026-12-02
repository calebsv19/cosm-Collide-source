#define _DARWIN_C_SOURCE
#define _GNU_SOURCE
#include "interop/rigid_scene_exact_asset.h"
#include "core_scene_compile.h"
#include "physics/collision3d/collision_representation_manifest_3d.h"
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif

static const char *payloads[] = {"source.stl",      "visible.json",
                                 "collision.bcr3d", "hull_control.bcr3d",
                                 "proxy.obj",       "hull_control.obj"};
static bool fail(char *e, size_t n, const char *why) {
  snprintf(e, n, "%s", why);
  return false;
}
static const char *str(const cJSON *j, const char *key) {
  const cJSON *v = cJSON_GetObjectItemCaseSensitive(j, key);
  return cJSON_IsString(v) ? v->valuestring : "";
}
static bool token(const char *s) {
  size_t n = strlen(s);
  if (!n || n > 48)
    return false;
  for (size_t i = 0; i < n; ++i)
    if (!((s[i] >= 'a' && s[i] <= 'z') || (s[i] >= 'A' && s[i] <= 'Z') ||
          (s[i] >= '0' && s[i] <= '9') || s[i] == '_' || s[i] == '-'))
      return false;
  return true;
}
static void path(char p[2048], const char *root, const char *name) {
  snprintf(p, 2048, "%s/%s", root, name);
}
static char *read_file(const char *p, size_t *size) {
  int fd = open(p, O_RDONLY | O_NOFOLLOW);
  struct stat st;
  if (fd < 0)
    return NULL;
  if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < 1 ||
      st.st_size > BALL_RIGID_SCENE_ASSET_BYTES) {
    close(fd);
    return NULL;
  }
  char *b = malloc((size_t)st.st_size + 1);
  size_t done = 0;
  while (b && done < (size_t)st.st_size) {
    ssize_t n = read(fd, b + done, (size_t)st.st_size - done);
    if (n <= 0)
      break;
    done += (size_t)n;
  }
  char extra;
  bool ok = b && done == (size_t)st.st_size && read(fd, &extra, 1) == 0;
  close(fd);
  if (!ok) {
    free(b);
    return NULL;
  }
  b[done] = 0;
  *size = done;
  return b;
}
static bool write_file(const char *p, const char *b, size_t n) {
  int fd = open(p, O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0)
    return false;
  size_t done = 0;
  while (done < n) {
    ssize_t x = write(fd, b + done, n - done);
    if (x <= 0)
      break;
    done += (size_t)x;
  }
  bool ok = done == n && !fsync(fd);
  if (close(fd))
    ok = false;
  return ok;
}
static cJSON *parse(const char *b, size_t n) {
  const char *end = NULL;
  cJSON *j = cJSON_ParseWithLengthOpts(b, n + 1, &end, 1);
  return j;
}
static bool copy_file(const char *src, const char *dest) {
  size_t n = 0;
  char *b = read_file(src, &n);
  bool ok = b && write_file(dest, b, n);
  free(b);
  return ok;
}
static void clean(const char *root) {
  char p[2048];
  for (size_t i = 0; i < sizeof(payloads) / sizeof(*payloads); ++i) {
    path(p, root, payloads[i]);
    unlink(p);
  }
  path(p, root, "inspection.json");
  unlink(p);
  rmdir(root);
}
static void metadata(BallCollisionRepresentationArtifact3D *a,
                     const BallRigidExactReference *r, const char *role,
                     const char *source_id) {
  BallCollisionRepresentationArtifactMetadata3D *m = &a->metadata;
  strcpy(m->manifest_sha256, r->source_sha256);
  strcpy(m->source_sha256, r->source_sha256);
  snprintf(m->calibration_id, sizeof(m->calibration_id), "exact_%s", r->name);
  snprintf(m->source_asset_id, sizeof(m->source_asset_id), "%s", source_id);
  snprintf(m->role_id, sizeof(m->role_id), "%s", role);
  strcpy(m->status, "accepted");
  m->capabilities =
      BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY;
  m->compiler_source_hash =
      core_hash64_fnv1a(BALL_RIGID_SCENE_ENGINE_SHA256, 64);
  m->compiler_settings_hash =
      core_hash64_fnv1a("exact_reference_source_z_up_meters_v1",
                        strlen("exact_reference_source_z_up_meters_v1"));
  m->geometry_hash =
      ball_collision_representation_geometry_hash_3d(&a->owned.compound);
  m->body_hash = ball_collision_representation_body_hash_3d(
      &a->source_unit_mass, &a->source_frame);
  m->compiler_output_hash = m->geometry_hash;
}
static bool emit_artifact(const char *root, const char *name,
                          BallCollisionRepresentationArtifact3D *a) {
  char p[2048];
  path(p, root, name);
  if (!ball_collision_representation_artifact_3d_write(
          p, &a->metadata, &a->source_unit_mass, &a->source_frame,
          &a->owned.compound))
    return false;
  /* Exercise the existing multi-part reader before publication. */
  BallCollisionRepresentationArtifact3D readback;
  ball_collision_representation_artifact_3d_init(&readback);
  bool ok = ball_collision_representation_artifact_3d_read(p, &readback) &&
            readback.owned.part_count == a->owned.part_count &&
            readback.metadata.geometry_hash == a->metadata.geometry_hash &&
            readback.metadata.body_hash == a->metadata.body_hash;
  ball_collision_representation_artifact_3d_free(&readback);
  return ok;
}
/* Root is a private stage containing captured source bytes. Every other file
 * is created here; neither preparation nor verification follows old input
 * paths. */
static cJSON *derive(const char *root, const char *id,
                     const BallRigidExactReference *r, char *e, size_t n) {
  BallRigidSceneAsset *source = calloc(1, sizeof(*source));
  BallCollisionRepresentationArtifact3D *a = calloc(1, sizeof(*a)),
                                        *h = calloc(1, sizeof(*h));
  cJSON *report = NULL;
  char p[2048];
  if (!source || !a || !h) {
    fail(e, n, "allocation");
    goto done;
  }
  if (!ball_rigid_scene_asset_import_source(root, id, source, e, n))
    goto done;
  if (strcmp(source->metadata.source_sha256, r->source_sha256)) {
    fail(e, n,
         "reference_source_digest:use_the_named_retained_source_without_scale_"
         "or_repair");
    goto done;
  }
  if (!ball_rigid_exact_geometry(r, &source->visible, a, h, e, n))
    goto done;
  metadata(a, r, "authored_reference", source->metadata.source_id);
  metadata(h, r, "single_hull_control", source->metadata.source_id);
  path(p, root, "visible.json");
  if (core_mesh_asset_runtime_document_save_file(&source->visible, p).code !=
          CORE_OK ||
      !emit_artifact(root, "collision.bcr3d", a) ||
      !emit_artifact(root, "hull_control.bcr3d", h)) {
    fail(e, n, "artifact_write_or_readback");
    goto done;
  }
  path(p, root, "proxy.obj");
  if (!ball_rigid_exact_obj(p, a)) {
    fail(e, n, "overlay_write");
    goto done;
  }
  path(p, root, "hull_control.obj");
  if (!ball_rigid_exact_obj(p, h)) {
    fail(e, n, "overlay_write");
    goto done;
  }
  report = ball_rigid_exact_geometry_report(r, a, h);
  cJSON_AddStringToObject(report, "asset_id", id);
  cJSON_AddStringToObject(report, "source_asset_id",
                          source->metadata.source_id);
  cJSON_AddStringToObject(report, "mesh_asset_id", source->metadata.mesh_id);
  cJSON_AddStringToObject(report, "method", "exact_reference");
  cJSON_AddStringToObject(report, "units", "meter");
  cJSON_AddStringToObject(report, "basis", "right_handed_z_up");
  cJSON_AddNumberToObject(report, "scale", 1);
  cJSON_AddStringToObject(report, "engine_sha256",
                          BALL_RIGID_SCENE_ENGINE_SHA256);
  cJSON_AddStringToObject(report, "source_format", "stl");
  cJSON_AddStringToObject(report, "coordinate_policy", "unchanged_source_axes");
  cJSON_AddNumberToObject(report, "physical_reference_mass_kg", 1);
  double bounds[6] = {source->visible.contract.local_bounds.min.x,
                      source->visible.contract.local_bounds.min.y,
                      source->visible.contract.local_bounds.min.z,
                      source->visible.contract.local_bounds.max.x,
                      source->visible.contract.local_bounds.max.y,
                      source->visible.contract.local_bounds.max.z};
  cJSON_AddItemToObject(report, "source_bounds_m",
                        cJSON_CreateDoubleArray(bounds, 6));
  cJSON_AddNumberToObject(report, "source_vertices",
                          source->visible.vertex_count);
  cJSON_AddNumberToObject(report, "source_triangles",
                          source->visible.triangle_count);
  BallCollisionMeshSource3D mesh;
  BallCollisionMeshSource3DFailure mf;
  if (!ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(
          &source->visible, &mesh, &mf)) {
    cJSON_Delete(report);
    report = NULL;
    fail(e, n, "source_topology");
    goto done;
  }
  cJSON_AddNumberToObject(report, "source_components",
                          mesh.connected_component_count);
  cJSON_AddBoolToObject(report, "closed_manifold", mesh.closed_manifold);
  cJSON_AddBoolToObject(report, "consistently_wound", mesh.consistently_wound);
  cJSON *boxes = cJSON_AddArrayToObject(report, "authored_source_boxes_m");
  for (size_t i = 0; i < r->count; ++i)
    cJSON_AddItemToArray(boxes, cJSON_CreateDoubleArray(r->boxes[i], 6));
  cJSON *inventory = cJSON_AddObjectToObject(report, "files");
  for (size_t i = 0; i < sizeof(payloads) / sizeof(*payloads); ++i) {
    path(p, root, payloads[i]);
    size_t bytes = 0;
    char *raw = read_file(p, &bytes);
    char hash[65];
    if (!raw) {
      cJSON_Delete(report);
      report = NULL;
      fail(e, n, "payload_capture");
      goto done;
    }
    core_scene_compile_sha256(raw, bytes, hash);
    free(raw);
    cJSON *f = cJSON_AddObjectToObject(inventory, payloads[i]);
    cJSON_AddStringToObject(f, "sha256", hash);
    cJSON_AddNumberToObject(f, "bytes", bytes);
  }
  path(p, root, "inspection.json");
  char *json = cJSON_PrintUnformatted(report);
  bool ok = json && write_file(p, json, strlen(json));
  free(json);
  if (!ok) {
    cJSON_Delete(report);
    report = NULL;
    fail(e, n, "inspection_write");
  }
done:
  if (source) {
    ball_rigid_scene_asset_free(source);
    free(source);
  }
  if (a) {
    ball_collision_representation_artifact_3d_free(a);
    free(a);
  }
  if (h) {
    ball_collision_representation_artifact_3d_free(h);
    free(h);
  }
  return report;
}
bool ball_rigid_scene_exact_prepare(const char *request, const char *out,
                                    char *e, size_t n) {
  size_t count = 0;
  char *raw = read_file(request, &count);
  cJSON *j = raw ? parse(raw, count) : NULL;
  free(raw);
  if (!j)
    return fail(e, n, "exact_request_json");
  if (!cJSON_IsObject(j)) {
    cJSON_Delete(j);
    return fail(e, n, "exact_request_fields");
  }
  const char *keys[] = {"schema",   "method", "reference", "source_path",
                        "asset_id", "units",  "basis",     "scale"};
  bool valid = cJSON_IsObject(j);
  size_t fields = 0;
  for (const cJSON *v = j->child; v; v = v->next) {
    size_t k = 0;
    for (; k < 8; ++k)
      if (!strcmp(v->string, keys[k]))
        break;
    if (k == 8) {
      valid = false;
      break;
    }
    ++fields;
    for (const cJSON *prior = j->child; prior != v; prior = prior->next)
      if (!strcmp(prior->string, v->string))
        valid = false;
  }
  const cJSON *scale = cJSON_GetObjectItemCaseSensitive(j, "scale");
  if (!valid || fields != 8 ||
      strcmp(str(j, "schema"), "ball_rigid_exact_asset_request_v1")) {
    cJSON_Delete(j);
    return fail(e, n, "exact_request_fields");
  }
  if (strcmp(str(j, "method"), "exact_reference")) {
    cJSON_Delete(j);
    return fail(e, n,
                "exact_method:only_explicit_authored_reference_supported_no_"
                "decomposition_fallback");
  }
  if (strcmp(str(j, "units"), "meter") ||
      strcmp(str(j, "basis"), "right_handed_z_up") || !cJSON_IsNumber(scale) ||
      scale->valuedouble != 1) {
    cJSON_Delete(j);
    return fail(
        e, n,
        "exact_units_basis_scale:meter_right_handed_z_up_scale1_required");
  }
  BallRigidExactReference r;
  if (!ball_rigid_exact_reference(str(j, "reference"), &r)) {
    cJSON_Delete(j);
    return fail(e, n,
                "exact_reference:choose_l_bracket_v1_or_arch_v1_max3_children");
  }
  const char *id = str(j, "asset_id"), *src = str(j, "source_path");
  if (!token(id) || !src[0] || strlen(src) > 900 || strlen(request) > 900 ||
      strlen(out) > 900) {
    cJSON_Delete(j);
    return fail(e, n, "exact_id_or_path");
  }
  char input[2048];
  if (src[0] == '/')
    snprintf(input, sizeof(input), "%s", src);
  else {
    snprintf(input, sizeof(input), "%s", request);
    char *slash = strrchr(input, '/');
    if (slash)
      slash[1] = 0;
    else
      input[0] = 0;
    strcat(input, src);
  }
  struct stat st;
  if (!lstat(out, &st)) {
    cJSON_Delete(j);
    return fail(e, n, "occupied_exact_output");
  }
  char stage[1100];
  snprintf(stage, sizeof(stage), "%s.exact-XXXXXX", out);
  if (!mkdtemp(stage)) {
    cJSON_Delete(j);
    return fail(e, n, "exact_stage");
  }
  char p[2048];
  path(p, stage, "source.stl");
  bool ok = copy_file(input, p);
  if (!ok)
    fail(e, n, "exact_source_bytes_or_regular_file_budget");
  cJSON *report = ok ? derive(stage, id, &r, e, n) : NULL;
  ok = report != NULL;
  cJSON_Delete(report);
  if (ok) {
#ifdef __APPLE__
    ok = renamex_np(stage, out, RENAME_EXCL) == 0;
#elif defined(__linux__)
    ok = syscall(SYS_renameat2, AT_FDCWD, stage, AT_FDCWD, out, 1) == 0;
#else
    ok = false;
#endif
    if (!ok)
      fail(e, n, "exact_publication_refused");
  }
  if (!ok)
    clean(stage);
  cJSON_Delete(j);
  return ok;
}
cJSON *ball_rigid_scene_exact_inspect(const char *root, char *e, size_t n) {
  if (strlen(root) > 900) {
    fail(e, n, "exact_directory");
    return NULL;
  }
  struct stat st;
  if (lstat(root, &st) || !S_ISDIR(st.st_mode)) {
    fail(e, n, "exact_directory");
    return NULL;
  }
  char p[2048];
  path(p, root, "inspection.json");
  size_t bytes = 0;
  char *raw = read_file(p, &bytes);
  cJSON *j = raw ? parse(raw, bytes) : NULL;
  BallRigidExactReference r;
  if (!j || !token(str(j, "asset_id")) ||
      !ball_rigid_exact_reference(str(j, "reference"), &r)) {
    free(raw);
    cJSON_Delete(j);
    fail(e, n, "exact_inspection_record");
    return NULL;
  }
  const char *temporary = getenv("TMPDIR");
  if (!temporary || !*temporary) temporary = "/private/tmp";
  char stage[2048];
  if (snprintf(stage, sizeof(stage), "%s/ball-exact-verify-XXXXXX", temporary) >= (int)sizeof(stage)) {
    free(raw); cJSON_Delete(j); fail(e, n, "exact_verify_stage_path"); return NULL;
  }
  if (!mkdtemp(stage)) {
    free(raw);
    cJSON_Delete(j);
    fail(e, n, "exact_verify_stage");
    return NULL;
  }
  /* Capture every listed file before reconstructing; symlink payloads refuse.
   */
  char *captured[6] = {0};
  size_t sizes[6] = {0};
  bool ok = true;
  for (size_t i = 0; i < 6; ++i) {
    path(p, root, payloads[i]);
    captured[i] = read_file(p, &sizes[i]);
    if (!captured[i])
      ok = false;
  }
  path(p, stage, "source.stl");
  ok = ok && write_file(p, captured[0], sizes[0]);
  cJSON *expected = ok ? derive(stage, str(j, "asset_id"), &r, e, n) : NULL;
  ok = expected != NULL;
  for (size_t i = 0; ok && i < 6; ++i) {
    path(p, stage, payloads[i]);
    size_t z = 0;
    char *b = read_file(p, &z);
    ok = b && z == sizes[i] && !memcmp(b, captured[i], z);
    free(b);
  }
  path(p, stage, "inspection.json");
  size_t z = 0;
  char *b = read_file(p, &z);
  ok = ok && b && z == bytes && !memcmp(b, raw, z);
  free(b);
  clean(stage);
  for (size_t i = 0; i < 6; ++i)
    free(captured[i]);
  free(raw);
  cJSON_Delete(j);
  if (!ok) {
    cJSON_Delete(expected);
    fail(e, n, "exact_source_visible_proxy_report_mismatch");
    return NULL;
  }
  return expected;
}

/* Accept only this source-pinned corpus through the ordinary three-file bundle.
 * Recreate the prepared bytes; inspection presentation files are not required by
 * immutable results. All source, visible and collision bytes are captured first. */
bool ball_rigid_scene_exact_load(const char *root, const char *id,
    BallRigidSceneAsset *out, char *e, size_t n) {
  char *captured[3]={0};size_t sizes[3]={0};char p[2048];bool ok=true;
  for(size_t i=0;i<3;++i){path(p,root,payloads[i]);captured[i]=read_file(p,&sizes[i]);if(!captured[i])ok=false;}
  char hash[65]={0};BallRigidExactReference r={0};
  if(ok)core_scene_compile_sha256(captured[0],sizes[0],hash);
  const char *names[]={"l_bracket_v1","arch_v1"};bool found=false;
  for(size_t i=0;ok&&i<2;++i){ball_rigid_exact_reference(names[i],&r);if(!strcmp(hash,r.source_sha256)){found=true;break;}}
  ok=ok&&found;
  const char *temporary=getenv("TMPDIR");if(!temporary||!*temporary)temporary="/private/tmp";
  char stage[2048];bool staged=false;
  if(snprintf(stage,sizeof(stage),"%s/ball-exact-load-XXXXXX",temporary)>=(int)sizeof(stage))ok=false;
  if(ok){staged=mkdtemp(stage)!=NULL;ok=staged;}
  cJSON *report=NULL;
  if(ok){path(p,stage,"source.stl");ok=write_file(p,captured[0],sizes[0]);}
  if(ok){report=derive(stage,id,&r,e,n);ok=report!=NULL;}
  for(size_t i=0;ok&&i<3;++i){path(p,stage,payloads[i]);size_t count=0;char *raw=read_file(p,&count);ok=raw&&count==sizes[i]&&!memcmp(raw,captured[i],count);free(raw);}
  if(ok)ok=ball_rigid_scene_asset_import_source(stage,id,out,e,n);
  if(ok){out->exact=calloc(1,sizeof(*out->exact));path(p,stage,"collision.bcr3d");ok=out->exact&&ball_collision_representation_artifact_3d_read(p,out->exact);}
  if(ok){
    out->compound=out->exact->owned.compound;
    memset(&out->exact->owned.compound,0,sizeof(out->exact->owned.compound));
    out->frame=out->exact->source_frame;
    out->metadata.shape=CORE_SCENE_RIGID_CONVEX_COMPOUND;
    out->metadata.child_count=(uint32_t)out->compound.child_count;
    memcpy(out->metadata.source_center_m,&out->frame.source_center_m,3*sizeof(double));
    memcpy(out->metadata.principal_to_source,out->frame.principal_to_source.m,9*sizeof(double));
    memcpy(out->metadata.inertia_per_kg,&out->frame.unit_mass_moments_m2,3*sizeof(double));
    core_scene_compile_sha256(captured[1],sizes[1],out->metadata.mesh_sha256);
    core_scene_compile_sha256(captured[2],sizes[2],out->metadata.collision_sha256);
  }
  cJSON_Delete(report);if(staged)clean(stage);for(size_t i=0;i<3;++i)free(captured[i]);
  return ok||fail(e,n,"exact_runtime_source_visible_collision_mismatch");
}
