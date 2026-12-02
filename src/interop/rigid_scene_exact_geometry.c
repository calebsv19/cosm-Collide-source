#include "interop/rigid_scene_exact_asset.h"
#include "physics/collision3d/collision_compound_principal_3d.h"
#include "physics/collision3d/collision_compound_source_mass_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/collision3d/collision_representation_fixture_3d.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

bool ball_rigid_exact_reference(const char *name, BallRigidExactReference *r) {
  memset(r, 0, sizeof(*r));
  if (!strcmp(name, "l_bracket_v1")) {
    const BallCollisionRepresentationFixture3D *f =
        ball_collision_representation_fixture_3d_get(
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET);
    r->name = "l_bracket_v1";
    r->source_sha256 = f->source_sha256;
    r->count = f->reference_child_count;
    for (size_t i = 0; i < r->count; ++i) {
      BallCollisionRepresentationPoint2D p[4];
      size_t n = 0;
      if (!ball_collision_representation_fixture_3d_reference_polygon(f, i, p,
                                                                      4, &n) ||
          n != 4)
        return false;
      for (int a = 0; a < 3; ++a) {
        r->boxes[i][a] = INFINITY;
        r->boxes[i][a + 3] = -INFINITY;
      }
      for (size_t j = 0; j < n; ++j) {
        r->boxes[i][0] = fmin(r->boxes[i][0], p[j].x);
        r->boxes[i][1] = fmin(r->boxes[i][1], p[j].y);
        r->boxes[i][3] = fmax(r->boxes[i][3], p[j].x);
        r->boxes[i][4] = fmax(r->boxes[i][4], p[j].y);
      }
      r->boxes[i][2] = -.5 * f->thickness_m;
      r->boxes[i][5] = .5 * f->thickness_m;
    }
    r->passage_axis = 2;
    r->passage_center[0] = r->passage_center[1] = .15;
    r->blocked_center[0] = -.7;
    return true;
  }
  if (!strcmp(name, "arch_v1")) {
    /* Exact boxes from the retained low-poly arch recipe, source Z-up.
     * The input digest binds this authored reference, not an inferred repair.
     */
    *r = (BallRigidExactReference){
        .name = "arch_v1",
        .source_sha256 =
            "307e0f6348943d95871674dab340c8511d579e407864a86acde1ad859f81868d",
        .count = 3,
        .boxes = {{-1, -.35, .6, 1, .35, 1},
                  {-1, -.35, -1, -.65, .35, .6},
                  {.65, -.35, -1, 1, .35, .6}},
        .passage_axis = 1,
        .passage_center = {0, 0, 0},
        .blocked_center = {-.825, 0, 0}};
    return true;
  }
  return false;
}
static bool finish(const char *id, BallCollisionRepresentationArtifact3D *a) {
  BallCollisionCompoundChild3D children[3] = {0};
  for (size_t i = 0; i < a->owned.part_count; ++i) {
    snprintf(children[i].child_id, 64, "region_%02zu", i);
    children[i].asset = &a->owned.parts[i];
    children[i].local_orientation.w = 1;
  }
  BallCollisionCompoundAsset3D source = {0};
  BallCollisionCompoundAsset3DFailure f;
  if (!ball_collision_compound_source_mass_3d_build(
          id, children, a->owned.part_count, &a->source_unit_mass, &source, &f))
    return false;
  bool ok = ball_collision_compound_asset_principalize_3d(
      &source, id, &a->owned.compound, &a->source_frame);
  ball_collision_compound_asset_3d_free(&source);
  if (!ok)
    return false;
  /* Hulls may fill a cavity; every representation keeps source-solid inertia.
   */
  a->owned.compound.mass_properties_from_source_solid = true;
  a->owned.compound.volumes_non_overlapping = false;
  a->owned.compound.total_volume_m3 = a->source_unit_mass.volume_m3;
  a->owned.compound.local_center_of_mass_m = (BallCollisionVec3){0};
  BallCollisionVec3 m = a->source_frame.unit_mass_moments_m2;
  a->owned.compound.unit_mass_inertia_center_m2 =
      (BallCollisionMat3D){.m = {{m.x, 0, 0}, {0, m.y, 0}, {0, 0, m.z}}};
  a->owned.principal_frame = a->source_frame;
  return ball_collision_compound_asset_3d_validate(&a->owned.compound);
}
bool ball_rigid_exact_geometry(const BallRigidExactReference *r,
                               const CoreMeshAssetRuntimeDocument *visible,
                               BallCollisionRepresentationArtifact3D *a,
                               BallCollisionRepresentationArtifact3D *h,
                               char *error, size_t size) {
  BallCollisionMeshSource3D mesh;
  BallCollisionMeshSource3DFailure mf;
  if (!ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(
          visible, &mesh, &mf)) {
    snprintf(error, size, "source_topology:%s",
             ball_collision_mesh_source_3d_failure_name(mf));
    return false;
  }
  if (!ball_collision_polyhedron_mass_3d_compute(&mesh, 1,
                                                 &a->source_unit_mass)) {
    snprintf(error, size, "source_solid_mass");
    return false;
  }
  h->source_unit_mass = a->source_unit_mass;
  a->owned.part_count = r->count;
  BallCollisionConvexHullBuild3DFailure f;
  for (size_t i = 0; i < r->count; ++i) {
    BallCollisionVec3 points[8];
    for (size_t v = 0; v < 8; ++v)
      points[v] = (BallCollisionVec3){r->boxes[i][(v & 1) ? 3 : 0],
                                      r->boxes[i][(v & 2) ? 4 : 1],
                                      r->boxes[i][(v & 4) ? 5 : 2]};
    char id[64];
    snprintf(id, 64, "%s_region_%02zu", r->name, i);
    if (!ball_collision_convex_hull_build_3d_from_points(
            id, points, 8, &a->owned.parts[i], &f)) {
      snprintf(error, size, "reference_hull");
      return false;
    }
  }
  h->owned.part_count = 1;
  if (!ball_collision_convex_hull_build_3d_from_mesh_source(
          &mesh, &h->owned.parts[0], &f) ||
      !finish(r->name, a) || !finish("single_hull_control", h)) {
    snprintf(error, size, "reference_principal_frame");
    return false;
  }
  return true;
}
static BallCollisionVec3
source_point(const BallCollisionRepresentationArtifact3D *a, size_t child,
             BallCollisionVec3 v) {
  const BallCollisionCompoundChild3D *c = &a->owned.compound.children[child];
  BallCollisionQuat3D q = c->local_orientation;
  BallCollisionVec3 u = {q.x, q.y, q.z};
  BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v),
                    uuv = ball_collision_geometry_vec3_cross(u, uv);
  v = ball_collision_geometry_vec3_add(
      v, ball_collision_geometry_vec3_add(
             ball_collision_geometry_vec3_scale(uv, 2 * q.w),
             ball_collision_geometry_vec3_scale(uuv, 2)));
  v = ball_collision_geometry_vec3_add(v, c->local_position_m);
  BallCollisionMat3D m = a->source_frame.principal_to_source;
  return ball_collision_geometry_vec3_add(
      a->source_frame.source_center_m,
      (BallCollisionVec3){m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z,
                          m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
                          m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z});
}
/* Clip a source-frame segment against each convex child's face halfspaces.
 * This is an offline inspection query, with no solver/contact advancement. */
static bool segment_hit(const BallCollisionRepresentationArtifact3D *a,
                        const double center[3], unsigned axis, double du,
                        double dv) {
  double p[3] = {center[0], center[1], center[2]};
  p[(axis + 1) % 3] += du;
  p[(axis + 2) % 3] += dv;
  p[axis] = -2;
  BallCollisionVec3 start = {p[0], p[1], p[2]}, d = {0};
  if (axis == 0)
    d.x = 4;
  if (axis == 1)
    d.y = 4;
  if (axis == 2)
    d.z = 4;
  for (size_t i = 0; i < a->owned.part_count; ++i) {
    const BallCollisionConvexAsset3D *part =
        a->owned.compound.children[i].asset;
    double lo = 0, hi = 1;
    for (size_t j = 0; j < part->face_count && lo <= hi; ++j) {
      const BallCollisionConvexAssetFace3D *f = &part->faces[j];
      BallCollisionVec3 x = source_point(
                            a, i, part->local_vertices[f->vertex_indices[0]]),
                        y = source_point(
                            a, i, part->local_vertices[f->vertex_indices[1]]),
                        z = source_point(
                            a, i, part->local_vertices[f->vertex_indices[2]]);
      BallCollisionVec3 n = ball_collision_geometry_vec3_cross(
          ball_collision_geometry_vec3_sub(y, x),
          ball_collision_geometry_vec3_sub(z, x));
      double b = ball_collision_geometry_vec3_dot(
          n, ball_collision_geometry_vec3_sub(start, x));
      double slope = ball_collision_geometry_vec3_dot(n, d);
      if (fabs(slope) < 1e-14) {
        if (b > 1e-12) {
          lo = 2;
          break;
        }
      } else if (slope > 0)
        hi = fmin(hi, -b / slope);
      else
        lo = fmax(lo, -b / slope);
    }
    if (lo <= hi)
      return true;
  }
  return false;
}
static cJSON *representation(const BallRigidExactReference *r,
                             const BallCollisionRepresentationArtifact3D *a) {
  cJSON *j = cJSON_CreateObject(),
        *children = cJSON_AddArrayToObject(j, "children");
  cJSON_AddNumberToObject(j, "child_count", a->owned.part_count);
  double volume = 0;
  for (size_t i = 0; i < a->owned.part_count; ++i) {
    const BallCollisionCompoundChild3D *c = &a->owned.compound.children[i];
    cJSON *ch = cJSON_CreateObject();
    cJSON_AddStringToObject(ch, "id", c->child_id);
    cJSON_AddItemToObject(ch, "local_position_m",
                          cJSON_CreateDoubleArray(&c->local_position_m.x, 3));
    cJSON_AddItemToObject(ch, "local_orientation_wxyz",
                          cJSON_CreateDoubleArray(&c->local_orientation.w, 4));
    cJSON_AddNumberToObject(ch, "vertices", c->asset->vertex_count);
    cJSON_AddNumberToObject(ch, "triangles", c->asset->face_count);
    cJSON_AddItemToArray(children, ch);
    volume += c->asset->volume_m3;
  }
  cJSON_AddNumberToObject(j, "aggregate_proxy_volume_m3", volume);
  cJSON_AddNumberToObject(j, "relative_volume_bias",
                          fabs(volume - a->source_unit_mass.volume_m3) /
                              a->source_unit_mass.volume_m3);
  size_t passage = 0, blocked = 0;
  const double offsets[5][2] = {
      {0, 0}, {-.05, -.05}, {-.05, .05}, {.05, -.05}, {.05, .05}};
  for (size_t i = 0; i < 5; ++i) {
    passage += segment_hit(a, r->passage_center, r->passage_axis, offsets[i][0],
                           offsets[i][1]);
    blocked += segment_hit(a, r->blocked_center, r->passage_axis, offsets[i][0],
                           offsets[i][1]);
  }
  cJSON_AddNumberToObject(j, "passage_segments_hit", passage);
  cJSON_AddNumberToObject(j, "blocked_segments_hit", blocked);
  return j;
}
cJSON *ball_rigid_exact_geometry_report(
    const BallRigidExactReference *r,
    const BallCollisionRepresentationArtifact3D *a,
    const BallCollisionRepresentationArtifact3D *h) {
  cJSON *j = cJSON_CreateObject();
  cJSON_AddStringToObject(j, "schema", "ball_rigid_exact_asset_inspection_v1");
  cJSON_AddStringToObject(j, "reference", r->name);
  cJSON_AddBoolToObject(j, "runtime_admitted", false);
  cJSON_AddStringToObject(j, "physical_model",
                          "uniform_source_solid_normalized_to_one_kg");
  cJSON_AddNumberToObject(j, "source_volume_m3", a->source_unit_mass.volume_m3);
  cJSON_AddItemToObject(
      j, "source_center_m",
      cJSON_CreateDoubleArray(&a->source_frame.source_center_m.x, 3));
  cJSON_AddItemToObject(
      j, "source_unit_mass_inertia_kgm2",
      cJSON_CreateDoubleArray(&a->source_unit_mass.inertia_center_kg_m2.m[0][0],
                              9));
  cJSON_AddItemToObject(
      j, "principal_to_source",
      cJSON_CreateDoubleArray(&a->source_frame.principal_to_source.m[0][0], 9));
  cJSON_AddItemToObject(
      j, "inertia_per_kg_m2",
      cJSON_CreateDoubleArray(&a->source_frame.unit_mass_moments_m2.x, 3));
  cJSON_AddItemToObject(j, "exact_reference", representation(r, a));
  cJSON_AddItemToObject(j, "single_hull_control", representation(r, h));
  cJSON *probe = cJSON_AddObjectToObject(j, "passage_probe");
  cJSON_AddStringToObject(probe, "method",
                          "five_parallel_segments_not_dynamic_collision_proof");
  cJSON_AddNumberToObject(probe, "axis", r->passage_axis);
  cJSON_AddNumberToObject(probe, "half_width_m", .05);
  cJSON_AddItemToObject(probe, "clear_center_m",
                        cJSON_CreateDoubleArray(r->passage_center, 3));
  cJSON_AddItemToObject(probe, "blocked_center_m",
                        cJSON_CreateDoubleArray(r->blocked_center, 3));
  cJSON_AddNumberToObject(probe, "start_axis_m", -2);
  cJSON_AddNumberToObject(probe, "end_axis_m", 2);
  cJSON_AddStringToObject(j, "quality_scope",
                          "source-pinned exact authored boxes; no approximate "
                          "decomposition or general surface-error certificate");
  return j;
}
bool ball_rigid_exact_obj(const char *path,
                          const BallCollisionRepresentationArtifact3D *a) {
  FILE *f = fopen(path, "wx");
  if (!f)
    return false;
  bool ok = true;
  size_t base = 1;
  for (size_t i = 0; ok && i < a->owned.part_count; ++i) {
    const BallCollisionCompoundChild3D *c = &a->owned.compound.children[i];
    const BallCollisionConvexAsset3D *p = c->asset;
    ok = fprintf(f, "g %s\n", c->child_id) > 0;
    for (size_t v = 0; ok && v < p->vertex_count; ++v) {
      BallCollisionVec3 x = source_point(a, i, p->local_vertices[v]);
      ok = fprintf(f, "v %.17g %.17g %.17g\n", x.x, x.y, x.z) > 0;
    }
    for (size_t t = 0; ok && t < p->face_count; ++t) {
      const size_t *v = p->faces[t].vertex_indices;
      ok = fprintf(f, "f %zu %zu %zu\n", base + v[0], base + v[1],
                   base + v[2]) > 0;
    }
    base += p->vertex_count;
  }
  return fclose(f) == 0 && ok;
}
