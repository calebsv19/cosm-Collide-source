/* Private source-partition boundary refinement. Included only by its owning C
 * module. Samples guide construction; the complete external surface/solid
 * oracle and all original acceptance gates remain required. Never merge the
 * whole asset to one hull. A merged source-cell union is not recut as a
 * rectangular cell. */
#include "physics/collision3d/collision_source_geometry_oracle_3d.h"
static bool boundary_quality(Context *c, Cell *cell,
                             BallSourceGeometryOracle3D *oracle) {
  if (cell->sampled)
    return true;
  cell->band = calloc(c->source->triangle_count, 1);
  if (!cell->band) {
    c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
    return false;
  }
  BallCollisionVec3 span =
      subtract(c->source->local_bounds.max_m, c->source->local_bounds.min_m);
  double band = c->config->provenance_relative_tolerance *
                fmax(1., sqrt(dot(span, span)));
  for (size_t i = 0; i < c->source->triangle_count; i++) {
    CoreMeshAssetRuntimeTriangle t = c->source->triangles[i];
    BallCollisionVec3 v[3] = {vertex(c, t.a), vertex(c, t.b), vertex(c, t.c)};
    qsort(v, 3, sizeof(*v), point_order);
    BallCollisionVec3 p = {(v[0].x + (v[1].x + v[2].x)) * (1. / 3),
                           (v[0].y + (v[1].y + v[2].y)) * (1. / 3),
                           (v[0].z + (v[1].z + v[2].z)) * (1. / 3)};
    if (!spend(c, cell->part.face_count))
      return false;
    cell->band[i] = plane_error(&cell->part, p) <= band;
  }
  cell->intrusion = 0;
  for (size_t i = 0; i < cell->part.face_count; i++) {
    const size_t *v = cell->part.faces[i].vertex_indices;
    for (size_t s = 0; s < 4; s++) {
      BallCollisionVec3 p = {0};
      if (!s)
        for (size_t k = 0; k < 3; k++) {
          BallCollisionVec3 q = cell->part.local_vertices[v[k]];
          p.x += q.x / 3;
          p.y += q.y / 3;
          p.z += q.z / 3;
        }
      else {
        BallCollisionVec3 a = cell->part.local_vertices[v[s - 1]],
                          b = cell->part.local_vertices[v[s % 3]];
        p = (BallCollisionVec3){(a.x + b.x) / 2, (a.y + b.y) / 2,
                                (a.z + b.z) / 2};
      }
      BallSourceGeometryBudget3D budget = {
          .remaining = c->config->maximum_work - c->stats.work};
      BallSourceGeometryPoint3D q;
      bool ok = ball_source_geometry_oracle_3d_point(oracle, p, &budget, &q);
      if (!spend(c, budget.used))
        return false;
      if (!ok) {
        c->stats.boundary_query_refusals++;
        if (budget.failure == 1)
          c->failure = BALL_SOURCE_PARTITION_3D_WORK;
        return false;
      }
      if (q.signed_distance_m > cell->intrusion) {
        cell->intrusion = q.signed_distance_m;
        cell->witness = p;
        cell->nearest = q.closest_point_m;
      }
    }
  }
  cell->sampled = true;
  return true;
}
static size_t boundary_counts(Context *c, Cell **cells, size_t count,
                              unsigned char *out) {
  if (!spend(c, (count + 1) * c->source->triangle_count))
    return SIZE_MAX;
  memset(out, 0, c->source->triangle_count);
  for (size_t i = 0; i < count; i++)
    for (size_t k = 0; k < c->source->triangle_count; k++)
      out[k] += cells[i]->band[k];
  size_t ambiguous = 0;
  for (size_t k = 0; k < c->source->triangle_count; k++)
    ambiguous += out[k] > 1;
  return ambiguous;
}
static size_t boundary_changed_count(Context *c,
                                     const unsigned char *boundary_counts,
                                     Cell *a, Cell *b, Cell *x, Cell *y) {
  if (!spend(c, c->source->triangle_count))
    return SIZE_MAX;
  size_t ambiguous = 0;
  for (size_t k = 0; k < c->source->triangle_count; k++) {
    int n = boundary_counts[k] - a->band[k] - (b ? b->band[k] : 0) +
            (x ? x->band[k] : 0) + (y ? y->band[k] : 0);
    if (n == 0)
      return SIZE_MAX;
    ambiguous += n > 1;
  }
  return ambiguous;
}
static Cell *boundary_merge_cells(Context *c, Cell *a, Cell *b) {
  Cell *cell = calloc(1, sizeof(*cell));
  if (!cell) {
    c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
    return NULL;
  }
  size_t n = a->part.vertex_count + b->part.vertex_count;
  BallCollisionVec3 *cloud = calloc(n, sizeof(*cloud));
  cell->covered = calloc(c->source->triangle_count, 1);
  if (!cloud || !cell->covered) {
    c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
    free(cloud);
    cell_free(cell);
    return NULL;
  }
  memcpy(cloud, a->part.local_vertices, a->part.vertex_count * sizeof(*cloud));
  memcpy(cloud + a->part.vertex_count, b->part.local_vertices,
         b->part.vertex_count * sizeof(*cloud));
  if (c->stats.hull_calls == MAX_HULL_CALLS) {
    c->failure = BALL_SOURCE_PARTITION_3D_WORK;
    goto fail;
  }
  if (!spend(c, n * c->config->maximum_vertices_per_part))
    goto fail;
  c->stats.hull_calls++;
  if (!c->hull(c->source->asset_id, cloud, n,
               c->config->maximum_vertices_per_part, &cell->part, c->user) ||
      !ball_collision_convex_asset_3d_validate(&cell->part) ||
      cell->part.vertex_count > c->config->maximum_vertices_per_part)
    goto fail;
  double error;
  if (!patch_error(c, &cell->part, cloud, n, &error))
    goto fail;
  cell->patch_error = fmax(a->patch_error, b->patch_error) + error;
  if (cell->patch_error > c->config->maximum_patch_distance_m)
    goto fail;
  for (size_t k = 0; k < c->source->triangle_count; k++)
    cell->covered[k] = a->covered[k] || b->covered[k];
  cell->region_count = a->region_count + b->region_count;
  if (cell->region_count > 128)
    goto fail;
  memcpy(cell->regions, a->regions, a->region_count * sizeof(*cell->regions));
  memcpy(cell->regions + a->region_count, b->regions,
         b->region_count * sizeof(*cell->regions));
  cell->merged = true;
  free(cloud);
  return cell;
fail:
  free(cloud);
  cell_free(cell);
  return NULL;
}
static bool boundary_merge_pass(Context *c, Cell **cells, size_t *count,
                                double source_volume,
                                BallSourceGeometryOracle3D *oracle) {
  unsigned char *membership = calloc(c->source->triangle_count, 1);
  if (!membership) {
    c->failure = BALL_SOURCE_PARTITION_3D_ALLOCATION;
    return false;
  }
  for (size_t iteration = 0; iteration < 32 && *count > 2; iteration++) {
    if (c->config->maximum_work - c->stats.work < 30000000)
      break;
    size_t ambiguous = boundary_counts(c, cells, *count, membership);
    if (c->failure) {
      free(membership);
      return false;
    }
    double volume = 0;
    for (size_t i = 0; i < *count; i++)
      volume += cells[i]->part.volume_m3;
    size_t pa[12] = {0}, pb[12] = {0}, overlap[12] = {0};
    for (size_t a = 0; a < *count; a++)
      for (size_t b = a + 1; b < *count; b++) {
        if (!spend(c, c->source->triangle_count)) {
          free(membership);
          return false;
        }
        size_t common = 0;
        for (size_t k = 0; k < c->source->triangle_count; k++)
          common += cells[a]->band[k] && cells[b]->band[k];
        for (size_t k = 0; k < 12; k++)
          if (common > overlap[k]) {
            for (size_t q = 11; q > k; q--) {
              pa[q] = pa[q - 1];
              pb[q] = pb[q - 1];
              overlap[q] = overlap[q - 1];
            }
            pa[k] = a;
            pb[k] = b;
            overlap[k] = common;
            break;
          }
      }
    Cell *best = NULL;
    size_t ia = 0, ib = 0, best_ambiguity = ambiguous;
    for (size_t k = 0; k < 12 && overlap[k]; k++) {
      Cell *a = cells[pa[k]], *b = cells[pb[k]],
           *candidate = boundary_merge_cells(c, a, b);
      if (c->failure)
        goto fail;
      if (!candidate)
        continue;
      if (candidate->part.volume_m3 <
              c->config->minimum_child_source_volume_ratio * source_volume ||
          fabs(volume - a->part.volume_m3 - b->part.volume_m3 +
               candidate->part.volume_m3 - source_volume) /
                  source_volume >
              c->config->target_relative_volume_error) {
        cell_free(candidate);
        continue;
      }
      if (!boundary_quality(c, candidate, oracle)) {
        cell_free(candidate);
        if (c->failure)
          goto fail;
        continue;
      }
      if (candidate->intrusion >
          fmax(.0015, fmax(a->intrusion, b->intrusion)) + 1e-9) {
        cell_free(candidate);
        continue;
      }
      size_t next =
          boundary_changed_count(c, membership, a, b, candidate, NULL);
      if (c->failure) {
        cell_free(candidate);
        goto fail;
      }
      if (next < best_ambiguity) {
        cell_free(best);
        best = candidate;
        best_ambiguity = next;
        ia = pa[k];
        ib = pb[k];
      } else
        cell_free(candidate);
    }
    if (!best)
      break;
    cell_free(cells[ia]);
    cell_free(cells[ib]);
    cells[ia] = best;
    for (size_t k = ib + 1; k < *count; k++)
      cells[k - 1] = cells[k];
    (*count)--;
    c->stats.boundary_merge_count++;
    continue;
  fail:
    cell_free(best);
    free(membership);
    return false;
  }
  free(membership);
  return true;
}
static bool boundary_refine(Context *c, Cell **cells, size_t *count,
                            double source_volume, double minimum) {
  BallSourceGeometryOracle3D oracle = {0};
  if (!ball_source_geometry_oracle_3d_build(c->source, 1e-10, &oracle))
    return false;
  unsigned char *membership = calloc(c->source->triangle_count, 1);
  if (!membership) {
    ball_source_geometry_oracle_3d_free(&oracle);
    return false;
  }
  bool ok = false;
  c->stats.boundary_refinement_attempted = true;
  for (size_t i = 0; i < *count; i++) {
    cell_free(cells[i]->first);
    cell_free(cells[i]->second);
    cells[i]->first = cells[i]->second = NULL;
    if (!boundary_quality(c, cells[i], &oracle))
      goto done;
  }
  if (!boundary_merge_pass(c, cells, count, source_volume, &oracle))
    goto done;
  for (size_t iteration = 0;
       iteration < 64 && *count < c->config->maximum_parts; iteration++) {
    if (c->config->maximum_work - c->stats.work < 30000000)
      break;
    size_t best = SIZE_MAX;
    double worst = .0015, volume = 0;
    for (size_t i = 0; i < *count; i++) {
      volume += cells[i]->part.volume_m3;
      if (!cells[i]->merged && !cells[i]->blocked &&
          cells[i]->intrusion > worst) {
        worst = cells[i]->intrusion;
        best = i;
      }
    }
    if (best == SIZE_MAX)
      break;
    Cell *old = cells[best], *first = NULL, *second = NULL;
    size_t ambiguous = boundary_counts(c, cells, *count, membership);
    if (c->failure)
      goto done;
    double score = 0;
    for (size_t axis = 0; axis < 3; axis++) {
      double lo = coordinate(old->low, axis), hi = coordinate(old->high, axis),
             w = coordinate(old->witness, axis),
             near = coordinate(old->nearest, axis);
      double cuts[7] = {(lo + hi) / 2,
                        w,
                        near,
                        w - .002,
                        w + .002,
                        lo + (hi - lo) / 3,
                        lo + 2 * (hi - lo) / 3};
      for (size_t k = 0; k < 7; k++) {
        if (cuts[k] <= lo + 1e-9 || cuts[k] >= hi - 1e-9)
          continue;
        bool duplicate = false;
        for (size_t q = 0; q < k; q++)
          duplicate |= cuts[k] == cuts[q];
        if (duplicate)
          continue;
        BallCollisionVec3 ah = old->high, bl = old->low;
        set_coordinate(&ah, axis, cuts[k]);
        set_coordinate(&bl, axis, cuts[k]);
        Cell *a = build_cell(c, old->low, ah),
             *b = build_cell(c, bl, old->high);
        if (c->failure) {
          cell_free(a);
          cell_free(b);
          goto split_fail;
        }
        if (!a || !b || a->part.volume_m3 < minimum ||
            b->part.volume_m3 < minimum ||
            a->patch_error > c->config->maximum_patch_distance_m ||
            b->patch_error > c->config->maximum_patch_distance_m ||
            fabs(volume - old->part.volume_m3 + a->part.volume_m3 +
                 b->part.volume_m3 - source_volume) /
                    source_volume >
                c->config->target_relative_volume_error) {
          cell_free(a);
          cell_free(b);
          continue;
        }
        if (!boundary_quality(c, a, &oracle) ||
            !boundary_quality(c, b, &oracle)) {
          cell_free(a);
          cell_free(b);
          if (c->failure)
            goto split_fail;
          continue;
        }
        size_t next = boundary_changed_count(c, membership, old, NULL, a, b);
        double gain = old->intrusion - fmax(a->intrusion, b->intrusion) -
                      .004 * ((double)next - (double)ambiguous) /
                          c->source->triangle_count;
        if (c->failure) {
          cell_free(a);
          cell_free(b);
          goto split_fail;
        }
        if (next != SIZE_MAX && gain > score + 1e-9) {
          cell_free(first);
          cell_free(second);
          first = a;
          second = b;
          score = gain;
        } else {
          cell_free(a);
          cell_free(b);
        }
      }
    }
    if (!first) {
      old->blocked = true;
      continue;
    }
    c->stats.boundary_split_count++;
    cell_free(old);
    cells[best] = first;
    cells[(*count)++] = second;
    continue;
  split_fail:
    cell_free(first);
    cell_free(second);
    goto done;
  }
  if (!boundary_merge_pass(c, cells, count, source_volume, &oracle))
    goto done;
  {
    for (size_t i = 0; i < *count; i++)
      c->stats.maximum_sampled_intrusion_m =
          fmax(c->stats.maximum_sampled_intrusion_m, cells[i]->intrusion);
    c->stats.multiply_assigned_source_triangles =
        boundary_counts(c, cells, *count, membership);
    if (c->failure)
      goto done;
  }
  ok = true;
done:
  free(membership);
  ball_source_geometry_oracle_3d_free(&oracle);
  return ok;
}
