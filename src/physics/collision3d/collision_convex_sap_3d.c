#include "physics/collision3d/collision_convex_sap_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct SapEntry3D {
  size_t source_index;
  uint64_t stable_id;
  bool is_static;
  BallCollisionAabb3D bounds;
} SapEntry3D;

static int entry_compare(const void *lhs_pointer, const void *rhs_pointer) {
  const SapEntry3D *lhs = lhs_pointer;
  const SapEntry3D *rhs = rhs_pointer;
  if (lhs->bounds.min_m.x != rhs->bounds.min_m.x)
    return lhs->bounds.min_m.x < rhs->bounds.min_m.x ? -1 : 1;
  if (lhs->bounds.max_m.x != rhs->bounds.max_m.x)
    return lhs->bounds.max_m.x < rhs->bounds.max_m.x ? -1 : 1;
  if (lhs->stable_id != rhs->stable_id)
    return lhs->stable_id < rhs->stable_id ? -1 : 1;
  return lhs->source_index < rhs->source_index
             ? -1
             : lhs->source_index > rhs->source_index;
}

static int pair_compare(const void *lhs_pointer, const void *rhs_pointer) {
  const BallCollisionConvexSapPair3D *lhs = lhs_pointer;
  const BallCollisionConvexSapPair3D *rhs = rhs_pointer;
  if (lhs->stable_id_a != rhs->stable_id_a)
    return lhs->stable_id_a < rhs->stable_id_a ? -1 : 1;
  if (lhs->stable_id_b != rhs->stable_id_b)
    return lhs->stable_id_b < rhs->stable_id_b ? -1 : 1;
  return 0;
}

static bool yz_overlap(BallCollisionAabb3D a, BallCollisionAabb3D b) {
  return a.min_m.y <= b.max_m.y && a.max_m.y >= b.min_m.y &&
         a.min_m.z <= b.max_m.z && a.max_m.z >= b.min_m.z;
}

bool ball_collision_convex_sap_3d_discover(
    const BallCollisionConvexSapProxy3D *proxies, size_t proxy_count,
    double padding, bool include_static_static,
    BallCollisionConvexSapPair3D *pairs, size_t pair_capacity,
    size_t *out_pair_count, BallCollisionConvexSapResult3D *out_result) {
  if (!out_pair_count || !out_result)
    return false;
  *out_pair_count = 0;
  BallCollisionConvexSapResult3D result = {
      .failure_kind = BALL_COLLISION_CONVEX_SAP_FAILURE_3D_INVALID_ARGUMENT,
      .proxy_count = proxy_count};
  if (!proxies || proxy_count < 2 || !pairs || pair_capacity == 0 ||
      !isfinite(padding) || padding < 0 ||
      proxy_count > SIZE_MAX / sizeof(SapEntry3D) ||
      proxy_count - 1u > SIZE_MAX / proxy_count ||
      pair_capacity > SIZE_MAX / sizeof(BallCollisionConvexSapPair3D)) {
    *out_result = result;
    return false;
  }
  result.possible_pairs = proxy_count * (proxy_count - 1u) / 2u;
  SapEntry3D *entries = malloc(proxy_count * sizeof(*entries));
  BallCollisionConvexSapPair3D *candidate_pairs =
      malloc(pair_capacity * sizeof(*candidate_pairs));
  if (!entries || !candidate_pairs) {
    free(entries);
    free(candidate_pairs);
    result.failure_kind = BALL_COLLISION_CONVEX_SAP_FAILURE_3D_ALLOCATION;
    *out_result = result;
    return false;
  }
  for (size_t i = 0; i < proxy_count; ++i) {
    if (proxies[i].stable_id == 0 ||
        !ball_gjk_shape_3d_validate(&proxies[i].shape) ||
        !ball_collision_convex_broadphase_3d_shape_aabb(
            &proxies[i].shape, padding, &entries[i].bounds)) {
      free(entries);
      free(candidate_pairs);
      result.failure_kind = BALL_COLLISION_CONVEX_SAP_FAILURE_3D_INVALID_PROXY;
      *out_result = result;
      return false;
    }
    for (size_t previous = 0; previous < i; ++previous)
      if (proxies[previous].stable_id == proxies[i].stable_id) {
        free(entries);
        free(candidate_pairs);
        result.failure_kind = BALL_COLLISION_CONVEX_SAP_FAILURE_3D_INVALID_PROXY;
        *out_result = result;
        return false;
      }
    entries[i].source_index = i;
    entries[i].stable_id = proxies[i].stable_id;
    entries[i].is_static = proxies[i].is_static;
  }
  qsort(entries, proxy_count, sizeof(*entries), entry_compare);
  size_t pair_count = 0;
  for (size_t i = 0; i < proxy_count; ++i) {
    size_t active = 0;
    for (size_t j = i + 1u; j < proxy_count; ++j) {
      if (entries[j].bounds.min_m.x > entries[i].bounds.max_m.x)
        break;
      ++active;
      ++result.x_interval_pairs;
      if (!include_static_static && entries[i].is_static &&
          entries[j].is_static) {
        ++result.static_static_skips;
        continue;
      }
      ++result.yz_aabb_tests;
      if (!yz_overlap(entries[i].bounds, entries[j].bounds)) {
        ++result.rejected_pairs;
        continue;
      }
      if (pair_count == pair_capacity) {
        free(entries);
        free(candidate_pairs);
        result.failure_kind =
            BALL_COLLISION_CONVEX_SAP_FAILURE_3D_PAIR_CAPACITY;
        result.capacity_exceeded = true;
        *out_result = result;
        return false;
      }
      const bool ordered = entries[i].stable_id < entries[j].stable_id;
      candidate_pairs[pair_count++] = (BallCollisionConvexSapPair3D){
          .stable_id_a = ordered ? entries[i].stable_id : entries[j].stable_id,
          .stable_id_b = ordered ? entries[j].stable_id : entries[i].stable_id,
          .source_index_a = ordered ? entries[i].source_index
                                    : entries[j].source_index,
          .source_index_b = ordered ? entries[j].source_index
                                    : entries[i].source_index};
    }
    if (active > result.active_peak)
      result.active_peak = active;
  }
  free(entries);
  qsort(candidate_pairs, pair_count, sizeof(*candidate_pairs), pair_compare);
  memcpy(pairs, candidate_pairs, pair_count * sizeof(*pairs));
  free(candidate_pairs);
  result.failure_kind = BALL_COLLISION_CONVEX_SAP_FAILURE_3D_NONE;
  result.candidate_pairs = pair_count;
  *out_pair_count = pair_count;
  *out_result = result;
  return true;
}

const char *ball_collision_convex_sap_3d_failure_name(
    BallCollisionConvexSapFailure3D failure) {
  static const char *names[] = {"none", "invalid_argument", "invalid_proxy",
                                "allocation", "pair_capacity"};
  return failure >= BALL_COLLISION_CONVEX_SAP_FAILURE_3D_NONE &&
                 failure <= BALL_COLLISION_CONVEX_SAP_FAILURE_3D_PAIR_CAPACITY
             ? names[failure]
             : "unknown";
}
