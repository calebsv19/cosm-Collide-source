#include "physics/collision3d/collision_gjk_distance_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"

#include <float.h>
#include <math.h>
#include <string.h>

enum { GJK_DISTANCE_SIMPLEX_CAPACITY = 4 };

typedef struct DistanceVertex3D {
    BallCollisionVec3 w;
    BallCollisionVec3 point_a;
    BallCollisionVec3 point_b;
} DistanceVertex3D;

typedef struct DistanceSimplex3D {
    DistanceVertex3D vertices[GJK_DISTANCE_SIMPLEX_CAPACITY];
    double weights[GJK_DISTANCE_SIMPLEX_CAPACITY];
    int count;
} DistanceSimplex3D;

typedef struct ClosestCandidate3D {
    int indices[GJK_DISTANCE_SIMPLEX_CAPACITY];
    double weights[GJK_DISTANCE_SIMPLEX_CAPACITY];
    int count;
    BallCollisionVec3 point;
    double squared_distance;
    bool valid;
    bool contains_origin;
} ClosestCandidate3D;

static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale(BallCollisionVec3 value, double amount) {
    return ball_collision_geometry_vec3_scale(value, amount);
}

static double squared_length(BallCollisionVec3 value) {
    return dot(value, value);
}

static double determinant3(BallCollisionVec3 a, BallCollisionVec3 b,
    BallCollisionVec3 c) {
    return dot(a, ball_collision_geometry_vec3_cross(b, c));
}

static bool config_valid(const BallGjkDistanceConfig3D* config) {
    return config != NULL && config->iteration_limit > 0 &&
        config->iteration_limit <= BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT &&
        isfinite(config->distance_tolerance_m) &&
        config->distance_tolerance_m > 0.0;
}

static bool support_vertex(const BallGjkShape3D* a,
    const BallGjkShape3D* b, BallCollisionVec3 direction,
    DistanceVertex3D* out_vertex) {
    if (out_vertex == NULL ||
        !ball_gjk_shape_support_3d(a, direction, &out_vertex->point_a) ||
        !ball_gjk_shape_support_3d(b, scale(direction, -1.0),
            &out_vertex->point_b) ||
        !ball_gjk_minkowski_support_3d(a, b, direction, &out_vertex->w))
        return false;
    return finite_vec3(out_vertex->point_a) &&
        finite_vec3(out_vertex->point_b) && finite_vec3(out_vertex->w);
}

static bool simplex_has_vertex(const DistanceSimplex3D* simplex,
    BallCollisionVec3 point, double tolerance_m) {
    if (simplex == NULL) return false;
    for (int index = 0; index < simplex->count; ++index) {
        if (squared_length(subtract(simplex->vertices[index].w, point)) <=
            tolerance_m * tolerance_m) return true;
    }
    return false;
}

static void consider_candidate(const DistanceSimplex3D* simplex,
    const int* indices, const double* weights, int count,
    ClosestCandidate3D* best) {
    BallCollisionVec3 point = {0};
    double sum = 0.0;
    if (simplex == NULL || indices == NULL || weights == NULL || best == NULL ||
        count <= 0 || count > GJK_DISTANCE_SIMPLEX_CAPACITY) return;
    for (int i = 0; i < count; ++i) {
        if (indices[i] < 0 || indices[i] >= simplex->count ||
            !isfinite(weights[i]) || weights[i] < -1.0e-12) return;
        point = add(point, scale(simplex->vertices[indices[i]].w, weights[i]));
        sum += weights[i];
    }
    if (!isfinite(sum) || fabs(sum - 1.0) > 1.0e-8 || !finite_vec3(point)) return;
    const double distance = squared_length(point);
    if (!isfinite(distance) || (best->valid &&
        distance >= best->squared_distance - 1.0e-20)) return;
    memset(best, 0, sizeof(*best));
    best->valid = true;
    best->count = count;
    best->point = point;
    best->squared_distance = distance;
    for (int i = 0; i < count; ++i) {
        best->indices[i] = indices[i];
        best->weights[i] = weights[i];
    }
}

static void consider_vertices_and_edges(const DistanceSimplex3D* simplex,
    ClosestCandidate3D* best) {
    for (int a = 0; a < simplex->count; ++a) {
        const int index[1] = {a};
        const double weight[1] = {1.0};
        consider_candidate(simplex, index, weight, 1, best);
        for (int b = a + 1; b < simplex->count; ++b) {
            const BallCollisionVec3 p = simplex->vertices[a].w;
            const BallCollisionVec3 q = simplex->vertices[b].w;
            const BallCollisionVec3 edge = subtract(q, p);
            const double denominator = squared_length(edge);
            if (!(denominator > 1.0e-24)) continue;
            double t = -dot(p, edge) / denominator;
            if (t < 0.0) t = 0.0;
            else if (t > 1.0) t = 1.0;
            const int indices[2] = {a, b};
            const double weights[2] = {1.0 - t, t};
            consider_candidate(simplex, indices, weights, 2, best);
        }
    }
}

static void consider_triangle(const DistanceSimplex3D* simplex,
    int a_index, int b_index, int c_index, ClosestCandidate3D* best) {
    const BallCollisionVec3 a = simplex->vertices[a_index].w;
    const BallCollisionVec3 ab = subtract(simplex->vertices[b_index].w, a);
    const BallCollisionVec3 ac = subtract(simplex->vertices[c_index].w, a);
    const BallCollisionVec3 toward_origin = scale(a, -1.0);
    const double d00 = dot(ab, ab);
    const double d01 = dot(ab, ac);
    const double d11 = dot(ac, ac);
    const double d20 = dot(toward_origin, ab);
    const double d21 = dot(toward_origin, ac);
    const double denominator = d00 * d11 - d01 * d01;
    if (!(fabs(denominator) > 1.0e-24) || !isfinite(denominator)) return;
    const double b_weight = (d11 * d20 - d01 * d21) / denominator;
    const double c_weight = (d00 * d21 - d01 * d20) / denominator;
    const double a_weight = 1.0 - b_weight - c_weight;
    if (a_weight < -1.0e-12 || b_weight < -1.0e-12 ||
        c_weight < -1.0e-12) return;
    const int indices[3] = {a_index, b_index, c_index};
    const double weights[3] = {a_weight, b_weight, c_weight};
    consider_candidate(simplex, indices, weights, 3, best);
}

static bool tetrahedron_contains_origin(const DistanceSimplex3D* simplex,
    ClosestCandidate3D* best) {
    if (simplex == NULL || simplex->count != 4 || best == NULL) return false;
    const BallCollisionVec3 a = simplex->vertices[0].w;
    const BallCollisionVec3 b = simplex->vertices[1].w;
    const BallCollisionVec3 c = simplex->vertices[2].w;
    const BallCollisionVec3 d = simplex->vertices[3].w;
    const BallCollisionVec3 ad = subtract(a, d);
    const BallCollisionVec3 bd = subtract(b, d);
    const BallCollisionVec3 cd = subtract(c, d);
    const BallCollisionVec3 rhs = scale(d, -1.0);
    const double denominator = determinant3(ad, bd, cd);
    if (!(fabs(denominator) > 1.0e-24) || !isfinite(denominator)) return false;
    const double wa = determinant3(rhs, bd, cd) / denominator;
    const double wb = determinant3(ad, rhs, cd) / denominator;
    const double wc = determinant3(ad, bd, rhs) / denominator;
    const double wd = 1.0 - wa - wb - wc;
    if (wa < -1.0e-10 || wb < -1.0e-10 || wc < -1.0e-10 ||
        wd < -1.0e-10) return false;
    memset(best, 0, sizeof(*best));
    best->valid = true;
    best->contains_origin = true;
    best->count = 4;
    best->indices[0] = 0; best->indices[1] = 1;
    best->indices[2] = 2; best->indices[3] = 3;
    best->weights[0] = wa; best->weights[1] = wb;
    best->weights[2] = wc; best->weights[3] = wd;
    best->squared_distance = 0.0;
    return true;
}

static bool simplex_reduce(DistanceSimplex3D* simplex,
    BallCollisionVec3* out_closest, bool* out_contains_origin) {
    ClosestCandidate3D best = {.squared_distance = DBL_MAX};
    if (simplex == NULL || out_closest == NULL || out_contains_origin == NULL ||
        simplex->count <= 0 || simplex->count > GJK_DISTANCE_SIMPLEX_CAPACITY)
        return false;
    if (tetrahedron_contains_origin(simplex, &best)) {
        *out_closest = (BallCollisionVec3){0};
        *out_contains_origin = true;
        for (int i = 0; i < 4; ++i) simplex->weights[i] = best.weights[i];
        return true;
    }
    consider_vertices_and_edges(simplex, &best);
    if (simplex->count >= 3) {
        consider_triangle(simplex, 0, 1, 2, &best);
        if (simplex->count == 4) {
            consider_triangle(simplex, 0, 1, 3, &best);
            consider_triangle(simplex, 0, 2, 3, &best);
            consider_triangle(simplex, 1, 2, 3, &best);
        }
    }
    if (!best.valid) return false;
    DistanceSimplex3D reduced = {0};
    for (int i = 0; i < best.count; ++i) {
        if (best.weights[i] <= 1.0e-12) continue;
        reduced.vertices[reduced.count] = simplex->vertices[best.indices[i]];
        reduced.weights[reduced.count] = best.weights[i];
        ++reduced.count;
    }
    if (reduced.count == 0) {
        reduced.vertices[0] = simplex->vertices[best.indices[0]];
        reduced.weights[0] = 1.0;
        reduced.count = 1;
    } else {
        double total = 0.0;
        for (int i = 0; i < reduced.count; ++i) total += reduced.weights[i];
        for (int i = 0; i < reduced.count; ++i) reduced.weights[i] /= total;
    }
    *simplex = reduced;
    *out_closest = best.point;
    *out_contains_origin = false;
    return finite_vec3(*out_closest);
}

static bool simplex_witnesses(const DistanceSimplex3D* simplex,
    BallCollisionVec3* out_a, BallCollisionVec3* out_b) {
    BallCollisionVec3 a = {0};
    BallCollisionVec3 b = {0};
    double total = 0.0;
    if (simplex == NULL || out_a == NULL || out_b == NULL || simplex->count <= 0)
        return false;
    for (int i = 0; i < simplex->count; ++i) {
        a = add(a, scale(simplex->vertices[i].point_a, simplex->weights[i]));
        b = add(b, scale(simplex->vertices[i].point_b, simplex->weights[i]));
        total += simplex->weights[i];
    }
    if (!isfinite(total) || fabs(total - 1.0) > 1.0e-8 ||
        !finite_vec3(a) || !finite_vec3(b)) return false;
    *out_a = a;
    *out_b = b;
    return true;
}

static bool finish_result(const DistanceSimplex3D* simplex,
    BallGjkDistanceKind3D kind, int iterations, double improvement,
    double tolerance_m, BallGjkDistanceResult3D* out_result) {
    BallGjkDistanceResult3D result = {0};
    result.kind = kind;
    result.iterations = iterations;
    result.simplex_count = simplex != NULL ? simplex->count : 0;
    result.support_improvement_m2 = fmax(0.0, improvement);
    if (kind == BALL_GJK_DISTANCE_3D_OVERLAP) {
        result.distance_m = 0.0;
    } else {
        if (!simplex_witnesses(simplex, &result.closest_point_a_m,
                &result.closest_point_b_m)) return false;
        const BallCollisionVec3 delta = subtract(result.closest_point_b_m,
            result.closest_point_a_m);
        result.distance_m = sqrt(fmax(0.0, squared_length(delta)));
        if (result.distance_m > tolerance_m) {
            result.normal_from_a_to_b = scale(delta, 1.0 / result.distance_m);
        }
    }
    *out_result = result;
    return ball_gjk_distance_result_3d_validate(out_result);
}

static bool analytic_sphere_distance(const BallGjkShape3D* a,
    const BallGjkShape3D* b, const BallGjkDistanceConfig3D* config,
    int iterations, BallGjkDistanceResult3D* out_result) {
    BallGjkDistanceResult3D result = {0};
    if (a->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        b->kind == BALL_GJK_SHAPE_3D_SPHERE) {
        const BallCollisionVec3 delta = subtract(b->position_m, a->position_m);
        const double center_distance = sqrt(fmax(0.0, squared_length(delta)));
        const double radius_sum = a->data.sphere_radius_m +
            b->data.sphere_radius_m;
        if (!(center_distance > 1.0e-15)) return false;
        const BallCollisionVec3 normal = scale(delta, 1.0 / center_distance);
        const double gap = center_distance - radius_sum;
        result.kind = gap > config->distance_tolerance_m
            ? BALL_GJK_DISTANCE_3D_SEPARATED
            : (gap >= -config->distance_tolerance_m
                ? BALL_GJK_DISTANCE_3D_TOUCHING
                : BALL_GJK_DISTANCE_3D_OVERLAP);
        result.iterations = iterations;
        result.simplex_count = 1;
        result.distance_m = gap > 0.0 ? gap : 0.0;
        result.normal_from_a_to_b = normal;
        result.closest_point_a_m = add(a->position_m,
            scale(normal, a->data.sphere_radius_m));
        result.closest_point_b_m = add(b->position_m,
            scale(normal, -b->data.sphere_radius_m));
        *out_result = result;
        return ball_gjk_distance_result_3d_validate(out_result);
    }
    const BallGjkShape3D* sphere = NULL;
    const BallGjkShape3D* polytope = NULL;
    bool sphere_is_a = false;
    if (a->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (b->kind == BALL_GJK_SHAPE_3D_BOX || b->kind == BALL_GJK_SHAPE_3D_HULL ||
            b->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = a; polytope = b; sphere_is_a = true;
    } else if (b->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (a->kind == BALL_GJK_SHAPE_3D_BOX || a->kind == BALL_GJK_SHAPE_3D_HULL ||
            a->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = b; polytope = a;
    } else return false;
    BallPolytopeClosestPointResult3D closest;
    if (!ball_polytope_closest_point_3d(polytope, sphere->position_m, &closest))
        return false;
    const double gap = closest.point_inside_polytope
        ? -sphere->data.sphere_radius_m
        : closest.distance_m - sphere->data.sphere_radius_m;
    result.kind = gap > config->distance_tolerance_m
        ? BALL_GJK_DISTANCE_3D_SEPARATED
        : (gap >= -config->distance_tolerance_m
            ? BALL_GJK_DISTANCE_3D_TOUCHING
            : BALL_GJK_DISTANCE_3D_OVERLAP);
    result.iterations = iterations;
    result.simplex_count = 1;
    result.distance_m = gap > 0.0 ? gap : 0.0;
    if (sphere_is_a) {
        result.normal_from_a_to_b = closest.direction_from_point_to_surface;
        result.closest_point_a_m = add(sphere->position_m,
            scale(result.normal_from_a_to_b, sphere->data.sphere_radius_m));
        result.closest_point_b_m = closest.closest_point_m;
    } else {
        result.normal_from_a_to_b = scale(
            closest.direction_from_point_to_surface, -1.0);
        result.closest_point_a_m = closest.closest_point_m;
        result.closest_point_b_m = add(sphere->position_m,
            scale(closest.direction_from_point_to_surface,
                sphere->data.sphere_radius_m));
    }
    *out_result = result;
    return ball_gjk_distance_result_3d_validate(out_result);
}

BallGjkDistanceConfig3D ball_gjk_distance_3d_default_config(void) {
    return (BallGjkDistanceConfig3D){
        BALL_GJK_DISTANCE_3D_DEFAULT_ITERATION_LIMIT, 1.0e-8
    };
}

const char* ball_gjk_distance_kind_3d_name(BallGjkDistanceKind3D kind) {
    switch (kind) {
        case BALL_GJK_DISTANCE_3D_SEPARATED: return "separated";
        case BALL_GJK_DISTANCE_3D_TOUCHING: return "touching";
        case BALL_GJK_DISTANCE_3D_OVERLAP: return "overlap";
        case BALL_GJK_DISTANCE_3D_ITERATION_LIMIT: return "iteration_limit";
        case BALL_GJK_DISTANCE_3D_INVALID:
        default: return "invalid";
    }
}

bool ball_gjk_distance_result_3d_validate(
    const BallGjkDistanceResult3D* result) {
    if (result == NULL || result->kind < BALL_GJK_DISTANCE_3D_SEPARATED ||
        result->kind > BALL_GJK_DISTANCE_3D_ITERATION_LIMIT ||
        result->iterations <= 0 ||
        result->iterations > BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT ||
        result->simplex_count <= 0 ||
        result->simplex_count > GJK_DISTANCE_SIMPLEX_CAPACITY ||
        !isfinite(result->distance_m) || result->distance_m < 0.0 ||
        !finite_vec3(result->normal_from_a_to_b) ||
        !finite_vec3(result->closest_point_a_m) ||
        !finite_vec3(result->closest_point_b_m) ||
        !isfinite(result->support_improvement_m2) ||
        result->support_improvement_m2 < 0.0) return false;
    if (result->kind == BALL_GJK_DISTANCE_3D_OVERLAP)
        return result->distance_m == 0.0;
    if (result->distance_m > 1.0e-8) {
        const double normal_length = sqrt(squared_length(result->normal_from_a_to_b));
        if (fabs(normal_length - 1.0) > 1.0e-6) return false;
    }
    return true;
}

bool ball_gjk_distance_3d(const BallGjkShape3D* a,
    const BallGjkShape3D* b, const BallGjkDistanceConfig3D* config,
    BallGjkDistanceResult3D* out_result) {
    DistanceSimplex3D simplex = {0};
    BallCollisionVec3 closest;
    bool contains_origin = false;
    double last_improvement = 0.0;
    BallGjkResult3D intersection;
    if (out_result == NULL) return false;
    memset(out_result, 0, sizeof(*out_result));
    if (!ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b) ||
        !config_valid(config)) return false;
    if (!ball_gjk_intersect_3d(a, b, config->iteration_limit, &intersection) ||
        !ball_gjk_result_3d_validate(&intersection)) return false;
    if (intersection.kind == BALL_GJK_INTERSECTION_3D_OVERLAP) {
        DistanceVertex3D initial;
        BallCollisionVec3 direction = subtract(b->position_m, a->position_m);
        if (squared_length(direction) <= 1.0e-24)
            direction = ball_collision_vec3(1.0, 0.0, 0.0);
        if (!support_vertex(a, b, direction, &initial)) return false;
        simplex.vertices[0] = initial;
        simplex.weights[0] = 1.0;
        simplex.count = 1;
        return finish_result(&simplex, BALL_GJK_DISTANCE_3D_OVERLAP,
            intersection.iterations, 0.0, config->distance_tolerance_m,
            out_result);
    }
    if (intersection.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT) {
        *out_result = (BallGjkDistanceResult3D){
            .kind = BALL_GJK_DISTANCE_3D_ITERATION_LIMIT,
            .iterations = intersection.iterations,
            .simplex_count = intersection.simplex_count
        };
        return ball_gjk_distance_result_3d_validate(out_result);
    }
    if ((a->kind == BALL_GJK_SHAPE_3D_SPHERE ||
            b->kind == BALL_GJK_SHAPE_3D_SPHERE) &&
        analytic_sphere_distance(a, b, config, intersection.iterations,
            out_result)) return true;
    BallCollisionVec3 direction = subtract(b->position_m, a->position_m);
    if (squared_length(direction) <= 1.0e-24)
        direction = ball_collision_vec3(1.0, 0.0, 0.0);
    if (!support_vertex(a, b, direction, &simplex.vertices[0])) return false;
    simplex.weights[0] = 1.0;
    simplex.count = 1;
    closest = simplex.vertices[0].w;
    for (int iteration = 1; iteration <= config->iteration_limit; ++iteration) {
        const double distance_squared = squared_length(closest);
        if (!isfinite(distance_squared)) return false;
        if (distance_squared <= config->distance_tolerance_m *
                config->distance_tolerance_m) {
            return finish_result(&simplex, BALL_GJK_DISTANCE_3D_TOUCHING,
                iteration, last_improvement, config->distance_tolerance_m,
                out_result);
        }
        direction = scale(closest, -1.0);
        DistanceVertex3D candidate;
        if (!support_vertex(a, b, direction, &candidate)) return false;
        last_improvement = distance_squared - dot(closest, candidate.w);
        const double convergence = config->distance_tolerance_m *
            fmax(1.0, sqrt(distance_squared));
        if (last_improvement <= convergence ||
            simplex_has_vertex(&simplex, candidate.w,
                config->distance_tolerance_m * 0.25)) {
            return finish_result(&simplex,
                intersection.kind == BALL_GJK_INTERSECTION_3D_TOUCHING
                    ? BALL_GJK_DISTANCE_3D_TOUCHING
                    : BALL_GJK_DISTANCE_3D_SEPARATED,
                iteration, last_improvement, config->distance_tolerance_m,
                out_result);
        }
        if (simplex.count >= GJK_DISTANCE_SIMPLEX_CAPACITY) return false;
        simplex.vertices[simplex.count++] = candidate;
        if (!simplex_reduce(&simplex, &closest, &contains_origin)) return false;
        if (contains_origin) {
            return finish_result(&simplex, BALL_GJK_DISTANCE_3D_OVERLAP,
                iteration, last_improvement, config->distance_tolerance_m,
                out_result);
        }
    }
    return finish_result(&simplex, BALL_GJK_DISTANCE_3D_ITERATION_LIMIT,
        config->iteration_limit, last_improvement,
        config->distance_tolerance_m, out_result);
}
