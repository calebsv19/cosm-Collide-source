#include "physics/rigid2d/rigid_contact_world_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/rigid2d/rigid_random_scene_risk_2d.h"

#define BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE 2901

static bool ball_rigid_contact_world_add_dynamic_polygon_box_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps);
static bool ball_rigid_contact_world_box_polygon_shape(
    double half_width_m,
    double half_height_m,
    BallCollisionShape2D* out_shape);
static bool ball_rigid_contact_world_add_dynamic_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps);

static bool ball_rigid_contact_world_collection_append(
    BallRigidContactWorldCollectionSummary2D* collection,
    const char* fixture_name,
    const char* source_kind,
    const char* source_detail,
    const BallContactManifold2D* manifold) {
    if (collection == NULL ||
        fixture_name == NULL ||
        source_kind == NULL ||
        source_detail == NULL ||
        manifold == NULL ||
        collection->contact_count < 0 ||
        collection->contact_count >= BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D ||
        !ball_contact_manifold_validate(manifold)) {
        return false;
    }

    BallContactManifold2D normalized_manifold = *manifold;
    if (fabs(normalized_manifold.penetration_depth_m) < 0.0000005) {
        normalized_manifold.penetration_depth_m = 0.0;
    }

    BallRigidContactWorldContact2D* contact = &collection->contacts[collection->contact_count];
    contact->fixture_name = fixture_name;
    contact->source_kind = source_kind;
    contact->source_detail = source_detail;
    contact->pre_solve = 1;
    contact->response_deferred = 1;
    contact->manifold = normalized_manifold;

    ++collection->contact_count;
    if (normalized_manifold.contact_point_count == 1) {
        ++collection->one_point_manifold_count;
    } else if (normalized_manifold.contact_point_count == 2) {
        ++collection->two_point_manifold_count;
    }
    if (normalized_manifold.contact_point_count > collection->max_points_per_manifold) {
        collection->max_points_per_manifold = normalized_manifold.contact_point_count;
    }
    if (source_kind[0] == 'w') {
        ++collection->wall_contact_count;
    } else {
        ++collection->body_contact_count;
    }
    if (strcmp(source_detail, "proxy_aabb") == 0) {
        ++collection->proxy_aabb_contact_count;
    } else if (strcmp(source_detail, "analytic_support") == 0) {
        ++collection->analytic_support_contact_count;
    } else if (strcmp(source_detail, "exact_polygon") == 0) {
        ++collection->exact_polygon_contact_count;
    } else if (strcmp(source_detail, "exact_compound") == 0) {
        ++collection->exact_compound_contact_count;
    }
    return true;
}

static bool ball_rigid_contact_world_collection_add_one(
    BallRigidContactWorldCollectionSummary2D* collection,
    const char* fixture_name,
    const char* source_kind,
    const char* source_detail,
    int contact_count,
    const BallContactManifold2D* manifold) {
    if (contact_count != 1 || manifold == NULL) {
        return false;
    }
    return ball_rigid_contact_world_collection_append(
        collection,
        fixture_name,
        source_kind,
        source_detail,
        manifold);
}

static void ball_rigid_contact_world_debug_snapshot_reset(
    BallRigidContactWorldDebugSnapshot2D* snapshot,
    int frame_index) {
    if (snapshot == NULL) {
        return;
    }
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->frame_index = frame_index;
}

static void ball_rigid_contact_world_debug_snapshot_append(
    BallRigidContactWorldDebugSnapshot2D* snapshot,
    const char* source_kind,
    const char* source_detail,
    const BallContactManifold2D* manifold) {
    if (snapshot == NULL ||
        source_kind == NULL ||
        source_detail == NULL ||
        manifold == NULL ||
        snapshot->contact_count >= BALL_RIGID_CONTACT_WORLD_DEBUG_MAX_CONTACTS_2D ||
        !ball_contact_manifold_validate(manifold)) {
        return;
    }

    BallRigidContactWorldDebugContact2D* contact = &snapshot->contacts[snapshot->contact_count];
    contact->source_kind = source_kind;
    contact->source_detail = source_detail;
    contact->body_a_id = manifold->body_a_id;
    contact->body_b_id = manifold->body_b_id;
    contact->contact_point_count = manifold->contact_point_count;
    contact->penetration_depth_m = manifold->penetration_depth_m;
    contact->normal_from_a_to_b = manifold->normal_from_a_to_b;
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        contact->contact_points_m[i] = manifold->contact_points_m[i];
    }

    ++snapshot->contact_count;
    if (source_kind[0] == 'w') {
        ++snapshot->wall_contact_count;
    } else {
        ++snapshot->body_contact_count;
    }
    if (strcmp(source_detail, "proxy_aabb") == 0) {
        ++snapshot->proxy_aabb_contact_count;
    } else if (strcmp(source_detail, "exact_polygon") == 0) {
        ++snapshot->exact_polygon_contact_count;
    } else if (strcmp(source_detail, "exact_compound") == 0) {
        ++snapshot->exact_compound_contact_count;
    } else if (strcmp(source_detail, "compound_pending") == 0) {
        ++snapshot->compound_pending_contact_count;
    }
}

static void ball_rigid_contact_world_debug_snapshot_set_velocity_summary(
    BallRigidContactWorldDebugSnapshot2D* snapshot,
    const BallRigidContactVelocitySolveSummary2D* summary) {
    if (snapshot == NULL || summary == NULL) {
        return;
    }
    snapshot->velocity_solve_applied = 1;
    snapshot->velocity_solve = *summary;
}

static bool ball_rigid_contact_world_collection_init(
    BallRigidContactWorldCollectionSummary2D* out_collection) {
    if (out_collection == NULL) {
        return false;
    }

    memset(out_collection, 0, sizeof(*out_collection));
    BallContactManifold2D manifold = ball_contact_manifold_zero();
    const BallCollisionVec2 one_corner_point = ball_collision_vec2(5.5, 0.0);
    const BallCollisionVec2 unit_box_vertices[4] = {
        {-0.5, -0.5},
        {0.5, -0.5},
        {0.5, 0.5},
        {-0.5, 0.5},
    };

    out_collection->fixture_count = 7;

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "floor_box_two_point_v1",
            "wall",
            "proxy_aabb",
            ball_contact_box_floor(
                4101,
                9002,
                ball_collision_vec2(1.0, 0.5),
                0.6,
                0.5,
                0.0,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "box_on_box_two_point_v1",
            "body",
            "exact_polygon",
            ball_contact_convex_polygon_polygon(
                4201,
                4202,
                unit_box_vertices,
                4,
                ball_collision_vec2(2.5, 0.5),
                0.0,
                unit_box_vertices,
                4,
                ball_collision_vec2(2.5, 1.5),
                0.0,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "shifted_box_support_v1",
            "body",
            "exact_polygon",
            ball_contact_convex_polygon_polygon(
                4301,
                4302,
                unit_box_vertices,
                4,
                ball_collision_vec2(4.0, 0.5),
                0.0,
                unit_box_vertices,
                4,
                ball_collision_vec2(4.45, 1.45),
                0.0,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_contact_manifold_init(
            &manifold,
            4401,
            9002,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            ball_collision_vec2(0.0, -1.0),
            0.0,
            &one_corner_point,
            1) ||
        !ball_rigid_contact_world_collection_append(
            out_collection,
            "one_point_corner_support_v1",
            "wall",
            "proxy_aabb",
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "side_by_side_edge_contact_v1",
            "body",
            "proxy_aabb",
            ball_contact_box_box_axis_aligned(
                4501,
                4502,
                ball_collision_vec2(6.5, 0.5),
                0.5,
                0.5,
                ball_collision_vec2(7.5, 0.5),
                0.5,
                0.5,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "three_body_stack_v1",
            "body",
            "proxy_aabb",
            ball_contact_box_box_axis_aligned(
                4601,
                4602,
                ball_collision_vec2(8.5, 0.5),
                0.5,
                0.5,
                ball_collision_vec2(8.5, 1.5),
                0.5,
                0.5,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "three_body_stack_v1",
            "body",
            "proxy_aabb",
            ball_contact_box_box_axis_aligned(
                4602,
                4603,
                ball_collision_vec2(8.5, 1.5),
                0.5,
                0.5,
                ball_collision_vec2(8.5, 2.5),
                0.5,
                0.5,
                &manifold),
            &manifold)) {
        return false;
    }

    if (!ball_rigid_contact_world_collection_add_one(
            out_collection,
            "low_speed_floor_support_v1",
            "wall",
            "analytic_support",
            ball_contact_box_floor(
                4701,
                9002,
                ball_collision_vec2(10.5, 0.5),
                0.5,
                0.5,
                0.0,
                &manifold),
            &manifold)) {
        return false;
    }

    out_collection->solve_mutations = 0;
    out_collection->contact_source_upgrade_ready = 1;
    return true;
}

static bool ball_rigid_contact_world_shape_half_extents(
    const BallRigidBody2D* body,
    double* out_half_width_m,
    double* out_half_height_m) {
    if (body == NULL || out_half_width_m == NULL || out_half_height_m == NULL) {
        return false;
    }

    BallCollisionAabb2D aabb;
    if (!ball_collision_shape_aabb(&body->shape, &aabb)) {
        return false;
    }
    const double half_width = ball_collision_aabb_width(&aabb) * 0.5;
    const double half_height = ball_collision_aabb_height(&aabb) * 0.5;
    if (!isfinite(half_width) ||
        !isfinite(half_height) ||
        half_width <= 0.0 ||
        half_height <= 0.0) {
        return false;
    }
    *out_half_width_m = half_width;
    *out_half_height_m = half_height;
    return true;
}

static bool ball_rigid_contact_world_swept_aabb_pair_toi(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    double dt_s,
    double* out_toi_s) {
    if (body_a == NULL ||
        body_b == NULL ||
        out_toi_s == NULL ||
        dt_s <= 0.0 ||
        !isfinite(dt_s)) {
        return false;
    }

    double half_width_a = 0.0;
    double half_height_a = 0.0;
    double half_width_b = 0.0;
    double half_height_b = 0.0;
    if (!ball_rigid_contact_world_shape_half_extents(body_a, &half_width_a, &half_height_a) ||
        !ball_rigid_contact_world_shape_half_extents(body_b, &half_width_b, &half_height_b)) {
        return false;
    }
    const double rel_x = body_a->velocity_mps.x - body_b->velocity_mps.x;
    const double rel_y = body_a->velocity_mps.y - body_b->velocity_mps.y;
    const double expanded_min_x = body_b->position_m.x - half_width_b - half_width_a;
    const double expanded_max_x = body_b->position_m.x + half_width_b + half_width_a;
    const double expanded_min_y = body_b->position_m.y - half_height_b - half_height_a;
    const double expanded_max_y = body_b->position_m.y + half_height_b + half_height_a;

    double entry_x = -INFINITY;
    double exit_x = INFINITY;
    if (fabs(rel_x) > 0.000000001) {
        const double t0 = (expanded_min_x - body_a->position_m.x) / rel_x;
        const double t1 = (expanded_max_x - body_a->position_m.x) / rel_x;
        entry_x = fmin(t0, t1);
        exit_x = fmax(t0, t1);
    } else if (body_a->position_m.x < expanded_min_x || body_a->position_m.x > expanded_max_x) {
        return false;
    }

    double entry_y = -INFINITY;
    double exit_y = INFINITY;
    if (fabs(rel_y) > 0.000000001) {
        const double t0 = (expanded_min_y - body_a->position_m.y) / rel_y;
        const double t1 = (expanded_max_y - body_a->position_m.y) / rel_y;
        entry_y = fmin(t0, t1);
        exit_y = fmax(t0, t1);
    } else if (body_a->position_m.y < expanded_min_y || body_a->position_m.y > expanded_max_y) {
        return false;
    }

    const double entry = fmax(entry_x, entry_y);
    const double exit = fmin(exit_x, exit_y);
    if (entry < 0.0 || entry > exit || entry > dt_s) {
        return false;
    }

    *out_toi_s = entry;
    return true;
}

static double ball_rigid_contact_world_polygon_half_width(const BallRigidBody2D* body) {
    double half_width = 0.0;
    double half_height = 0.0;
    return ball_rigid_contact_world_shape_half_extents(body, &half_width, &half_height) ? half_width : 0.0;
}

static double ball_rigid_contact_world_polygon_half_height(const BallRigidBody2D* body) {
    double half_width = 0.0;
    double half_height = 0.0;
    return ball_rigid_contact_world_shape_half_extents(body, &half_width, &half_height) ? half_height : 0.0;
}

static int ball_rigid_contact_world_discrete_pair_contact_count(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    double dt_s,
    double* out_overlap_m) {
    if (body_a == NULL || body_b == NULL || out_overlap_m == NULL) {
        return -1;
    }
    const BallCollisionVec2 pos_a = ball_collision_vec2(
        body_a->position_m.x + body_a->velocity_mps.x * dt_s,
        body_a->position_m.y + body_a->velocity_mps.y * dt_s);
    const BallCollisionVec2 pos_b = ball_collision_vec2(
        body_b->position_m.x + body_b->velocity_mps.x * dt_s,
        body_b->position_m.y + body_b->velocity_mps.y * dt_s);
    const double overlap_x =
        ball_rigid_contact_world_polygon_half_width(body_a) +
        ball_rigid_contact_world_polygon_half_width(body_b) -
        fabs(pos_b.x - pos_a.x);
    const double overlap_y =
        ball_rigid_contact_world_polygon_half_height(body_a) +
        ball_rigid_contact_world_polygon_half_height(body_b) -
        fabs(pos_b.y - pos_a.y);
    *out_overlap_m = fmin(overlap_x, overlap_y);
    return overlap_x >= 0.0 && overlap_y >= 0.0 ? 1 : 0;
}

static bool ball_rigid_contact_world_ccd_bridge_init(
    BallRigidContactWorldCcdBridgeSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->frame_dt_s = 1.0 / 60.0;
    out_summary->runtime_default_changed = 0;

    BallRigidBody2D bodies[2] = {0};
    int body_count = 0;
    if (!ball_rigid_contact_world_add_dynamic_polygon_box_body(
            bodies,
            &body_count,
            4801,
            0.5,
            0.5,
            ball_collision_vec2(1.5, 1.0),
            ball_collision_vec2(150.0, 0.0)) ||
        !ball_rigid_contact_world_add_dynamic_polygon_box_body(
            bodies,
            &body_count,
            4802,
            0.5,
            0.5,
            ball_collision_vec2(4.5, 1.8),
            ball_collision_vec2(-150.0, 0.0))) {
        return false;
    }

    out_summary->dynamic_pair_candidates = 1;
    out_summary->relative_speed_mps = fabs(bodies[0].velocity_mps.x - bodies[1].velocity_mps.x);
    out_summary->discrete_end_contacts = ball_rigid_contact_world_discrete_pair_contact_count(
        &bodies[0],
        &bodies[1],
        out_summary->frame_dt_s,
        &out_summary->max_overlap_after_discrete_m);
    if (out_summary->discrete_end_contacts < 0) {
        return false;
    }
    out_summary->discrete_miss = out_summary->discrete_end_contacts == 0 ? 1 : 0;

    if (!ball_rigid_contact_world_swept_aabb_pair_toi(
            &bodies[0],
            &bodies[1],
            out_summary->frame_dt_s,
            &out_summary->toi_s)) {
        return false;
    }
    out_summary->remaining_dt_s = out_summary->frame_dt_s - out_summary->toi_s;

    const BallCollisionVec2 unit_box_vertices[4] = {
        {-0.5, -0.5},
        {0.5, -0.5},
        {0.5, 0.5},
        {-0.5, 0.5},
    };
    const BallCollisionVec2 pos_a = ball_collision_vec2(
        bodies[0].position_m.x + bodies[0].velocity_mps.x * out_summary->toi_s,
        bodies[0].position_m.y + bodies[0].velocity_mps.y * out_summary->toi_s);
    const BallCollisionVec2 pos_b = ball_collision_vec2(
        bodies[1].position_m.x + bodies[1].velocity_mps.x * out_summary->toi_s,
        bodies[1].position_m.y + bodies[1].velocity_mps.y * out_summary->toi_s);
    if (ball_contact_convex_polygon_polygon(
            bodies[0].id,
            bodies[1].id,
            unit_box_vertices,
            4,
            pos_a,
            0.0,
            unit_box_vertices,
            4,
            pos_b,
            0.0,
            &out_summary->staged_contact) != 1) {
        return false;
    }
    out_summary->toi_contacts = 1;
    out_summary->exact_polygon_contacts = 1;

    bodies[0].position_m = pos_a;
    bodies[1].position_m = pos_b;
    BallRigidContactVelocitySolveSummary2D velocity_summary;
    if (!ball_rigid_contact_solver_solve_velocity(
            bodies,
            body_count,
            &out_summary->staged_contact,
            1,
            ball_rigid_contact_solver_config_default(),
            0.88,
            0.5,
            &velocity_summary)) {
        return false;
    }

    out_summary->solver_contacts = velocity_summary.contact_count;
    out_summary->solver_points = velocity_summary.point_count;
    if (velocity_summary.point_count <= 0) {
        return false;
    }
    const BallRigidContactVelocityPointSummary2D* point = &velocity_summary.points[0];
    out_summary->normal_speed_before_mps = point->normal_speed_before_mps;
    out_summary->normal_speed_after_mps = point->normal_speed_after_mps;
    out_summary->restitution_bias_mps = point->velocity_bias;
    out_summary->normal_impulse_kg_mps = point->applied_normal_impulse;
    out_summary->normal_reoriented =
        out_summary->normal_speed_before_mps < -100.0 &&
        out_summary->normal_speed_after_mps > 100.0 ? 1 : 0;
    out_summary->fixture_ready =
        out_summary->discrete_miss &&
        out_summary->toi_contacts == 1 &&
        out_summary->solver_contacts == 1 &&
        out_summary->normal_reoriented ? 1 : 0;
    return out_summary->fixture_ready == 1;
}

static bool ball_rigid_contact_world_sync_runtime_descriptor(
    BallRigidRandomSceneRuntime2D* runtime,
    int body_index,
    const char* fixture_label) {
    if (runtime == NULL ||
        body_index < 0 ||
        body_index >= runtime->scene.body_count ||
        fixture_label == NULL) {
        return false;
    }

    const BallRigidBody2D* body = &runtime->bodies[body_index];
    BallRigidRandomSceneBodyDescriptor2D* descriptor = &runtime->scene.bodies[body_index];
    memset(descriptor, 0, sizeof(*descriptor));
    descriptor->body_id = body->id;
    descriptor->role = "runtime_ccd_fixture";
    descriptor->fixture_label = fixture_label;
    descriptor->world_shape_kind = body->shape.kind;
    descriptor->position_m = body->position_m;
    descriptor->velocity_mps = body->velocity_mps;
    descriptor->angle_rad = body->angle_rad;
    descriptor->angular_velocity_radps = body->angular_velocity_radps;
    descriptor->mass_kg = body->mass_kg;
    descriptor->inverse_mass = body->inverse_mass;
    descriptor->inertia_kg_m2 = body->inertia_kg_m2;
    descriptor->inverse_inertia = body->inverse_inertia;
    descriptor->exact_compound_index = -1;
    if (!ball_collision_shape_aabb(&body->shape, &descriptor->local_aabb)) {
        return false;
    }
    if (body->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        descriptor->shape_family = "convex_polygon";
        descriptor->exact_convex_shape = body->shape;
        descriptor->exact_convex_available = 1;
        descriptor->polygon_vertex_count = body->shape.data.polygon.vertex_count;
        runtime->scene.polygon_body_count += 1;
    } else if (body->shape.kind == BALL_COLLISION_SHAPE_BOX) {
        descriptor->shape_family = "box";
        runtime->scene.proxy_shape_count += 1;
    } else {
        return false;
    }
    return true;
}

static bool ball_rigid_contact_world_ccd_runtime_case_init(
    int source_case,
    BallRigidContactWorldCcdBridgeSummary2D* summary) {
    if (summary == NULL) {
        return false;
    }
    const bool use_exact_polygon = source_case == 1;
    const bool use_mixed_shape = source_case == 2;
    const bool use_compound_shape = source_case == 3;
    const bool use_compound_distinct_shape = source_case == 4;
    const bool use_compound_pair_shape = source_case == 5;
    const bool use_any_compound_shape =
        use_compound_shape || use_compound_distinct_shape || use_compound_pair_shape;

    BallRigidRandomSceneRuntime2D runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.scene.config = ball_rigid_random_scene_config_default();
    runtime.scene.config.body_count_min = 2;
    runtime.scene.config.body_count_max = 2;
    runtime.scene.config.room_width_m = 8.0;
    runtime.scene.config.room_height_m = 4.0;
    runtime.scene.config.gravity_y_mps2 = 0.0;
    runtime.scene.config.fixed_dt_s = summary->frame_dt_s;
    runtime.scene.body_count = 2;

    int runtime_body_count = 0;
    if (use_exact_polygon || use_mixed_shape || use_any_compound_shape) {
        if (!ball_rigid_contact_world_add_dynamic_polygon_box_body(
                runtime.bodies,
                &runtime_body_count,
                4911,
                0.5,
                0.5,
                ball_collision_vec2(1.5, 1.0),
                ball_collision_vec2(150.0, 0.0)) ||
            !ball_rigid_contact_world_add_dynamic_polygon_box_body(
                runtime.bodies,
                &runtime_body_count,
                4912,
                0.5,
                0.5,
                ball_collision_vec2(4.5, 1.0),
                ball_collision_vec2(-150.0, 0.0))) {
            return false;
        }
        runtime.bodies[1].angle_rad = 0.200;
        if (use_mixed_shape) {
            BallRigidBody2D box_body;
            int box_body_count = 0;
            if (!ball_rigid_contact_world_add_dynamic_body(
                    &box_body,
                    &box_body_count,
                    4921,
                    0.5,
                    0.5,
                    ball_collision_vec2(1.5, 1.0),
                    ball_collision_vec2(150.0, 0.0))) {
                return false;
            }
            runtime.bodies[0] = box_body;
            runtime.bodies[0].id = 4921;
            runtime.bodies[1].id = 4922;
        } else if (use_any_compound_shape) {
            BallCollisionShape2D compound_parts[2];
            memset(compound_parts, 0, sizeof(compound_parts));
            if (use_compound_distinct_shape || use_compound_pair_shape) {
                const BallCollisionVec2 vertices[4] = {
                    {-0.5, -0.30},
                    {0.5, -0.30},
                    {0.5, 0.30},
                    {-0.5, 0.30},
                };
                compound_parts[0] =
                    ball_collision_shape_convex_polygon_offset(vertices, 4, ball_collision_vec2(0.0, -0.20));
                compound_parts[1] =
                    ball_collision_shape_convex_polygon_offset(vertices, 4, ball_collision_vec2(0.0, 0.20));
                if (!ball_collision_shape_validate(&compound_parts[0]) ||
                    !ball_collision_shape_validate(&compound_parts[1])) {
                    return false;
                }
            } else {
                if (!ball_rigid_contact_world_box_polygon_shape(0.5, 0.5, &compound_parts[0])) {
                    return false;
                }
                compound_parts[1] = compound_parts[0];
            }
            if (!ball_collision_compound_shape_init(&runtime.scene.compounds[0], compound_parts, 2)) {
                return false;
            }
            if (use_compound_pair_shape &&
                !ball_collision_compound_shape_init(&runtime.scene.compounds[1], compound_parts, 2)) {
                return false;
            }
            runtime.scene.compound_body_count = use_compound_pair_shape ? 2 : 1;
            runtime.bodies[0].id = use_compound_pair_shape ? 4951 : (use_compound_distinct_shape ? 4941 : 4931);
            runtime.bodies[1].id = use_compound_pair_shape ? 4952 : (use_compound_distinct_shape ? 4942 : 4932);
        }
    } else if (!ball_rigid_contact_world_add_dynamic_body(
                   runtime.bodies,
                   &runtime_body_count,
                   4901,
                   0.5,
                   0.5,
                   ball_collision_vec2(1.5, 1.0),
                   ball_collision_vec2(150.0, 0.0)) ||
               !ball_rigid_contact_world_add_dynamic_body(
                   runtime.bodies,
                   &runtime_body_count,
                   4902,
                   0.5,
                   0.5,
                   ball_collision_vec2(4.5, 1.0),
                   ball_collision_vec2(-150.0, 0.0))) {
        return false;
    }
    runtime.scene.body_count = runtime_body_count;
    runtime.scene.polygon_body_count = 0;
    runtime.scene.proxy_shape_count = 0;
    for (int i = 0; i < runtime.scene.body_count; ++i) {
        if (!ball_rigid_contact_world_sync_runtime_descriptor(
                &runtime,
                i,
                use_any_compound_shape ? (use_compound_pair_shape
                                              ? "compound_pair_distinct_parts_side_swipe_runtime_v1"
                                              : (use_compound_distinct_shape
                                              ? "compound_distinct_parts_side_swipe_runtime_v1"
                                              : "compound_projected_part_side_swipe_runtime_v1"))
                                       : (use_mixed_shape
                                              ? "mixed_box_polygon_side_swipe_runtime_v1"
                                              : (use_exact_polygon ? "rotated_exact_polygon_side_swipe_runtime_v1"
                                                                   : "proxy_box_side_swipe_runtime_v1")))) {
            return false;
        }
        if (use_any_compound_shape && (i == 0 || use_compound_pair_shape)) {
            BallRigidRandomSceneBodyDescriptor2D* descriptor = &runtime.scene.bodies[i];
            const int compound_index = use_compound_pair_shape ? i : 0;
            BallCollisionAabb2D compound_aabb = {0};
            if (!ball_collision_compound_shape_compute_aabb(&runtime.scene.compounds[compound_index], &compound_aabb)) {
                return false;
            }
            descriptor->role = use_compound_pair_shape
                ? "runtime_compound_pair_distinct_parts"
                : (use_compound_distinct_shape
                ? "runtime_compound_distinct_parts"
                : "runtime_compound_projected_part");
            descriptor->fixture_label = use_compound_pair_shape
                ? "compound_pair_distinct_parts_side_swipe_runtime_v1"
                : (use_compound_distinct_shape
                ? "compound_distinct_parts_side_swipe_runtime_v1"
                : "compound_projected_part_side_swipe_runtime_v1");
            descriptor->shape_family = use_compound_pair_shape
                ? "compound_pair_distinct_parts"
                : (use_compound_distinct_shape
                ? "compound_distinct_parts"
                : "compound_projected_part");
            descriptor->exact_compound_index = compound_index;
            descriptor->compound_part_count = runtime.scene.compounds[compound_index].part_count;
            descriptor->local_aabb = compound_aabb;
        }
    }

    if (!ball_rigid_contact_world_runtime_step_random_scene(&runtime)) {
        return false;
    }

    summary->runtime_step_frames += runtime.contact_world_ccd_pair_frame_count;
    summary->runtime_step_pair_candidates += runtime.contact_world_ccd_pair_candidate_count;
    summary->runtime_step_discrete_misses += runtime.contact_world_ccd_pair_discrete_miss_count;
    summary->runtime_step_toi_contacts += runtime.contact_world_ccd_pair_toi_contact_count;
    summary->runtime_step_solver_contacts += runtime.contact_world_ccd_pair_solver_contact_count;
    summary->runtime_step_final_contacts += runtime.last_contact_count;
    summary->runtime_step_proxy_box_contacts += runtime.contact_world_ccd_pair_proxy_box_contact_count;
    summary->runtime_step_exact_polygon_contacts += runtime.contact_world_ccd_pair_exact_polygon_contact_count;
    summary->runtime_step_rotated_exact_polygon_contacts +=
        runtime.contact_world_ccd_pair_rotated_exact_polygon_contact_count;
    summary->runtime_step_mixed_shape_exact_polygon_contacts +=
        runtime.contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count;
    summary->runtime_step_compound_exact_polygon_contacts +=
        runtime.contact_world_ccd_pair_compound_exact_polygon_contact_count;
    summary->runtime_step_compound_part_tests +=
        runtime.contact_world_ccd_pair_compound_part_test_count;
    summary->runtime_step_compound_part_contacts +=
        runtime.contact_world_ccd_pair_compound_part_contact_count;
    summary->runtime_step_compound_stored_contacts +=
        runtime.contact_world_ccd_pair_compound_stored_contact_count;
    summary->runtime_step_compound_reduced_contacts +=
        runtime.contact_world_ccd_pair_compound_reduced_contact_count;
    summary->runtime_step_compound_pending_contacts += runtime.contact_world_ccd_pair_compound_pending_count;
    return true;
}

static bool ball_rigid_contact_world_ccd_runtime_bridge_init(
    BallRigidContactWorldCcdBridgeSummary2D* summary) {
    if (summary == NULL) {
        return false;
    }

    if (!ball_rigid_contact_world_ccd_runtime_case_init(0, summary) ||
        !ball_rigid_contact_world_ccd_runtime_case_init(1, summary) ||
        !ball_rigid_contact_world_ccd_runtime_case_init(2, summary) ||
        !ball_rigid_contact_world_ccd_runtime_case_init(3, summary) ||
        !ball_rigid_contact_world_ccd_runtime_case_init(4, summary) ||
        !ball_rigid_contact_world_ccd_runtime_case_init(5, summary)) {
        return false;
    }
    summary->runtime_step_ready =
        summary->runtime_step_frames == 6 &&
        summary->runtime_step_pair_candidates == 6 &&
        summary->runtime_step_discrete_misses == 6 &&
        summary->runtime_step_toi_contacts == 10 &&
        summary->runtime_step_solver_contacts == 10 &&
        summary->runtime_step_final_contacts == 10 &&
        summary->runtime_step_proxy_box_contacts == 1 &&
        summary->runtime_step_exact_polygon_contacts == 2 &&
        summary->runtime_step_rotated_exact_polygon_contacts == 2 &&
        summary->runtime_step_mixed_shape_exact_polygon_contacts == 1 &&
        summary->runtime_step_compound_exact_polygon_contacts == 3 &&
        summary->runtime_step_compound_part_tests == 8 &&
        summary->runtime_step_compound_part_contacts == 8 &&
        summary->runtime_step_compound_stored_contacts == 7 &&
        summary->runtime_step_compound_reduced_contacts == 1 &&
        summary->runtime_step_compound_pending_contacts == 0 ? 1 : 0;
    return summary->runtime_step_ready == 1;
}

static bool ball_rigid_contact_world_add_dynamic_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    if (bodies == NULL || body_count == NULL || *body_count < 0 || *body_count >= 16) {
        return false;
    }
    if (!isfinite(half_width_m) ||
        !isfinite(half_height_m) ||
        half_width_m <= 0.0 ||
        half_height_m <= 0.0 ||
        !isfinite(position_m.x) ||
        !isfinite(position_m.y) ||
        !isfinite(velocity_mps.x) ||
        !isfinite(velocity_mps.y)) {
        return false;
    }

    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_BOX;
    shape.offset_m = ball_collision_vec2(0.0, 0.0);
    shape.data.box.half_width_m = half_width_m;
    shape.data.box.half_height_m = half_height_m;

    const double mass_kg = 1.0;
    const double inertia_kg_m2 = mass_kg * (half_width_m * half_width_m + half_height_m * half_height_m) / 3.0;
    BallRigidBody2D body = {0};
    body.id = body_id;
    body.shape = shape;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = inertia_kg_m2;
    body.inverse_inertia = 1.0 / inertia_kg_m2;
    body.material = ball_rigid_body_material(0.0, 0.5);
    body.is_static = false;
    body.lock_rotation = false;
    bodies[*body_count] = body;
    ++(*body_count);
    return true;
}

static bool ball_rigid_contact_world_box_polygon_shape(
    double half_width_m,
    double half_height_m,
    BallCollisionShape2D* out_shape) {
    if (out_shape == NULL ||
        !isfinite(half_width_m) ||
        !isfinite(half_height_m) ||
        half_width_m <= 0.0 ||
        half_height_m <= 0.0) {
        return false;
    }

    const BallCollisionVec2 vertices[4] = {
        {-half_width_m, -half_height_m},
        {half_width_m, -half_height_m},
        {half_width_m, half_height_m},
        {-half_width_m, half_height_m},
    };
    *out_shape = ball_collision_shape_convex_polygon(vertices, 4);
    return ball_collision_shape_validate(out_shape);
}

static bool ball_rigid_contact_world_add_dynamic_polygon_box_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    if (bodies == NULL || body_count == NULL || *body_count < 0 || *body_count >= 16) {
        return false;
    }

    BallCollisionShape2D shape = {0};
    BallRigidBody2D body = {0};
    if (!ball_rigid_contact_world_box_polygon_shape(half_width_m, half_height_m, &shape) ||
        !ball_rigid_body_init_dynamic_shape(
            &body,
            body_id,
            &shape,
            position_m,
            velocity_mps,
            1.0,
            ball_rigid_body_material(0.0, 0.5))) {
        return false;
    }

    bodies[*body_count] = body;
    ++(*body_count);
    return true;
}

static bool ball_rigid_contact_world_add_static_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    BallCollisionVec2 position_m) {
    if (bodies == NULL || body_count == NULL || *body_count < 0 || *body_count >= 16) {
        return false;
    }
    if (!isfinite(position_m.x) ||
        !isfinite(position_m.y)) {
        return false;
    }

    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_BOX;
    shape.offset_m = ball_collision_vec2(0.0, 0.0);
    shape.data.box.half_width_m = 0.5;
    shape.data.box.half_height_m = 0.5;

    BallRigidBody2D body = {0};
    body.id = body_id;
    body.shape = shape;
    body.position_m = position_m;
    body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = 0.0;
    body.inverse_mass = 0.0;
    body.inertia_kg_m2 = 0.0;
    body.inverse_inertia = 0.0;
    body.material = ball_rigid_body_material(0.0, 0.5);
    body.is_static = true;
    body.lock_rotation = true;
    bodies[*body_count] = body;
    ++(*body_count);
    return true;
}

static bool ball_rigid_contact_world_add_static_polygon_box_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int body_id,
    double half_width_m,
    double half_height_m,
    BallCollisionVec2 position_m) {
    if (bodies == NULL || body_count == NULL || *body_count < 0 || *body_count >= 16) {
        return false;
    }

    BallCollisionShape2D shape = {0};
    BallRigidBody2D body = {0};
    if (!ball_rigid_contact_world_box_polygon_shape(half_width_m, half_height_m, &shape) ||
        !ball_rigid_body_init_static(
            &body,
            body_id,
            shape,
            position_m,
            0.0,
            ball_rigid_body_material(0.0, 0.5))) {
        return false;
    }

    bodies[*body_count] = body;
    ++(*body_count);
    return true;
}

static int ball_rigid_contact_world_find_body(
    const BallRigidBody2D* bodies,
    int body_count,
    int body_id) {
    if (bodies == NULL || body_count <= 0) {
        return -1;
    }
    for (int i = 0; i < body_count; ++i) {
        if (bodies[i].id == body_id) {
            return i;
        }
    }
    return -1;
}

static double ball_rigid_contact_world_vec2_length(BallCollisionVec2 value) {
    return sqrt(value.x * value.x + value.y * value.y);
}

static bool ball_rigid_contact_world_sleep_classification_init(
    const BallRigidBody2D* bodies,
    int body_count,
    const BallRigidContactWorldCollectionSummary2D* collection,
    const BallRigidContactPositionCorrectionSummary2D* position_summary,
    BallRigidContactSleepClassificationSummary2D* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    if (bodies == NULL || body_count <= 0 || collection == NULL || position_summary == NULL) {
        return false;
    }

    out_summary->body_count = body_count;
    out_summary->evaluated_contacts = collection->contact_count;
    out_summary->stable_frame_threshold = 8;
    out_summary->linear_sleep_threshold_mps = 0.050;
    out_summary->angular_sleep_threshold_radps = 0.050;
    out_summary->support_margin_min_m = 0.100;

    for (int i = 0; i < body_count; ++i) {
        if (!bodies[i].is_static) {
            ++out_summary->dynamic_body_count;
        }
    }

    for (int contact_index = 0; contact_index < collection->contact_count; ++contact_index) {
        const BallRigidContactWorldContact2D* contact = &collection->contacts[contact_index];
        const BallContactManifold2D* manifold = &contact->manifold;
        if (fabs(manifold->normal_from_a_to_b.y) < 0.900) {
            continue;
        }
        if (out_summary->tracked_bodies >= 8) {
            return false;
        }

        ++out_summary->support_contacts;
        if (manifold->contact_point_count == 1) {
            ++out_summary->one_point_supports;
        } else if (manifold->contact_point_count == 2) {
            ++out_summary->two_point_supports;
        }

        const int supported_body_id =
            manifold->normal_from_a_to_b.y > 0.0 ? manifold->body_b_id : manifold->body_a_id;
        const int supported_body_index =
            ball_rigid_contact_world_find_body(bodies, body_count, supported_body_id);
        if (supported_body_index < 0 || bodies[supported_body_index].is_static) {
            continue;
        }

        const BallRigidBody2D* body = &bodies[supported_body_index];
        double support_min_x = manifold->contact_points_m[0].x;
        double support_max_x = manifold->contact_points_m[0].x;
        for (int point_index = 1; point_index < manifold->contact_point_count; ++point_index) {
            if (manifold->contact_points_m[point_index].x < support_min_x) {
                support_min_x = manifold->contact_points_m[point_index].x;
            }
            if (manifold->contact_points_m[point_index].x > support_max_x) {
                support_max_x = manifold->contact_points_m[point_index].x;
            }
        }

        const double left_margin = body->position_m.x - support_min_x;
        const double right_margin = support_max_x - body->position_m.x;
        const double support_margin = left_margin < right_margin ? left_margin : right_margin;
        const int valid_support =
            manifold->contact_point_count == 2 &&
            support_margin >= out_summary->support_margin_min_m;
        const int low_linear =
            ball_rigid_contact_world_vec2_length(body->velocity_mps) <= out_summary->linear_sleep_threshold_mps;
        const int low_angular =
            fabs(body->angular_velocity_radps) <= out_summary->angular_sleep_threshold_radps;
        const int low_overlap =
            position_summary->max_depth_after_m <= position_summary->position_slop_m + 0.000000001;

        if (valid_support) {
            ++out_summary->valid_support_geometry;
        }
        if (low_linear) {
            ++out_summary->low_linear_velocity_bodies;
        }
        if (low_angular) {
            ++out_summary->low_angular_velocity_bodies;
        }
        if (low_overlap) {
            ++out_summary->low_overlap_contacts;
        }

        BallRigidContactSleepBodySummary2D* body_summary =
            &out_summary->bodies[out_summary->tracked_bodies];
        body_summary->body_id = supported_body_id;
        body_summary->fixture_name = contact->fixture_name;
        body_summary->contact_points = manifold->contact_point_count;
        body_summary->low_linear_velocity = low_linear;
        body_summary->low_angular_velocity = low_angular;
        body_summary->low_overlap = low_overlap;
        body_summary->support_geometry_valid = valid_support;
        body_summary->one_point_support = manifold->contact_point_count == 1;
        body_summary->awake_reason = "stable_two_point_support";

        if (!valid_support) {
            body_summary->stable_frames = 0;
            body_summary->sleep_eligible = 0;
            if (manifold->contact_point_count == 1) {
                ++out_summary->awake_one_point_support_bodies;
                body_summary->awake_reason = "one_point_support";
            } else {
                ++out_summary->awake_unstable_support_bodies;
                body_summary->awake_reason = "support_geometry_invalid";
            }
        } else if (!low_linear || !low_angular) {
            body_summary->stable_frames = 3;
            body_summary->sleep_eligible = 0;
            ++out_summary->awake_motion_bodies;
            body_summary->awake_reason = "motion_above_threshold";
        } else if (!low_overlap) {
            body_summary->stable_frames = 3;
            body_summary->sleep_eligible = 0;
            ++out_summary->awake_unstable_support_bodies;
            body_summary->awake_reason = "overlap_above_slop";
        } else {
            body_summary->stable_frames = out_summary->stable_frame_threshold + 4;
            body_summary->sleep_eligible = 1;
            ++out_summary->sleep_eligible_bodies;
        }

        ++out_summary->tracked_bodies;
    }

    out_summary->asleep_mutations = 0;
    out_summary->manual_angular_damping = 0;
    return true;
}

static bool ball_rigid_contact_world_static_wall_present(
    const BallRigidBody2D* bodies,
    int body_count,
    int wall_body_id) {
    return ball_rigid_contact_world_find_body(bodies, body_count, wall_body_id) >= 0;
}

static bool ball_rigid_contact_world_append_static_wall_body(
    BallRigidBody2D* bodies,
    int* body_count,
    int wall_body_id,
    BallCollisionVec2 position_m) {
    if (ball_rigid_contact_world_static_wall_present(bodies, *body_count, wall_body_id)) {
        return true;
    }
    return ball_rigid_contact_world_add_static_body(bodies, body_count, wall_body_id, position_m);
}

static BallCollisionVec2 ball_rigid_contact_world_contact_average(const BallContactManifold2D* contact) {
    BallCollisionVec2 point = ball_collision_vec2(0.0, 0.0);
    if (contact == NULL || contact->contact_point_count <= 0) {
        return point;
    }

    for (int i = 0; i < contact->contact_point_count; ++i) {
        point.x += contact->contact_points_m[i].x;
        point.y += contact->contact_points_m[i].y;
    }
    point.x /= (double)contact->contact_point_count;
    point.y /= (double)contact->contact_point_count;
    return point;
}

static bool ball_rigid_contact_world_append_box_wall_contact(
    BallContactManifold2D* contacts,
    int* contact_count,
    int body_id,
    int wall_id,
    BallCollisionShapeKind2D body_shape_kind,
    BallCollisionVec2 normal_from_body_to_wall,
    double depth_m,
    BallCollisionVec2 point_a_m,
    BallCollisionVec2 point_b_m) {
    if (contacts == NULL ||
        contact_count == NULL ||
        *contact_count < 0 ||
        *contact_count >= BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D ||
        depth_m < 0.0) {
        return false;
    }

    const BallCollisionVec2 points[2] = {
        point_a_m,
        point_b_m,
    };
    if (!ball_contact_manifold_init(
            &contacts[*contact_count],
            body_id,
            wall_id,
            body_shape_kind,
            BALL_COLLISION_SHAPE_BOX,
            normal_from_body_to_wall,
            depth_m,
            points,
            2)) {
        return false;
    }

    ++(*contact_count);
    return true;
}

static bool ball_rigid_contact_world_collect_box_room_contacts(
    const BallRigidRandomSceneConfig2D* config,
    const BallRigidBody2D* body,
    BallContactManifold2D* contacts,
    int* contact_count) {
    if (config == NULL ||
        body == NULL ||
        contacts == NULL ||
        contact_count == NULL ||
        body->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        !isfinite(body->position_m.x) ||
        !isfinite(body->position_m.y)) {
        return false;
    }

    const double half_width = body->shape.data.box.half_width_m;
    const double half_height = body->shape.data.box.half_height_m;
    if (!isfinite(half_width) ||
        half_width <= 0.0 ||
        !isfinite(half_height) ||
        half_height <= 0.0) {
        return false;
    }

    const double min_x = body->position_m.x - half_width;
    const double max_x = body->position_m.x + half_width;
    const double min_y = body->position_m.y - half_height;
    const double max_y = body->position_m.y + half_height;

    if (min_x <= 0.0) {
        if (!ball_rigid_contact_world_append_box_wall_contact(
                contacts,
                contact_count,
                body->id,
                BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE + BALL_ROOM_WALL_LEFT,
                body->shape.kind,
                ball_collision_vec2(-1.0, 0.0),
                -min_x,
                ball_collision_vec2(0.0, min_y),
                ball_collision_vec2(0.0, max_y))) {
            return false;
        }
    }
    if (max_x >= config->room_width_m) {
        if (!ball_rigid_contact_world_append_box_wall_contact(
                contacts,
                contact_count,
                body->id,
                BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE + BALL_ROOM_WALL_RIGHT,
                body->shape.kind,
                ball_collision_vec2(1.0, 0.0),
                max_x - config->room_width_m,
                ball_collision_vec2(config->room_width_m, min_y),
                ball_collision_vec2(config->room_width_m, max_y))) {
            return false;
        }
    }
    if (min_y <= 0.0) {
        if (!ball_rigid_contact_world_append_box_wall_contact(
                contacts,
                contact_count,
                body->id,
                BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE + BALL_ROOM_WALL_FLOOR,
                body->shape.kind,
                ball_collision_vec2(0.0, -1.0),
                -min_y,
                ball_collision_vec2(min_x, 0.0),
                ball_collision_vec2(max_x, 0.0))) {
            return false;
        }
    }
    if (max_y >= config->room_height_m) {
        if (!ball_rigid_contact_world_append_box_wall_contact(
                contacts,
                contact_count,
                body->id,
                BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE + BALL_ROOM_WALL_CEILING,
                body->shape.kind,
                ball_collision_vec2(0.0, 1.0),
                max_y - config->room_height_m,
                ball_collision_vec2(min_x, config->room_height_m),
                ball_collision_vec2(max_x, config->room_height_m))) {
            return false;
        }
    }

    return true;
}

typedef struct BallRigidContactWorldRuntimeSourceCounts2D {
    int proxy_box_contacts;
    int exact_polygon_contacts;
    int rotated_exact_polygon_contacts;
    int mixed_shape_exact_polygon_contacts;
    int compound_exact_polygon_contacts;
    int compound_part_tests;
    int compound_part_contacts;
    int compound_stored_contacts;
    int compound_reduced_contacts;
    int compound_pending_contacts;
} BallRigidContactWorldRuntimeSourceCounts2D;

static bool ball_rigid_contact_world_contact_points_close(
    BallCollisionVec2 a,
    BallCollisionVec2 b,
    double epsilon_m) {
    return fabs(a.x - b.x) <= epsilon_m && fabs(a.y - b.y) <= epsilon_m;
}

static bool ball_rigid_contact_world_contacts_equivalent(
    const BallContactManifold2D* a,
    const BallContactManifold2D* b) {
    if (a == NULL || b == NULL) {
        return false;
    }
    const double epsilon_m = 0.00001;
    if (a->body_a_id != b->body_a_id ||
        a->body_b_id != b->body_b_id ||
        a->shape_a_kind != b->shape_a_kind ||
        a->shape_b_kind != b->shape_b_kind ||
        a->contact_point_count != b->contact_point_count ||
        fabs(a->normal_from_a_to_b.x - b->normal_from_a_to_b.x) > epsilon_m ||
        fabs(a->normal_from_a_to_b.y - b->normal_from_a_to_b.y) > epsilon_m ||
        fabs(a->penetration_depth_m - b->penetration_depth_m) > epsilon_m) {
        return false;
    }
    for (int i = 0; i < a->contact_point_count; ++i) {
        if (!ball_rigid_contact_world_contact_points_close(
                a->contact_points_m[i],
                b->contact_points_m[i],
                epsilon_m)) {
            return false;
        }
    }
    return true;
}

static bool ball_rigid_contact_world_contact_already_stored(
    const BallContactManifold2D* contacts,
    int contact_count,
    const BallContactManifold2D* candidate) {
    if (contacts == NULL || contact_count < 0 || candidate == NULL) {
        return false;
    }
    for (int i = 0; i < contact_count; ++i) {
        if (ball_rigid_contact_world_contacts_equivalent(&contacts[i], candidate)) {
            return true;
        }
    }
    return false;
}

static bool ball_rigid_contact_world_collect_box_pair_contact(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallContactManifold2D* out_contact,
    int* out_contact_count) {
    if (body_a == NULL ||
        body_b == NULL ||
        out_contact == NULL ||
        out_contact_count == NULL ||
        body_a->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        body_b->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        !isfinite(body_a->position_m.x) ||
        !isfinite(body_a->position_m.y) ||
        !isfinite(body_b->position_m.x) ||
        !isfinite(body_b->position_m.y)) {
        return false;
    }

    const double half_width_a = body_a->shape.data.box.half_width_m;
    const double half_height_a = body_a->shape.data.box.half_height_m;
    const double half_width_b = body_b->shape.data.box.half_width_m;
    const double half_height_b = body_b->shape.data.box.half_height_m;
    if (!isfinite(half_width_a) ||
        !isfinite(half_height_a) ||
        !isfinite(half_width_b) ||
        !isfinite(half_height_b) ||
        half_width_a <= 0.0 ||
        half_height_a <= 0.0 ||
        half_width_b <= 0.0 ||
        half_height_b <= 0.0) {
        return false;
    }

    const double min_x_a = body_a->position_m.x - half_width_a;
    const double max_x_a = body_a->position_m.x + half_width_a;
    const double min_y_a = body_a->position_m.y - half_height_a;
    const double max_y_a = body_a->position_m.y + half_height_a;
    const double min_x_b = body_b->position_m.x - half_width_b;
    const double max_x_b = body_b->position_m.x + half_width_b;
    const double min_y_b = body_b->position_m.y - half_height_b;
    const double max_y_b = body_b->position_m.y + half_height_b;
    const double overlap_x = fmin(max_x_a, max_x_b) - fmax(min_x_a, min_x_b);
    const double overlap_y = fmin(max_y_a, max_y_b) - fmax(min_y_a, min_y_b);
    if (overlap_x < 0.0 || overlap_y < 0.0) {
        *out_contact_count = 0;
        return true;
    }

    BallCollisionVec2 normal = ball_collision_vec2(0.0, 0.0);
    double depth = overlap_x;
    BallCollisionVec2 points[2];
    if (overlap_x <= overlap_y) {
        normal = ball_collision_vec2(body_b->position_m.x >= body_a->position_m.x ? 1.0 : -1.0, 0.0);
        const double contact_x = normal.x > 0.0
            ? (max_x_a + min_x_b) * 0.5
            : (min_x_a + max_x_b) * 0.5;
        const double contact_min_y = fmax(min_y_a, min_y_b);
        const double contact_max_y = fmin(max_y_a, max_y_b);
        points[0] = ball_collision_vec2(contact_x, contact_min_y);
        points[1] = ball_collision_vec2(contact_x, contact_max_y);
    } else {
        depth = overlap_y;
        normal = ball_collision_vec2(0.0, body_b->position_m.y >= body_a->position_m.y ? 1.0 : -1.0);
        const double contact_y = normal.y > 0.0
            ? (max_y_a + min_y_b) * 0.5
            : (min_y_a + max_y_b) * 0.5;
        const double contact_min_x = fmax(min_x_a, min_x_b);
        const double contact_max_x = fmin(max_x_a, max_x_b);
        points[0] = ball_collision_vec2(contact_min_x, contact_y);
        points[1] = ball_collision_vec2(contact_max_x, contact_y);
    }

    if (!ball_contact_manifold_init(
            out_contact,
            body_a->id,
            body_b->id,
            body_a->shape.kind,
            body_b->shape.kind,
            normal,
            depth,
            points,
            2)) {
        return false;
    }
    *out_contact_count = 1;
    return true;
}

static bool ball_rigid_contact_world_shape_vertices(
    const BallCollisionShape2D* shape,
    BallCollisionVec2* out_vertices,
    int* out_vertex_count) {
    if (shape == NULL || out_vertices == NULL || out_vertex_count == NULL) {
        return false;
    }

    if (shape->kind == BALL_COLLISION_SHAPE_BOX) {
        const double half_width = shape->data.box.half_width_m;
        const double half_height = shape->data.box.half_height_m;
        if (!isfinite(half_width) ||
            !isfinite(half_height) ||
            half_width <= 0.0 ||
            half_height <= 0.0) {
            return false;
        }
        out_vertices[0] = ball_collision_vec2(shape->offset_m.x - half_width, shape->offset_m.y - half_height);
        out_vertices[1] = ball_collision_vec2(shape->offset_m.x + half_width, shape->offset_m.y - half_height);
        out_vertices[2] = ball_collision_vec2(shape->offset_m.x + half_width, shape->offset_m.y + half_height);
        out_vertices[3] = ball_collision_vec2(shape->offset_m.x - half_width, shape->offset_m.y + half_height);
        *out_vertex_count = 4;
        return true;
    }

    if (shape->kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON &&
        shape->data.polygon.vertex_count >= 3 &&
        shape->data.polygon.vertex_count <= BALL_COLLISION_MAX_POLYGON_VERTICES) {
        for (int i = 0; i < shape->data.polygon.vertex_count; ++i) {
            out_vertices[i] = ball_collision_vec2(
                shape->data.polygon.vertices[i].x + shape->offset_m.x,
                shape->data.polygon.vertices[i].y + shape->offset_m.y);
        }
        *out_vertex_count = shape->data.polygon.vertex_count;
        return true;
    }

    return false;
}

static bool ball_rigid_contact_world_collect_exact_polygon_pair_contact(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallContactManifold2D* out_contact,
    int* out_contact_count) {
    if (body_a == NULL || body_b == NULL || out_contact == NULL || out_contact_count == NULL) {
        return false;
    }

    BallCollisionVec2 vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
    BallCollisionVec2 vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int vertex_count_a = 0;
    int vertex_count_b = 0;
    if (!ball_rigid_contact_world_shape_vertices(&body_a->shape, vertices_a, &vertex_count_a) ||
        !ball_rigid_contact_world_shape_vertices(&body_b->shape, vertices_b, &vertex_count_b)) {
        return false;
    }

    const int contact_count = ball_contact_convex_polygon_polygon(
        body_a->id,
        body_b->id,
        vertices_a,
        vertex_count_a,
        body_a->position_m,
        body_a->angle_rad,
        vertices_b,
        vertex_count_b,
        body_b->position_m,
        body_b->angle_rad,
        out_contact);
    if (contact_count < 0) {
        return false;
    }
    if (contact_count > 0) {
        out_contact->shape_a_kind = body_a->shape.kind;
        out_contact->shape_b_kind = body_b->shape.kind;
    }
    *out_contact_count = contact_count;
    return true;
}

static const BallCollisionCompoundShape2D* ball_rigid_contact_world_runtime_compound_for_body(
    const BallRigidRandomScene2D* scene,
    int body_index) {
    if (scene == NULL ||
        body_index < 0 ||
        body_index >= scene->body_count) {
        return NULL;
    }

    const BallRigidRandomSceneBodyDescriptor2D* descriptor = &scene->bodies[body_index];
    if (descriptor->exact_compound_index < 0 ||
        descriptor->exact_compound_index >= scene->compound_body_count ||
        descriptor->compound_part_count <= 0) {
        return NULL;
    }

    const BallCollisionCompoundShape2D* compound = &scene->compounds[descriptor->exact_compound_index];
    return ball_collision_compound_shape_validate(compound) ? compound : NULL;
}

static bool ball_rigid_contact_world_body_with_shape(
    const BallRigidBody2D* source_body,
    const BallCollisionShape2D* shape,
    BallRigidBody2D* out_body) {
    if (source_body == NULL || shape == NULL || out_body == NULL ||
        !ball_collision_shape_validate(shape)) {
        return false;
    }

    *out_body = *source_body;
    out_body->shape = *shape;
    return ball_rigid_body_validate(out_body);
}

static bool ball_rigid_contact_world_collect_compound_pair_contact(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallCollisionCompoundShape2D* compound_a,
    const BallCollisionCompoundShape2D* compound_b,
    BallContactManifold2D* out_contacts,
    int out_contact_capacity,
    int* out_contact_count,
    BallRigidContactWorldRuntimeSourceCounts2D* source_counts) {
    if (body_a == NULL || body_b == NULL || out_contacts == NULL || out_contact_count == NULL ||
        out_contact_capacity <= 0 ||
        (compound_a == NULL && compound_b == NULL)) {
        return false;
    }

    *out_contact_count = 0;
    int part_tests = 0;
    int part_contacts = 0;
    int stored_contacts = 0;
    int reduced_contacts = 0;

    const int part_count_a = compound_a != NULL ? compound_a->part_count : 1;
    const int part_count_b = compound_b != NULL ? compound_b->part_count : 1;
    for (int part_a = 0; part_a < part_count_a; ++part_a) {
        const BallCollisionShape2D* shape_a =
            compound_a != NULL ? &compound_a->parts[part_a].shape : &body_a->shape;
        if (shape_a->kind != BALL_COLLISION_SHAPE_BOX &&
            shape_a->kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
            continue;
        }
        BallRigidBody2D part_body_a;
        if (!ball_rigid_contact_world_body_with_shape(body_a, shape_a, &part_body_a)) {
            return false;
        }

        for (int part_b = 0; part_b < part_count_b; ++part_b) {
            const BallCollisionShape2D* shape_b =
                compound_b != NULL ? &compound_b->parts[part_b].shape : &body_b->shape;
            if (shape_b->kind != BALL_COLLISION_SHAPE_BOX &&
                shape_b->kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
                continue;
            }
            BallRigidBody2D part_body_b;
            if (!ball_rigid_contact_world_body_with_shape(body_b, shape_b, &part_body_b)) {
                return false;
            }

            ++part_tests;
            BallContactManifold2D part_contact;
            int part_contact_count = 0;
            if (!ball_rigid_contact_world_collect_exact_polygon_pair_contact(
                    &part_body_a,
                    &part_body_b,
                    &part_contact,
                    &part_contact_count)) {
                continue;
            }
            if (part_contact_count > 0) {
                ++part_contacts;
                part_contact.shape_a_kind = body_a->shape.kind;
                part_contact.shape_b_kind = body_b->shape.kind;
                if (ball_rigid_contact_world_contact_already_stored(
                        out_contacts,
                        stored_contacts,
                        &part_contact)) {
                    ++reduced_contacts;
                    continue;
                }
                if (stored_contacts < out_contact_capacity) {
                    out_contacts[stored_contacts] = part_contact;
                    ++stored_contacts;
                }
            }
        }
    }

    *out_contact_count = stored_contacts;
    if (source_counts != NULL) {
        source_counts->compound_part_tests += part_tests;
        source_counts->compound_part_contacts += part_contacts;
        source_counts->compound_stored_contacts += stored_contacts;
        source_counts->compound_reduced_contacts += reduced_contacts;
        if (part_contacts > 0) {
            ++source_counts->compound_exact_polygon_contacts;
        } else if (part_tests == 0) {
            ++source_counts->compound_pending_contacts;
        }
    }
    return true;
}

static bool ball_rigid_contact_world_collect_runtime_pair_contact(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallCollisionCompoundShape2D* compound_a,
    const BallCollisionCompoundShape2D* compound_b,
    BallContactManifold2D* out_contacts,
    int out_contact_capacity,
    int* out_contact_count,
    BallRigidContactWorldRuntimeSourceCounts2D* source_counts,
    bool body_a_compound_source,
    bool body_b_compound_source,
    const char** out_source_detail) {
    if (body_a == NULL || body_b == NULL || out_contacts == NULL || out_contact_count == NULL ||
        out_contact_capacity <= 0) {
        return false;
    }
    *out_contact_count = 0;
    if (out_source_detail != NULL) {
        *out_source_detail = "none";
    }

    if (body_a_compound_source || body_b_compound_source) {
        const bool result = ball_rigid_contact_world_collect_compound_pair_contact(
            body_a,
            body_b,
            compound_a,
            compound_b,
            out_contacts,
            out_contact_capacity,
            out_contact_count,
            source_counts);
        if (result && out_source_detail != NULL) {
            *out_source_detail = *out_contact_count > 0 ? "exact_compound" : "compound_pending";
        }
        return result;
    }

    if (body_a->shape.kind == BALL_COLLISION_SHAPE_BOX &&
        body_b->shape.kind == BALL_COLLISION_SHAPE_BOX) {
        if (!ball_rigid_contact_world_collect_box_pair_contact(
                body_a,
                body_b,
                &out_contacts[0],
                out_contact_count)) {
            return false;
        }
        if (*out_contact_count > 0) {
            *out_contact_count = 1;
        }
        if (*out_contact_count > 0 && source_counts != NULL) {
            ++source_counts->proxy_box_contacts;
        }
        if (*out_contact_count > 0 && out_source_detail != NULL) {
            *out_source_detail = "proxy_aabb";
        }
        return true;
    }

    if ((body_a->shape.kind == BALL_COLLISION_SHAPE_BOX ||
         body_a->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) &&
        (body_b->shape.kind == BALL_COLLISION_SHAPE_BOX ||
         body_b->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON)) {
        if (!ball_rigid_contact_world_collect_exact_polygon_pair_contact(
                body_a,
                body_b,
                &out_contacts[0],
                out_contact_count)) {
            return false;
        }
        if (*out_contact_count > 0) {
            *out_contact_count = 1;
        }
        if (*out_contact_count > 0 && source_counts != NULL) {
            ++source_counts->exact_polygon_contacts;
            if (fabs(body_a->angle_rad) > 0.000001 || fabs(body_b->angle_rad) > 0.000001) {
                ++source_counts->rotated_exact_polygon_contacts;
            }
            if (body_a->shape.kind != body_b->shape.kind) {
                ++source_counts->mixed_shape_exact_polygon_contacts;
            }
        }
        if (*out_contact_count > 0 && out_source_detail != NULL) {
            *out_source_detail = "exact_polygon";
        }
        return true;
    }

    if (source_counts != NULL) {
        ++source_counts->compound_pending_contacts;
    }
    if (out_source_detail != NULL) {
        *out_source_detail = "compound_pending";
    }
    return true;
}

static int ball_rigid_contact_world_count_invalid_bodies(
    const BallRigidBody2D* bodies,
    int body_count) {
    int invalid_count = 0;
    if (bodies == NULL || body_count < 0) {
        return 1;
    }

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        if (!ball_rigid_body_validate(body) ||
            !isfinite(body->position_m.x) ||
            !isfinite(body->position_m.y) ||
            !isfinite(body->velocity_mps.x) ||
            !isfinite(body->velocity_mps.y) ||
            !isfinite(body->angle_rad) ||
            !isfinite(body->angular_velocity_radps)) {
            ++invalid_count;
        }
    }
    return invalid_count;
}

static int ball_rigid_contact_world_count_escaped_bodies(
    const BallRigidBody2D* bodies,
    int body_count,
    double room_width_m,
    double room_height_m) {
    int escaped_count = 0;
    if (bodies == NULL || body_count < 0) {
        return 1;
    }

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        double half_width = 0.0;
        double half_height = 0.0;
        if (!ball_rigid_contact_world_shape_half_extents(body, &half_width, &half_height)) {
            ++escaped_count;
            continue;
        }
        if (body->position_m.x + half_width < -0.01 ||
            body->position_m.x - half_width > room_width_m + 0.01 ||
            body->position_m.y + half_height < -0.01 ||
            body->position_m.y - half_height > room_height_m + 0.01) {
            ++escaped_count;
        }
    }
    return escaped_count;
}

typedef struct BallRigidContactWorldRuntimeCcdPair2D {
    int body_index_a;
    int body_index_b;
    double toi_s;
} BallRigidContactWorldRuntimeCcdPair2D;

static void ball_rigid_contact_world_integrate_runtime_bodies(
    BallRigidBody2D* bodies,
    int body_count,
    double dt_s) {
    if (bodies == NULL || body_count <= 0 || dt_s <= 0.0) {
        return;
    }

    for (int i = 0; i < body_count; ++i) {
        bodies[i].position_m.x += bodies[i].velocity_mps.x * dt_s;
        bodies[i].position_m.y += bodies[i].velocity_mps.y * dt_s;
        bodies[i].angle_rad += bodies[i].angular_velocity_radps * dt_s;
    }
}

static bool ball_rigid_contact_world_pair_contact_count_at_dt(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    double dt_s,
    int* out_contact_count) {
    if (body_a == NULL || body_b == NULL || out_contact_count == NULL || dt_s < 0.0 || !isfinite(dt_s)) {
        return false;
    }

    BallRigidBody2D advanced_a = *body_a;
    BallRigidBody2D advanced_b = *body_b;
    ball_rigid_contact_world_integrate_runtime_bodies(&advanced_a, 1, dt_s);
    ball_rigid_contact_world_integrate_runtime_bodies(&advanced_b, 1, dt_s);

    BallContactManifold2D contact;
    return ball_rigid_contact_world_collect_runtime_pair_contact(
        &advanced_a,
        &advanced_b,
        NULL,
        NULL,
        &contact,
        1,
        out_contact_count,
        NULL,
        false,
        false,
        NULL);
}

static bool ball_rigid_contact_world_runtime_descriptor_has_compound_source(
    const BallRigidRandomScene2D* scene,
    int body_index) {
    if (scene == NULL ||
        body_index < 0 ||
        body_index >= scene->body_count) {
        return false;
    }

    const BallRigidRandomSceneBodyDescriptor2D* descriptor = &scene->bodies[body_index];
    return descriptor->exact_compound_index >= 0 &&
           descriptor->exact_compound_index < scene->compound_body_count &&
           descriptor->compound_part_count > 0 &&
           ball_collision_compound_shape_validate(&scene->compounds[descriptor->exact_compound_index]);
}

static bool ball_rigid_contact_world_find_runtime_ccd_pair(
    const BallRigidBody2D* bodies,
    int body_count,
    double dt_s,
    BallRigidContactWorldRuntimeCcdPair2D* out_pair,
    int* out_candidate_count,
    int* out_discrete_miss_count) {
    if (bodies == NULL ||
        body_count <= 0 ||
        out_pair == NULL ||
        out_candidate_count == NULL ||
        out_discrete_miss_count == NULL ||
        dt_s <= 0.0 ||
        !isfinite(dt_s)) {
        return false;
    }

    memset(out_pair, 0, sizeof(*out_pair));
    out_pair->body_index_a = -1;
    out_pair->body_index_b = -1;
    out_pair->toi_s = dt_s;
    *out_candidate_count = 0;
    *out_discrete_miss_count = 0;

    for (int a = 0; a < body_count; ++a) {
        for (int b = a + 1; b < body_count; ++b) {
            const BallRigidBody2D* body_a = &bodies[a];
            const BallRigidBody2D* body_b = &bodies[b];
            int current_contact_count = 0;
            if (!ball_rigid_contact_world_pair_contact_count_at_dt(
                    body_a,
                    body_b,
                    0.0,
                    &current_contact_count)) {
                return false;
            }
            if (current_contact_count > 0) {
                continue;
            }

            double toi_s = 0.0;
            if (!ball_rigid_contact_world_swept_aabb_pair_toi(body_a, body_b, dt_s, &toi_s)) {
                continue;
            }
            ++(*out_candidate_count);

            int end_contact_count = 0;
            if (!ball_rigid_contact_world_pair_contact_count_at_dt(
                    body_a,
                    body_b,
                    dt_s,
                    &end_contact_count)) {
                return false;
            }
            if (end_contact_count > 0) {
                continue;
            }
            ++(*out_discrete_miss_count);

            if (out_pair->body_index_a < 0 || toi_s < out_pair->toi_s) {
                out_pair->body_index_a = a;
                out_pair->body_index_b = b;
                out_pair->toi_s = toi_s;
            }
        }
    }

    return true;
}

static bool ball_rigid_contact_world_runtime_collect_body_room_contacts(
    const BallRigidRandomSceneConfig2D* config,
    const BallRigidBody2D* body,
    BallContactManifold2D* contacts,
    int* contact_count) {
    if (config == NULL || body == NULL || contacts == NULL || contact_count == NULL) {
        return false;
    }

    if (body->shape.kind == BALL_COLLISION_SHAPE_BOX) {
        return ball_rigid_contact_world_collect_box_room_contacts(config, body, contacts, contact_count);
    }

    if (body->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
        int vertex_count = 0;
        if (!ball_rigid_contact_world_shape_vertices(&body->shape, vertices, &vertex_count)) {
            return false;
        }
        const int capacity = BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D - *contact_count;
        if (capacity < 0) {
            return false;
        }
        const int added = ball_contact_polygon_room_walls(
            body->id,
            BALL_RIGID_CONTACT_WORLD_WALL_BODY_ID_BASE,
            vertices,
            vertex_count,
            body->position_m,
            body->angle_rad,
            config->room_width_m,
            config->room_height_m,
            &contacts[*contact_count],
            capacity);
        if (added < 0) {
            return false;
        }
        *contact_count += added;
        return true;
    }

    return false;
}

static bool ball_rigid_contact_world_runtime_collect_contacts(
    const BallRigidRandomScene2D* scene,
    const BallRigidRandomSceneConfig2D* config,
    const BallRigidBody2D* dynamic_bodies,
    int dynamic_body_count,
    BallRigidBody2D* solver_bodies,
    int* solver_body_count,
    BallContactManifold2D* contacts,
    int* out_contact_count,
    BallRigidContactWorldRuntimeSourceCounts2D* source_counts,
    BallRigidContactWorldDebugSnapshot2D* debug_snapshot) {
    if (config == NULL ||
        dynamic_bodies == NULL ||
        dynamic_body_count <= 0 ||
        solver_bodies == NULL ||
        solver_body_count == NULL ||
        contacts == NULL ||
        out_contact_count == NULL) {
        return false;
    }

    int contact_count = 0;
    *solver_body_count = dynamic_body_count;
    for (int i = 0; i < dynamic_body_count; ++i) {
        solver_bodies[i] = dynamic_bodies[i];
    }

    for (int body_index = 0; body_index < dynamic_body_count; ++body_index) {
        const BallRigidBody2D* body = &dynamic_bodies[body_index];
        const int wall_start = contact_count;
        if (!ball_rigid_contact_world_runtime_collect_body_room_contacts(config, body, contacts, &contact_count)) {
            return false;
        }
        for (int contact_index = wall_start; contact_index < contact_count; ++contact_index) {
            const char* source_detail =
                body->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON ? "exact_polygon" : "proxy_aabb";
            ball_rigid_contact_world_debug_snapshot_append(
                debug_snapshot,
                "wall",
                source_detail,
                &contacts[contact_index]);
            if (!ball_rigid_contact_world_append_static_wall_body(
                    solver_bodies,
                    solver_body_count,
                    contacts[contact_index].body_b_id,
                    ball_rigid_contact_world_contact_average(&contacts[contact_index]))) {
                return false;
            }
        }
    }

    for (int a = 0; a < dynamic_body_count; ++a) {
        for (int b = a + 1; b < dynamic_body_count; ++b) {
            BallContactManifold2D pair_contacts[BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D];
            const BallRigidBody2D* body_a = &dynamic_bodies[a];
            const BallRigidBody2D* body_b = &dynamic_bodies[b];
            int pair_contact_count = 0;
            const bool body_a_compound_source =
                ball_rigid_contact_world_runtime_descriptor_has_compound_source(scene, a);
            const bool body_b_compound_source =
                ball_rigid_contact_world_runtime_descriptor_has_compound_source(scene, b);
            const BallCollisionCompoundShape2D* compound_a =
                ball_rigid_contact_world_runtime_compound_for_body(scene, a);
            const BallCollisionCompoundShape2D* compound_b =
                ball_rigid_contact_world_runtime_compound_for_body(scene, b);
            const char* source_detail = "none";
            if (!ball_rigid_contact_world_collect_runtime_pair_contact(
                    body_a,
                    body_b,
                    compound_a,
                    compound_b,
                    pair_contacts,
                    BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D - contact_count,
                    &pair_contact_count,
                    source_counts,
                    body_a_compound_source,
                    body_b_compound_source,
                    &source_detail)) {
                return false;
            }
            if (pair_contact_count > 0) {
                if (contact_count + pair_contact_count > BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D) {
                    return false;
                }
                for (int pair_contact_index = 0; pair_contact_index < pair_contact_count; ++pair_contact_index) {
                    contacts[contact_count] = pair_contacts[pair_contact_index];
                    ball_rigid_contact_world_debug_snapshot_append(
                        debug_snapshot,
                        "body",
                        source_detail != NULL ? source_detail : "unknown",
                        &pair_contacts[pair_contact_index]);
                    ++contact_count;
                }
            }
        }
    }

    *out_contact_count = contact_count;
    return true;
}

bool ball_rigid_contact_world_runtime_step_random_scene_debug(
    BallRigidRandomSceneRuntime2D* runtime,
    BallRigidContactWorldDebugSnapshot2D* out_debug_snapshot) {
    if (runtime == NULL ||
        runtime->scene.body_count <= 0 ||
        runtime->scene.body_count > BALL_RIGID_RANDOM_SCENE_MAX_BODIES) {
        return false;
    }
    ball_rigid_contact_world_debug_snapshot_reset(out_debug_snapshot, runtime->frame_index);

    BallRigidRandomSceneRiskFrame2D risk_frame;
    if (!ball_rigid_random_scene_risk_frame_init(
            &runtime->scene,
            runtime->bodies,
            runtime->scene.body_count,
            runtime->frame_index,
            &risk_frame)) {
        fprintf(stderr, "contact_world_runtime_step_failed frame=%d stage=risk\n", runtime->frame_index);
        return false;
    }
    ball_rigid_random_scene_runtime_observe_risk(runtime, &risk_frame);

    const double dt_s = runtime->scene.config.fixed_dt_s;
    const double gravity_y = runtime->scene.config.gravity_y_mps2;
    for (int i = 0; i < runtime->scene.body_count; ++i) {
        runtime->bodies[i].velocity_mps.y += gravity_y * dt_s;
    }

    BallRigidContactWorldRuntimeCcdPair2D ccd_pair;
    int ccd_pair_candidates = 0;
    int ccd_pair_discrete_misses = 0;
    if (!ball_rigid_contact_world_find_runtime_ccd_pair(
            runtime->bodies,
            runtime->scene.body_count,
            dt_s,
            &ccd_pair,
            &ccd_pair_candidates,
            &ccd_pair_discrete_misses)) {
        fprintf(stderr, "contact_world_runtime_step_failed frame=%d stage=ccd_pair_scan\n", runtime->frame_index);
        return false;
    }
    runtime->contact_world_ccd_pair_candidate_count += ccd_pair_candidates;
    runtime->contact_world_ccd_pair_discrete_miss_count += ccd_pair_discrete_misses;
    const bool ccd_pair_selected = ccd_pair.body_index_a >= 0 && ccd_pair.body_index_b >= 0;

    BallRigidBody2D solver_bodies[BALL_RIGID_RANDOM_SCENE_MAX_BODIES + BALL_ROOM_WALL_COUNT];
    BallContactManifold2D contacts[BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D];
    int solver_body_count = 0;
    int contact_count = 0;
    BallRigidContactVelocitySolveSummary2D velocity_summary;
    BallRigidContactPositionCorrectionSummary2D position_summary;

    if (ccd_pair_selected) {
        runtime->contact_world_ccd_pair_frame_count += 1;
        ball_rigid_contact_world_integrate_runtime_bodies(
            runtime->bodies,
            runtime->scene.body_count,
            ccd_pair.toi_s);

        BallRigidContactWorldRuntimeSourceCounts2D toi_source_counts = {0};
        if (!ball_rigid_contact_world_runtime_collect_contacts(
                &runtime->scene,
                &runtime->scene.config,
                runtime->bodies,
                runtime->scene.body_count,
                solver_bodies,
                &solver_body_count,
                contacts,
                &contact_count,
                &toi_source_counts,
                out_debug_snapshot)) {
            fprintf(stderr, "contact_world_runtime_step_failed frame=%d stage=ccd_toi_collect_contacts\n", runtime->frame_index);
            return false;
        }
        runtime->contact_world_ccd_pair_toi_contact_count += contact_count;
        runtime->contact_world_ccd_pair_proxy_box_contact_count += toi_source_counts.proxy_box_contacts;
        runtime->contact_world_ccd_pair_exact_polygon_contact_count += toi_source_counts.exact_polygon_contacts;
        runtime->contact_world_ccd_pair_rotated_exact_polygon_contact_count +=
            toi_source_counts.rotated_exact_polygon_contacts;
        runtime->contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count +=
            toi_source_counts.mixed_shape_exact_polygon_contacts;
        runtime->contact_world_ccd_pair_compound_exact_polygon_contact_count +=
            toi_source_counts.compound_exact_polygon_contacts;
        runtime->contact_world_ccd_pair_compound_part_test_count +=
            toi_source_counts.compound_part_tests;
        runtime->contact_world_ccd_pair_compound_part_contact_count +=
            toi_source_counts.compound_part_contacts;
        runtime->contact_world_ccd_pair_compound_stored_contact_count +=
            toi_source_counts.compound_stored_contacts;
        runtime->contact_world_ccd_pair_compound_reduced_contact_count +=
            toi_source_counts.compound_reduced_contacts;
        runtime->contact_world_ccd_pair_compound_pending_count +=
            toi_source_counts.compound_pending_contacts;

        if (contact_count > 0) {
            BallRigidContactSolverConfig2D solver_config = ball_rigid_contact_solver_config_default();
            if (!ball_rigid_contact_solver_solve_velocity(
                    solver_bodies,
                    solver_body_count,
                    contacts,
                    contact_count,
                    solver_config,
                    runtime->scene.config.restitution,
                    runtime->scene.config.friction,
                    &velocity_summary)) {
                fprintf(
                    stderr,
                    "contact_world_runtime_step_failed frame=%d stage=ccd_toi_velocity_solve contacts=%d solver_bodies=%d\n",
                    runtime->frame_index,
                    contact_count,
                    solver_body_count);
                return false;
            }
            for (int i = 0; i < runtime->scene.body_count; ++i) {
                runtime->bodies[i] = solver_bodies[i];
            }
            runtime->total_normal_impulse_kg_mps += velocity_summary.total_normal_impulse_kg_mps;
            runtime->contact_world_ccd_pair_solver_contact_count += contact_count;
            ball_rigid_contact_world_debug_snapshot_set_velocity_summary(
                out_debug_snapshot,
                &velocity_summary);
        }

        const double remaining_dt_s = fmax(0.0, dt_s - ccd_pair.toi_s);
        ball_rigid_contact_world_integrate_runtime_bodies(
            runtime->bodies,
            runtime->scene.body_count,
            remaining_dt_s);

        BallContactManifold2D final_contacts[BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D];
        int final_contact_count = 0;
        if (!ball_rigid_contact_world_runtime_collect_contacts(
                &runtime->scene,
                &runtime->scene.config,
                runtime->bodies,
                runtime->scene.body_count,
                solver_bodies,
                &solver_body_count,
                final_contacts,
                &final_contact_count,
                NULL,
                NULL)) {
            fprintf(stderr, "contact_world_runtime_step_failed frame=%d stage=ccd_final_collect_contacts\n", runtime->frame_index);
            return false;
        }
        if (final_contact_count > 0) {
            if (!ball_rigid_contact_solver_solve_position(
                    solver_bodies,
                    solver_body_count,
                    final_contacts,
                    final_contact_count,
                    ball_rigid_contact_solver_config_default(),
                    &position_summary)) {
                fprintf(
                    stderr,
                    "contact_world_runtime_step_failed frame=%d stage=ccd_final_position_solve contacts=%d solver_bodies=%d\n",
                    runtime->frame_index,
                    final_contact_count,
                    solver_body_count);
                return false;
            }
            for (int i = 0; i < runtime->scene.body_count; ++i) {
                runtime->bodies[i].position_m = solver_bodies[i].position_m;
            }
            if (position_summary.max_depth_before_m > runtime->max_overlap_m) {
                runtime->max_overlap_m = position_summary.max_depth_before_m;
            }
            runtime->total_correction_depth_m += position_summary.total_linear_correction_m;
        }

        runtime->last_contact_count = contact_count;
        runtime->total_contacts_solved += contact_count;
        runtime->escaped_body_count = ball_rigid_contact_world_count_escaped_bodies(
            runtime->bodies,
            runtime->scene.body_count,
            runtime->scene.config.room_width_m,
            runtime->scene.config.room_height_m);
        runtime->invalid_number_count = ball_rigid_contact_world_count_invalid_bodies(
            runtime->bodies,
            runtime->scene.body_count);
        if (runtime->invalid_number_count != 0) {
            fprintf(
                stderr,
                "contact_world_runtime_step_failed frame=%d stage=invalid_numbers invalid=%d\n",
                runtime->frame_index,
                runtime->invalid_number_count);
        }
        runtime->frame_index += 1;
        return runtime->invalid_number_count == 0;
    }

    if (!ball_rigid_contact_world_runtime_collect_contacts(
            &runtime->scene,
            &runtime->scene.config,
            runtime->bodies,
            runtime->scene.body_count,
            solver_bodies,
            &solver_body_count,
            contacts,
            &contact_count,
            NULL,
            out_debug_snapshot)) {
        fprintf(stderr, "contact_world_runtime_step_failed frame=%d stage=collect_contacts\n", runtime->frame_index);
        return false;
    }

    if (contact_count > 0) {
        BallRigidContactSolverConfig2D solver_config = ball_rigid_contact_solver_config_default();
        if (!ball_rigid_contact_solver_solve_velocity(
                solver_bodies,
                solver_body_count,
                contacts,
                contact_count,
                solver_config,
                runtime->scene.config.restitution,
                runtime->scene.config.friction,
                &velocity_summary)) {
            fprintf(
                stderr,
                "contact_world_runtime_step_failed frame=%d stage=velocity_solve contacts=%d solver_bodies=%d\n",
                runtime->frame_index,
                contact_count,
                solver_body_count);
            return false;
        }
        for (int i = 0; i < runtime->scene.body_count; ++i) {
            runtime->bodies[i] = solver_bodies[i];
        }
        runtime->total_normal_impulse_kg_mps += velocity_summary.total_normal_impulse_kg_mps;
        ball_rigid_contact_world_debug_snapshot_set_velocity_summary(out_debug_snapshot, &velocity_summary);
    }

    ball_rigid_contact_world_integrate_runtime_bodies(runtime->bodies, runtime->scene.body_count, dt_s);
    for (int i = 0; i < runtime->scene.body_count; ++i) {
        solver_bodies[i] = runtime->bodies[i];
    }

    if (contact_count > 0) {
        if (!ball_rigid_contact_solver_solve_position(
                solver_bodies,
                solver_body_count,
                contacts,
                contact_count,
                ball_rigid_contact_solver_config_default(),
                &position_summary)) {
            fprintf(
                stderr,
                "contact_world_runtime_step_failed frame=%d stage=position_solve contacts=%d solver_bodies=%d\n",
                runtime->frame_index,
                contact_count,
                solver_body_count);
            return false;
        }
        for (int i = 0; i < runtime->scene.body_count; ++i) {
            runtime->bodies[i].position_m = solver_bodies[i].position_m;
        }
        if (position_summary.max_depth_before_m > runtime->max_overlap_m) {
            runtime->max_overlap_m = position_summary.max_depth_before_m;
        }
        runtime->total_correction_depth_m += position_summary.total_linear_correction_m;
    }

    runtime->last_contact_count = contact_count;
    runtime->total_contacts_solved += contact_count;
    runtime->escaped_body_count = ball_rigid_contact_world_count_escaped_bodies(
        runtime->bodies,
        runtime->scene.body_count,
        runtime->scene.config.room_width_m,
        runtime->scene.config.room_height_m);
    runtime->invalid_number_count = ball_rigid_contact_world_count_invalid_bodies(
        runtime->bodies,
        runtime->scene.body_count);
    if (runtime->invalid_number_count != 0) {
        fprintf(
            stderr,
            "contact_world_runtime_step_failed frame=%d stage=invalid_numbers invalid=%d\n",
            runtime->frame_index,
            runtime->invalid_number_count);
    }
    runtime->frame_index += 1;
    return runtime->invalid_number_count == 0;
}

bool ball_rigid_contact_world_runtime_step_random_scene(
    BallRigidRandomSceneRuntime2D* runtime) {
    return ball_rigid_contact_world_runtime_step_random_scene_debug(runtime, NULL);
}

static bool ball_rigid_contact_world_velocity_solve_init(
    const BallRigidContactWorldCollectionSummary2D* collection,
    BallRigidContactSolverConfig2D solver_config,
    BallRigidContactVelocitySolveSummary2D* out_summary,
    BallRigidContactPositionCorrectionSummary2D* out_position_summary,
    BallRigidContactSleepClassificationSummary2D* out_sleep_summary,
    const char** out_failure_stage) {
    if (collection == NULL || out_summary == NULL || collection->contact_count <= 0) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "velocity_solve_arguments";
        }
        return false;
    }

    BallRigidBody2D bodies[16] = {0};
    BallContactManifold2D contacts[BALL_RIGID_CONTACT_WORLD_MAX_CONTACTS_2D] = {0};
    int body_count = 0;

    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4101,
            0.6,
            0.5,
            ball_collision_vec2(1.0, 0.5),
            ball_collision_vec2(0.0, -1.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4101";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_static_body(
            bodies,
            &body_count,
            9002,
            ball_collision_vec2(0.0, 0.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_9002";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_static_polygon_box_body(
            bodies,
            &body_count,
            4201,
            0.5,
            0.5,
            ball_collision_vec2(2.5, 0.5))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4201";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_polygon_box_body(
            bodies,
            &body_count,
            4202,
            0.5,
            0.5,
            ball_collision_vec2(2.5, 1.5),
            ball_collision_vec2(0.0, -1.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4202";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_static_polygon_box_body(
            bodies,
            &body_count,
            4301,
            0.5,
            0.5,
            ball_collision_vec2(4.0, 0.5))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4301";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_polygon_box_body(
            bodies,
            &body_count,
            4302,
            0.5,
            0.5,
            ball_collision_vec2(4.45, 1.45),
            ball_collision_vec2(0.8, -1.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4302";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4401,
            0.5,
            0.5,
            ball_collision_vec2(5.2, 0.5),
            ball_collision_vec2(1.0, -1.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4401";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4501,
            0.5,
            0.5,
            ball_collision_vec2(6.5, 0.5),
            ball_collision_vec2(1.0, 0.5))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4501";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_static_body(
            bodies,
            &body_count,
            4502,
            ball_collision_vec2(7.5, 0.5))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4502";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_static_body(
            bodies,
            &body_count,
            4601,
            ball_collision_vec2(8.5, 0.5))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4601";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4602,
            0.5,
            0.5,
            ball_collision_vec2(8.5, 1.5),
            ball_collision_vec2(0.0, -1.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4602";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4603,
            0.5,
            0.5,
            ball_collision_vec2(8.5, 2.5),
            ball_collision_vec2(0.0, -2.0))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4603";
        }
        return false;
    }
    if (!ball_rigid_contact_world_add_dynamic_body(
            bodies,
            &body_count,
            4701,
            0.5,
            0.5,
            ball_collision_vec2(10.5, 0.5),
            ball_collision_vec2(0.0, -0.100))) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "body_4701";
        }
        return false;
    }

    for (int i = 0; i < collection->contact_count; ++i) {
        contacts[i] = collection->contacts[i].manifold;
    }

    if (!ball_rigid_contact_solver_solve_velocity(
            bodies,
            body_count,
            contacts,
            collection->contact_count,
            solver_config,
            0.88,
            0.5,
            out_summary)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "solver_prepare_or_iterate";
        }
        return false;
    }
    if (out_position_summary != NULL) {
        for (int i = 0; i < body_count; ++i) {
            if (!bodies[i].is_static) {
                bodies[i].position_m = ball_collision_vec2(
                    bodies[i].position_m.x + bodies[i].velocity_mps.x * (1.0 / 60.0),
                    bodies[i].position_m.y + bodies[i].velocity_mps.y * (1.0 / 60.0));
            }
        }
        if (!ball_rigid_contact_solver_solve_position(
                bodies,
                body_count,
                contacts,
                collection->contact_count,
                solver_config,
                out_position_summary)) {
            if (out_failure_stage != NULL) {
                *out_failure_stage = "position_correction";
            }
            return false;
        }
    }
    if (out_sleep_summary != NULL) {
        if (!ball_rigid_contact_world_sleep_classification_init(
                bodies,
                body_count,
                collection,
                out_position_summary,
                out_sleep_summary)) {
            if (out_failure_stage != NULL) {
                *out_failure_stage = "sleep_classification";
            }
            return false;
        }
    }
    return true;
}

static bool ball_rigid_contact_world_append(
    char* buffer,
    size_t buffer_size,
    size_t* in_out_offset,
    const char* text) {
    if (buffer == NULL || buffer_size == 0 || in_out_offset == NULL || text == NULL) {
        return false;
    }
    if (*in_out_offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *in_out_offset, buffer_size - *in_out_offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *in_out_offset) {
        return false;
    }
    *in_out_offset += (size_t)written;
    return true;
}

static double ball_rigid_contact_world_print_value(double value) {
    return fabs(value) < 0.0005 ? 0.0 : value;
}

bool ball_rigid_contact_world_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidContactWorldSummary2D* out_summary) {
    return ball_rigid_contact_world_summary_init_with_stage(config, out_summary, NULL);
}

bool ball_rigid_contact_world_summary_init_with_stage(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidContactWorldSummary2D* out_summary,
    const char** out_failure_stage) {
    if (out_failure_stage != NULL) {
        *out_failure_stage = "ok";
    }
    if (config == NULL || out_summary == NULL) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "arguments";
        }
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    if (!ball_rigid_random_scene_init(config, &out_summary->scene)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "random_scene_init";
        }
        return false;
    }

    out_summary->solver_config = ball_rigid_contact_solver_config_default();
    out_summary->cache_config = ball_rigid_contact_cache_config_default();
    out_summary->phases.external_forces = 1;
    out_summary->phases.velocity_integration = 1;
    out_summary->phases.contact_generation = 1;
    out_summary->phases.ccd_timing_source = 1;
    out_summary->phases.manifold_preservation = 1;
    out_summary->phases.cache_warm_start = 1;
    out_summary->phases.velocity_solve = 1;
    out_summary->phases.position_integration = 1;
    out_summary->phases.split_position_correction = 1;
    out_summary->phases.sleep_classification = 1;
    out_summary->phases.runtime_readback = 1;
    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->body_count = out_summary->scene.body_count;
    out_summary->default_runtime_changed = 0;
    out_summary->old_step_owner_present = 1;
    out_summary->exact_split_present = 1;
    out_summary->rollback_selector_planned = 1;
    out_summary->module_boundary_ready = 1;
    if (!ball_rigid_contact_world_collection_init(&out_summary->collection)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "contact_collection";
        }
        return false;
    }
    if (!ball_rigid_contact_world_ccd_bridge_init(&out_summary->ccd_bridge)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "ccd_bridge";
        }
        return false;
    }
    if (!ball_rigid_contact_world_ccd_runtime_bridge_init(&out_summary->ccd_bridge)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "ccd_runtime_bridge";
        }
        return false;
    }
    if (!ball_rigid_contact_world_velocity_solve_init(
            &out_summary->collection,
            out_summary->solver_config,
            &out_summary->velocity_solve,
            &out_summary->position_correction,
            &out_summary->sleep_classification,
            out_failure_stage)) {
        if (out_failure_stage != NULL) {
            if (*out_failure_stage == NULL || (*out_failure_stage)[0] == '\0' || strcmp(*out_failure_stage, "ok") == 0) {
                *out_failure_stage = "velocity_solve";
            }
        }
        return false;
    }
    if (!ball_rigid_contact_behavior_diagnostics_init(
            &out_summary->collection,
            &out_summary->velocity_solve,
            &out_summary->position_correction,
            &out_summary->sleep_classification,
            &out_summary->behavior_diagnostics)) {
        if (out_failure_stage != NULL) {
            *out_failure_stage = "behavior_diagnostics";
        }
        return false;
    }
    return true;
}

bool ball_rigid_contact_world_summary_write(
    const BallRigidContactWorldSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    char line[4096];
    const int header = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world profile=%s seed=0x%016llx frames=%d bodies=%d default_runtime_changed=%d old_step_owner_present=%d exact_split_present=%d module_boundary_ready=%d\n",
        summary->scene.config.profile_name != NULL ? summary->scene.config.profile_name : "(null)",
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->body_count,
        summary->default_runtime_changed,
        summary->old_step_owner_present,
        summary->exact_split_present,
        summary->module_boundary_ready);
    if (header < 0 || (size_t)header >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int phases = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_phases external_forces=%d velocity_integration=%d contact_generation=%d ccd_timing_source=%d manifold_preservation=%d cache_warm_start=%d velocity_solve=%d position_integration=%d split_position_correction=%d sleep_classification=%d runtime_readback=%d\n",
        summary->phases.external_forces,
        summary->phases.velocity_integration,
        summary->phases.contact_generation,
        summary->phases.ccd_timing_source,
        summary->phases.manifold_preservation,
        summary->phases.cache_warm_start,
        summary->phases.velocity_solve,
        summary->phases.position_integration,
        summary->phases.split_position_correction,
        summary->phases.sleep_classification,
        summary->phases.runtime_readback);
    if (phases < 0 || (size_t)phases >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int config = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_solver velocity_iterations=%d position_iterations=%d position_slop=%.3fm restitution_threshold=%.3fmps cache_pairs=%d cache_points=%d rollback_selector_planned=%d\n",
        summary->solver_config.velocity_iterations,
        summary->solver_config.position_iterations,
        summary->solver_config.position_slop_m,
        summary->solver_config.restitution_threshold_mps,
        summary->cache_config.max_pairs,
        summary->cache_config.max_points_per_pair,
        summary->rollback_selector_planned);
    if (config < 0 || (size_t)config >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int collection = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_collection fixtures=%d contacts=%d wall_contacts=%d body_contacts=%d one_point=%d two_point=%d max_points=%d solve_mutations=%d\n",
        summary->collection.fixture_count,
        summary->collection.contact_count,
        summary->collection.wall_contact_count,
        summary->collection.body_contact_count,
        summary->collection.one_point_manifold_count,
        summary->collection.two_point_manifold_count,
        summary->collection.max_points_per_manifold,
        summary->collection.solve_mutations);
    if (collection < 0 || (size_t)collection >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int contact_source = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_contact_source contacts=%d proxy_aabb=%d analytic_support=%d exact_polygon=%d exact_compound=%d upgrade_ready=%d\n",
        summary->collection.contact_count,
        summary->collection.proxy_aabb_contact_count,
        summary->collection.analytic_support_contact_count,
        summary->collection.exact_polygon_contact_count,
        summary->collection.exact_compound_contact_count,
        summary->collection.contact_source_upgrade_ready);
    if (contact_source < 0 || (size_t)contact_source >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    char ccd_manifold_summary[512];
    if (!ball_contact_manifold_write_summary(
            &summary->ccd_bridge.staged_contact,
            ccd_manifold_summary,
            sizeof(ccd_manifold_summary))) {
        return false;
    }
    const int ccd_bridge = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_ccd_bridge fixture=high_speed_side_swipe_v1 ready=%d dynamic_pairs=%d discrete_end_contacts=%d discrete_miss=%d toi_contacts=%d exact_polygon=%d solver_contacts=%d solver_points=%d normal_reoriented=%d runtime_default_changed=%d dt=%.6fs toi=%.6fs remaining=%.6fs relative_speed=%.3fmps normal_before=%.3fmps normal_after=%.3fmps restitution_bias=%.3fmps normal_impulse=%.3fkg_mps discrete_overlap=%.3fm %s\n",
        summary->ccd_bridge.fixture_ready,
        summary->ccd_bridge.dynamic_pair_candidates,
        summary->ccd_bridge.discrete_end_contacts,
        summary->ccd_bridge.discrete_miss,
        summary->ccd_bridge.toi_contacts,
        summary->ccd_bridge.exact_polygon_contacts,
        summary->ccd_bridge.solver_contacts,
        summary->ccd_bridge.solver_points,
        summary->ccd_bridge.normal_reoriented,
        summary->ccd_bridge.runtime_default_changed,
        summary->ccd_bridge.frame_dt_s,
        summary->ccd_bridge.toi_s,
        summary->ccd_bridge.remaining_dt_s,
        summary->ccd_bridge.relative_speed_mps,
        summary->ccd_bridge.normal_speed_before_mps,
        summary->ccd_bridge.normal_speed_after_mps,
        summary->ccd_bridge.restitution_bias_mps,
        summary->ccd_bridge.normal_impulse_kg_mps,
        summary->ccd_bridge.max_overlap_after_discrete_m,
        ccd_manifold_summary);
    if (ccd_bridge < 0 || (size_t)ccd_bridge >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int ccd_runtime = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_ccd_runtime_bridge fixture=runtime_pair_source_v1 ready=%d cases=6 frames=%d candidates=%d discrete_misses=%d toi_contacts=%d solver_contacts=%d last_contacts=%d proxy_box_contacts=%d exact_polygon_contacts=%d rotated_exact_polygon_contacts=%d mixed_shape_exact_polygon_contacts=%d compound_exact_polygon_contacts=%d compound_part_tests=%d compound_part_contacts=%d compound_stored_contacts=%d compound_reduced_contacts=%d compound_pending=%d runtime_default_changed=%d\n",
        summary->ccd_bridge.runtime_step_ready,
        summary->ccd_bridge.runtime_step_frames,
        summary->ccd_bridge.runtime_step_pair_candidates,
        summary->ccd_bridge.runtime_step_discrete_misses,
        summary->ccd_bridge.runtime_step_toi_contacts,
        summary->ccd_bridge.runtime_step_solver_contacts,
        summary->ccd_bridge.runtime_step_final_contacts,
        summary->ccd_bridge.runtime_step_proxy_box_contacts,
        summary->ccd_bridge.runtime_step_exact_polygon_contacts,
        summary->ccd_bridge.runtime_step_rotated_exact_polygon_contacts,
        summary->ccd_bridge.runtime_step_mixed_shape_exact_polygon_contacts,
        summary->ccd_bridge.runtime_step_compound_exact_polygon_contacts,
        summary->ccd_bridge.runtime_step_compound_part_tests,
        summary->ccd_bridge.runtime_step_compound_part_contacts,
        summary->ccd_bridge.runtime_step_compound_stored_contacts,
        summary->ccd_bridge.runtime_step_compound_reduced_contacts,
        summary->ccd_bridge.runtime_step_compound_pending_contacts,
        summary->ccd_bridge.runtime_default_changed);
    if (ccd_runtime < 0 || (size_t)ccd_runtime >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->collection.contact_count; ++i) {
        char manifold_summary[512];
        const BallRigidContactWorldContact2D* contact = &summary->collection.contacts[i];
        if (!ball_contact_manifold_write_summary(&contact->manifold, manifold_summary, sizeof(manifold_summary))) {
            return false;
        }
        const int contact_line = snprintf(
            line,
            sizeof(line),
            "rigid_contact_world_contact[%d]=fixture=%s source=%s pre_solve=%d response_deferred=%d %s source_detail=%s\n",
            i,
            contact->fixture_name != NULL ? contact->fixture_name : "(null)",
            contact->source_kind != NULL ? contact->source_kind : "(null)",
            contact->pre_solve,
            contact->response_deferred,
            manifold_summary,
            contact->source_detail != NULL ? contact->source_detail : "(null)");
        if (contact_line < 0 || (size_t)contact_line >= sizeof(line) ||
            !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    const int solve = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_velocity_solve contacts=%d points=%d iterations=%d prepared=%d warm_started=%d normal_points=%d tangent_points=%d friction_clamps=%d angular_changed_bodies=%d manual_angular_edits=%d position_corrections=%d restitution=%.3f restitution_threshold=%.3fmps restitution_bias_points=%d restitution_suppressed=%d friction=%.3f total_normal_impulse=%.3fkg_mps total_abs_tangent_impulse=%.3fkg_mps\n",
        summary->velocity_solve.contact_count,
        summary->velocity_solve.point_count,
        summary->velocity_solve.velocity_iterations,
        summary->velocity_solve.prepared_constraints,
        summary->velocity_solve.warm_started_points,
        summary->velocity_solve.normal_impulse_points,
        summary->velocity_solve.tangent_impulse_points,
        summary->velocity_solve.friction_clamp_count,
        summary->velocity_solve.angular_velocity_changed_bodies,
        summary->velocity_solve.manual_angular_edits,
        summary->velocity_solve.position_corrections,
        summary->velocity_solve.restitution_coefficient,
        summary->velocity_solve.restitution_threshold_mps,
        summary->velocity_solve.restitution_bias_points,
        summary->velocity_solve.restitution_suppressed_points,
        summary->velocity_solve.friction_coefficient,
        summary->velocity_solve.total_normal_impulse_kg_mps,
        summary->velocity_solve.total_abs_tangent_impulse_kg_mps);
    if (solve < 0 || (size_t)solve >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int selected_points[] = {0, 6, 8, 12};
    for (int i = 0; i < 4; ++i) {
        const int point_index = selected_points[i];
        if (point_index < 0 || point_index >= summary->velocity_solve.point_count) {
            return false;
        }
        const BallRigidContactVelocityPointSummary2D* point = &summary->velocity_solve.points[point_index];
        const int point_line = snprintf(
            line,
            sizeof(line),
            "rigid_contact_world_velocity_point[%d]=body_a=%d body_b=%d contact=(%.3f,%.3f)m rA=(%.3f,%.3f)m rB=(%.3f,%.3f)m normal_mass=%.3f tangent_mass=%.3f bias=%.3f restitution_suppressed=%d cached_normal=%.3f cached_tangent=%.3f normal_impulse=%.3fkg_mps tangent_impulse=%.3fkg_mps normal_speed_before=%.3fmps normal_speed_after=%.3fmps tangent_speed_before=%.3fmps tangent_speed_after=%.3fmps\n",
            point_index,
            point->body_a_id,
            point->body_b_id,
            point->contact_point_m.x,
            point->contact_point_m.y,
            point->r_a_m.x,
            point->r_a_m.y,
            point->r_b_m.x,
            point->r_b_m.y,
            point->normal_mass,
            point->tangent_mass,
            point->velocity_bias,
            point->restitution_suppressed,
            point->cached_normal_impulse,
            point->cached_tangent_impulse,
            point->applied_normal_impulse,
            point->applied_tangent_impulse,
            ball_rigid_contact_world_print_value(point->normal_speed_before_mps),
            ball_rigid_contact_world_print_value(point->normal_speed_after_mps),
            ball_rigid_contact_world_print_value(point->tangent_speed_before_mps),
            ball_rigid_contact_world_print_value(point->tangent_speed_after_mps));
        if (point_line < 0 || (size_t)point_line >= sizeof(line) ||
            !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    const int position = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_position_correction contacts=%d points=%d iterations=%d prepared=%d corrected_contacts=%d correction_events=%d manual_velocity_edits=%d angular_position_edits=%d slop=%.3fm max_depth_before=%.3fm max_depth_after=%.3fm total_linear_correction=%.3fm\n",
        summary->position_correction.contact_count,
        summary->position_correction.point_count,
        summary->position_correction.position_iterations,
        summary->position_correction.prepared_constraints,
        summary->position_correction.corrected_contacts,
        summary->position_correction.correction_events,
        summary->position_correction.manual_velocity_edits,
        summary->position_correction.angular_position_edits,
        summary->position_correction.position_slop_m,
        summary->position_correction.max_depth_before_m,
        summary->position_correction.max_depth_after_m,
        summary->position_correction.total_linear_correction_m);
    if (position < 0 || (size_t)position >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const int sleep = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_sleep_classification bodies=%d dynamic=%d evaluated_contacts=%d tracked=%d stable_frame_threshold=%d low_linear=%d low_angular=%d low_overlap=%d support_contacts=%d two_point_supports=%d one_point_supports=%d valid_support=%d sleep_eligible=%d awake_one_point=%d awake_unstable=%d awake_motion=%d asleep_mutations=%d manual_angular_damping=%d linear_threshold=%.3fmps angular_threshold=%.3fradps support_margin_min=%.3fm\n",
        summary->sleep_classification.body_count,
        summary->sleep_classification.dynamic_body_count,
        summary->sleep_classification.evaluated_contacts,
        summary->sleep_classification.tracked_bodies,
        summary->sleep_classification.stable_frame_threshold,
        summary->sleep_classification.low_linear_velocity_bodies,
        summary->sleep_classification.low_angular_velocity_bodies,
        summary->sleep_classification.low_overlap_contacts,
        summary->sleep_classification.support_contacts,
        summary->sleep_classification.two_point_supports,
        summary->sleep_classification.one_point_supports,
        summary->sleep_classification.valid_support_geometry,
        summary->sleep_classification.sleep_eligible_bodies,
        summary->sleep_classification.awake_one_point_support_bodies,
        summary->sleep_classification.awake_unstable_support_bodies,
        summary->sleep_classification.awake_motion_bodies,
        summary->sleep_classification.asleep_mutations,
        summary->sleep_classification.manual_angular_damping,
        summary->sleep_classification.linear_sleep_threshold_mps,
        summary->sleep_classification.angular_sleep_threshold_radps,
        summary->sleep_classification.support_margin_min_m);
    if (sleep < 0 || (size_t)sleep >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sleep_classification.tracked_bodies; ++i) {
        const BallRigidContactSleepBodySummary2D* body = &summary->sleep_classification.bodies[i];
        const int sleep_body = snprintf(
            line,
            sizeof(line),
            "rigid_contact_world_sleep_body[%d]=body=%d fixture=%s points=%d stable_frames=%d low_linear=%d low_angular=%d low_overlap=%d support_valid=%d one_point=%d sleep_eligible=%d awake_reason=%s\n",
            i,
            body->body_id,
            body->fixture_name != NULL ? body->fixture_name : "(null)",
            body->contact_points,
            body->stable_frames,
            body->low_linear_velocity,
            body->low_angular_velocity,
            body->low_overlap,
            body->support_geometry_valid,
            body->one_point_support,
            body->sleep_eligible,
            body->awake_reason != NULL ? body->awake_reason : "(null)");
        if (sleep_body < 0 || (size_t)sleep_body >= sizeof(line) ||
            !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    const int behavior = snprintf(
        line,
        sizeof(line),
        "rigid_contact_world_behavior_diagnostics cases=%d floor_impact_no_bounce=%d restitution_bias_missing_points=%d low_speed_restitution_suppressed=%d friction_clamps=%d proxy_contacts=%d two_point_supports=%d one_point_awake=%d linear_only_position_correction=%d angular_position_correction_missing=%d sleep_hides_solver_errors=%d\n",
        summary->behavior_diagnostics.case_count,
        summary->behavior_diagnostics.floor_impact_no_bounce,
        summary->behavior_diagnostics.restitution_bias_missing_points,
        summary->behavior_diagnostics.low_speed_restitution_suppressed_points,
        summary->behavior_diagnostics.friction_clamp_cases,
        summary->behavior_diagnostics.proxy_contact_cases,
        summary->behavior_diagnostics.two_point_support_cases,
        summary->behavior_diagnostics.one_point_awake_cases,
        summary->behavior_diagnostics.linear_only_position_correction,
        summary->behavior_diagnostics.angular_position_correction_missing,
        summary->behavior_diagnostics.sleep_hides_solver_errors);
    if (behavior < 0 || (size_t)behavior >= sizeof(line) ||
        !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->behavior_diagnostics.case_count; ++i) {
        const BallRigidContactBehaviorDiagnosticCase2D* behavior_case =
            &summary->behavior_diagnostics.cases[i];
        const int behavior_case_line = snprintf(
            line,
            sizeof(line),
            "rigid_contact_world_behavior_case[%d]=name=%s issue=%s body_a=%d body_b=%d points=%d proxy_contact=%d restitution_bias_missing=%d restitution_suppressed=%d friction_clamped=%d linear_only_correction=%d sleep_eligible=%d normal_before=%.3fmps normal_after=%.3fmps restitution_bias=%.3fmps normal_impulse=%.3fkg_mps tangent_before=%.3fmps tangent_after=%.3fmps tangent_impulse=%.3fkg_mps coulomb_limit=%.3fkg_mps next=%s\n",
            i,
            behavior_case->name != NULL ? behavior_case->name : "(null)",
            behavior_case->issue != NULL ? behavior_case->issue : "(null)",
            behavior_case->body_a_id,
            behavior_case->body_b_id,
            behavior_case->contact_points,
            behavior_case->proxy_contact,
            behavior_case->restitution_bias_missing,
            behavior_case->restitution_suppressed,
            behavior_case->friction_clamped,
            behavior_case->linear_only_correction,
            behavior_case->sleep_eligible,
            ball_rigid_contact_world_print_value(behavior_case->normal_speed_before_mps),
            ball_rigid_contact_world_print_value(behavior_case->normal_speed_after_mps),
            ball_rigid_contact_world_print_value(behavior_case->restitution_bias_mps),
            behavior_case->applied_normal_impulse_kg_mps,
            ball_rigid_contact_world_print_value(behavior_case->tangent_speed_before_mps),
            ball_rigid_contact_world_print_value(behavior_case->tangent_speed_after_mps),
            behavior_case->applied_tangent_impulse_kg_mps,
            behavior_case->coulomb_limit_kg_mps,
            behavior_case->next_action != NULL ? behavior_case->next_action : "(null)");
        if (behavior_case_line < 0 || (size_t)behavior_case_line >= sizeof(line) ||
            !ball_rigid_contact_world_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    return ball_rigid_contact_world_append(
        buffer,
        buffer_size,
        &offset,
        "rigid_contact_world_scope runtime_default=unchanged behavior=contact_behavior_diagnostics_only old_random_scene_step=adapter_pending ccd=pair_bridge_runtime_promoted solver=sequential_impulse_velocity_and_split_position cache=warm_start_pending sleep=classification_summary_only split_position=summary_only\n");
}
