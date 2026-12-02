#include "physics/rigid3d/rigid_compound_scene_pair_room_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
#include "physics/rigid3d/rigid_generated_scene_batch_3d.h"
#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"

static uint64_t hash_byte(uint64_t hash, unsigned char value) {
    return (hash ^ value) * UINT64_C(1099511628211);
}
static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    for (size_t i = 0; i < 8; ++i)
        hash = hash_byte(hash, (unsigned char)(value >> (i * 8)));
    return hash;
}
static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}
static uint64_t hash_vec3(uint64_t hash, BallCollisionVec3 value) {
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}
static uint64_t hash_quat(uint64_t hash, BallCollisionQuat3D value) {
    hash = hash_double(hash, value.w);
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}
static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}
static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x + b.x, a.y + b.y, a.z + b.z};
}
static double correction(const BallRigid3DCompoundWorldStepResult* step) {
    double value = step->maximum_split_correction_m;
    for (size_t i = 0; i < step->constraints_solved; ++i)
        value = fmax(value, step->constraints[i].solver.position_correction_m);
    return value;
}

uint64_t ball_rigid_compound_scene_pair_room_spec_3d_digest(
    const BallRigidCompoundScenePairRoomSpec3D* spec) {
    if (!spec)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, spec->schema_version);
    hash = hash_u64(hash, spec->wall_count);
    hash = hash_double(hash, spec->fixed_dt_s);
    hash = hash_u64(hash, spec->maximum_ticks);
    hash = hash_vec3(hash, spec->dynamic_translation_m);
    for (size_t i = 0; i < BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D; ++i) {
        const BallRigidCompoundScenePairRoomWall3D* wall = &spec->walls[i];
        hash = hash_u64(hash, (uint64_t)wall->body_id);
        hash = hash_vec3(hash, wall->center_m);
        hash = hash_vec3(hash, wall->half_extent_m);
        hash = hash_double(hash, wall->restitution);
        hash = hash_double(hash, wall->friction);
    }
    return hash;
}

bool ball_rigid_compound_scene_pair_room_spec_3d_validate(
    const BallRigidCompoundScenePairRoomSpec3D* spec) {
    if (!spec || strcmp(spec->schema, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SCHEMA_3D) ||
        spec->schema_version != 1 ||
        strcmp(spec->room_id, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ID_3D) ||
        spec->wall_count != BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D ||
        spec->fixed_dt_s != 1.0 / 240.0 || !spec->maximum_ticks ||
        spec->maximum_ticks > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D ||
        !finite_vec3(spec->dynamic_translation_m))
        return false;
    for (size_t i = 0; i < spec->wall_count; ++i) {
        const BallRigidCompoundScenePairRoomWall3D* wall = &spec->walls[i];
        if (wall->body_id != BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D +
                (int)i || !finite_vec3(wall->center_m) ||
            !finite_vec3(wall->half_extent_m) || wall->half_extent_m.x <= 0 ||
            wall->half_extent_m.y <= 0 || wall->half_extent_m.z <= 0 ||
            !isfinite(wall->restitution) || !isfinite(wall->friction) ||
            wall->restitution < 0 || wall->restitution > 1 || wall->friction < 0)
            return false;
    }
    return spec->spec_digest == ball_rigid_compound_scene_pair_room_spec_3d_digest(spec);
}

bool ball_rigid_compound_scene_pair_room_default_spec_3d(
    BallRigidCompoundScenePairRoomSpec3D* output) {
    if (!output)
        return false;
    BallRigidCompoundScenePairRoomSpec3D spec;
    memset(&spec, 0, sizeof(spec));
    snprintf(spec.schema, sizeof(spec.schema), "%s",
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SCHEMA_3D);
    spec.schema_version = 1;
    snprintf(spec.room_id, sizeof(spec.room_id), "%s",
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ID_3D);
    spec.wall_count = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D;
    spec.fixed_dt_s = 1.0 / 240.0;
    spec.maximum_ticks = BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D;
    spec.dynamic_translation_m = (BallCollisionVec3){0, 5, 0};
    const BallCollisionVec3 centers[6] = {{0,-.5,0},{0,10.5,0},{-8.5,5,0},
        {8.5,5,0},{0,5,-6.5},{0,5,6.5}};
    const BallCollisionVec3 halves[6] = {{8,.5,6},{8,.5,6},{.5,5,6},
        {.5,5,6},{8,5,.5},{8,5,.5}};
    for (size_t i = 0; i < spec.wall_count; ++i) {
        spec.walls[i] = (BallRigidCompoundScenePairRoomWall3D){
            BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D + (int)i,
            centers[i], halves[i], .42, .36};
    }
    spec.spec_digest = ball_rigid_compound_scene_pair_room_spec_3d_digest(&spec);
    *output = spec;
    return true;
}

bool ball_rigid_compound_scene_pair_room_wall_contact_proof_spec_3d(
    BallRigidCompoundScenePairRoomSpec3D* output) {
    if (!ball_rigid_compound_scene_pair_room_default_spec_3d(output))
        return false;
    /* Keep the established six-plane room footprint and lower only the
     * ceiling far enough for the canonical source-mesh pair to produce an
     * isolated wall episode. The default room remains unchanged. */
    output->walls[1].center_m.y = 7.5;
    for (size_t i = 2; i < 6; ++i) {
        output->walls[i].center_m.y = 3.5;
        output->walls[i].half_extent_m.y = 3.5;
    }
    output->spec_digest = ball_rigid_compound_scene_pair_room_spec_3d_digest(output);
    return ball_rigid_compound_scene_pair_room_spec_3d_validate(output);
}

static bool build_box_asset(const char* id, BallCollisionVec3 half,
                            BallCollisionConvexAsset3D* convex,
                            BallCollisionCompoundAsset3D* compound) {
    const BallCollisionVec3 points[8] = {
        {-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},
        {half.x,half.y,-half.z},{-half.x,half.y,-half.z},
        {-half.x,-half.y,half.z},{half.x,-half.y,half.z},
        {half.x,half.y,half.z},{-half.x,half.y,half.z}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    BallCollisionCompoundAsset3DFailure compound_failure;
    BallCollisionCompoundChild3D child = {
        .child_id = "pair_room_wall_box", .asset = convex,
        .local_orientation = {1,0,0,0}};
    return ball_collision_convex_hull_build_3d_from_points(
        id, points, 8, convex, &hull_failure) &&
        ball_collision_compound_asset_3d_build(id, &child, 1, true, compound,
            &compound_failure);
}

static const BallCollisionRepresentationArtifact3D* find_artifact(
    const BallRigidGeneratedSceneShape3D* shape,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D]) {
    const char* role = shape ? ball_rigid_generated_scene_role_3d_name(
        shape->representation_role) : NULL;
    if (!shape || !artifacts || !role)
        return NULL;
    for (size_t i = 0; i < BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D; ++i) {
        const BallCollisionRepresentationArtifact3D* artifact = artifacts[i];
        if (!artifact || strcmp(artifact->metadata.calibration_id,
                shape->calibration_id))
            continue;
        if (!strcmp(artifact->metadata.role_id, role) &&
            !strcmp(artifact->metadata.manifest_sha256, shape->manifest_sha256) &&
            !strcmp(artifact->metadata.source_asset_id, shape->source_asset_id) &&
            !strcmp(artifact->metadata.source_sha256, shape->source_sha256) &&
            artifact->metadata.geometry_hash == shape->geometry_hash &&
            artifact->metadata.body_hash == shape->body_hash &&
            ball_collision_compound_asset_3d_validate(&artifact->owned.compound))
            return artifact;
    }
    return NULL;
}

static bool pair_overlaps(const BallRigid3DCompoundBody* a,
                          const BallRigid3DCompoundBody* b, bool* overlap) {
    if (!a || !b || !overlap)
        return false;
    *overlap = false;
    for (size_t i = 0; i < a->compound->child_count; ++i) {
        BallGjkShape3D shape_a;
        if (!ball_rigid3d_compound_body_child_shape(a, i, &shape_a))
            return false;
        for (size_t j = 0; j < b->compound->child_count; ++j) {
            BallGjkShape3D shape_b;
            BallConvexPenetrationResult3D query;
            if (!ball_rigid3d_compound_body_child_shape(b, j, &shape_b) ||
                !ball_convex_penetration_3d(&shape_a, &shape_b, 64, &query))
                return false;
            if (query.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
                *overlap = true;
                return true;
            }
        }
    }
    return true;
}

void ball_rigid_compound_scene_pair_room_result_3d_init(
    BallRigidCompoundScenePairRoomResult3D* result) {
    if (result)
        memset(result, 0, sizeof(*result));
}
void ball_rigid_compound_scene_pair_room_result_3d_free(
    BallRigidCompoundScenePairRoomResult3D* result) {
    if (!result)
        return;
    free(result->frames);
    memset(result, 0, sizeof(*result));
}

static uint64_t result_digest(const BallRigidCompoundScenePairRoomResult3D* result) {
    if (!result)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, result->pair_request_digest);
    hash = hash_u64(hash, result->room_spec_digest);
    hash = hash_u64(hash, result->accepted);
    hash = hash_u64(hash, result->failure);
    hash = hash_u64(hash, result->exact_initial_clearance);
    hash = hash_u64(hash, result->finite_state);
    hash = hash_u64(hash, result->capacity_pressure);
    hash = hash_u64(hash, result->contact_provenance_complete);
    hash = hash_u64(hash, result->ticks_executed);
    hash = hash_u64(hash, result->tested_body_pairs);
    hash = hash_u64(hash, result->static_static_skips);
    hash = hash_u64(hash, result->maximum_retained_contacts);
    hash = hash_u64(hash, result->maximum_constraints_solved);
    for (size_t i = 0; i < 2; ++i)
        hash = hash_u64(hash, result->dynamic_child_masks[i]);
    hash = hash_u64(hash, result->contacted_static_wall_mask);
    hash = hash_double(hash, result->maximum_penetration_m);
    hash = hash_double(hash, result->maximum_position_correction_m);
    hash = hash_double(hash, result->maximum_normal_impulse_kg_mps);
    hash = hash_u64(hash, result->frame_count);
    for (size_t i = 0; i < result->frame_count; ++i) {
        const BallRigidCompoundScenePairRoomFrame3D* frame = &result->frames[i];
        hash = hash_u64(hash, frame->tick);
        for (size_t j = 0; j < 2; ++j) {
            const BallRigidCompoundScenePairRoomTransform3D* body = &frame->bodies[j];
            hash = hash_u64(hash, (uint64_t)body->body_id);
            hash = hash_vec3(hash, body->position_m);
            hash = hash_quat(hash, body->orientation);
            hash = hash_vec3(hash, body->linear_velocity_mps);
            hash = hash_vec3(hash, body->angular_velocity_radps);
            hash = hash_u64(hash, frame->dynamic_child_masks[j]);
        }
        hash = hash_u64(hash, frame->dynamic_pair_contact);
        hash = hash_u64(hash, frame->static_wall_contact_mask);
        hash = hash_u64(hash, frame->retained_contacts);
    }
    return hash;
}

bool ball_rigid_compound_scene_pair_room_result_3d_validate(
    const BallRigidCompoundScenePairRoomResult3D* result) {
    if (!result)
        return false;
    if (!result->accepted)
        return result->frames == NULL && result->frame_count == 0 &&
            result->result_digest != 0;
    if (!result->pair_request_digest || !result->room_spec_digest ||
        !result->exact_initial_clearance || !result->finite_state ||
        result->capacity_pressure || !result->contact_provenance_complete ||
        result->failure != BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONE ||
        !result->ticks_executed || !result->frames ||
        result->frame_count != (size_t)result->ticks_executed + 1 ||
        result->tested_body_pairs != (uint64_t)result->ticks_executed * 28 ||
        result->static_static_skips != (uint64_t)result->ticks_executed * 15)
        return false;
    return result->result_digest == result_digest(result);
}

static void capture_frame(BallRigidCompoundScenePairRoomFrame3D* frame,
                          uint64_t tick,
                          const BallRigid3DCompoundBody bodies[2]) {
    frame->tick = tick;
    for (size_t i = 0; i < 2; ++i) {
        frame->bodies[i].body_id = bodies[i].body.id;
        frame->bodies[i].position_m = bodies[i].body.position_m;
        frame->bodies[i].orientation = bodies[i].body.orientation;
        frame->bodies[i].linear_velocity_mps = bodies[i].body.velocity_mps;
        frame->bodies[i].angular_velocity_radps = bodies[i].body.angular_velocity_radps;
    }
}

static bool collect_contacts(const BallRigid3DCompoundWorldStepResult* step,
                             const BallRigid3DCompoundBody bodies[2],
                             BallRigidCompoundScenePairRoomFrame3D* frame,
                             BallRigidCompoundScenePairRoomResult3D* result) {
    for (size_t i = 0; i < step->constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &step->constraints[i];
        const int a = constraint->body_a_id;
        const int b = constraint->body_b_id;
        const bool pair = (a == bodies[0].body.id && b == bodies[1].body.id) ||
            (a == bodies[1].body.id && b == bodies[0].body.id);
        if (pair)
            frame->dynamic_pair_contact = true;
        for (size_t j = 0; j < constraint->contacts.contact_count; ++j) {
            const BallRigidCompoundContactPoint3D* contact =
                &constraint->contacts.contacts[j];
            for (size_t dynamic = 0; dynamic < 2; ++dynamic) {
                const int dynamic_id = bodies[dynamic].body.id;
                if (a == dynamic_id && contact->child_a < 64) {
                    frame->dynamic_child_masks[dynamic] |= UINT64_C(1) << contact->child_a;
                    result->dynamic_child_masks[dynamic] |= UINT64_C(1) << contact->child_a;
                } else if (b == dynamic_id && contact->child_b < 64) {
                    frame->dynamic_child_masks[dynamic] |= UINT64_C(1) << contact->child_b;
                    result->dynamic_child_masks[dynamic] |= UINT64_C(1) << contact->child_b;
                }
            }
            const int static_id = a >= BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D ? a :
                b >= BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D ? b : -1;
            if (static_id >= BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D) {
                const int index = static_id - BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D;
                if (index < 0 || index >= BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_COUNT_3D)
                    return false;
                frame->static_wall_contact_mask |= (uint8_t)(1U << index);
                result->contacted_static_wall_mask |= (uint8_t)(1U << index);
            }
        }
    }
    return true;
}

static void reject(BallRigidCompoundScenePairRoomResult3D* result,
                   BallRigidCompoundScenePairRoomFailure3D failure) {
    result->accepted = false;
    result->failure = failure;
    result->result_digest = result_digest(result);
}

/* Incremental domain ownership shares the exact batch solver implementation.
 * Borrowed source assets must outlive this owner.  All access is caller-thread
 * only; publication clients copy frames before exposing them elsewhere. */
struct BallRigidCompoundScenePairRoomOwner3D {
    BallRigid3DCompoundBody bodies[2], walls[6];
    BallCollisionConvexAsset3D convex[6];
    BallCollisionCompoundAsset3D compounds[6];
    BallRigid3DCompoundConstraintWorld* world;
    BallRigid3DCompoundWorldStepResult* step;
    BallRigid3DCompoundWorldConfig config;
    BallRigidCompoundScenePairRoomSpec3D spec;
    BallRigidCompoundScenePairRoomResult3D result;
};
void ball_rigid_compound_scene_pair_room_owner_destroy_3d(
    BallRigidCompoundScenePairRoomOwner3D* owner) {
    if (!owner) return;
    for (size_t i=0;i<6;++i) {
        ball_collision_compound_asset_3d_free(&owner->compounds[i]);
        ball_collision_convex_asset_3d_free(&owner->convex[i]);
    }
    free(owner->world); free(owner->step);
    ball_rigid_compound_scene_pair_room_result_3d_free(&owner->result);
    free(owner);
}
bool ball_rigid_compound_scene_pair_room_owner_create_3d(
    const BallRigidCompoundSceneRequest3D* pair_request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallCollisionRepresentationArtifact3D* const artifacts[5],
    bool reverse_registration, BallRigidCompoundScenePairRoomOwner3D** output,
    BallRigidCompoundScenePairRoomFailure3D* failure) {
    if (!output || !failure) return false;
    *output=NULL; *failure=BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_INPUT;
    if (!pair_request || !artifacts ||
        !ball_rigid_compound_scene_request_3d_validate(pair_request,NULL)) return false;
    BallRigidCompoundScenePairRoomOwner3D* owner=calloc(1,sizeof(*owner));
    if (!owner) return false;
    BallRigidCompoundScenePairRoomResult3D result={0}; result.finite_state=true;
    result.pair_request_digest = pair_request->request_digest;
    if (!ball_rigid_compound_scene_pair_room_spec_3d_validate(room_spec)) {
        *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_SPEC; goto failed;
    }
    result.room_spec_digest = room_spec->spec_digest;
    const BallRigidGeneratedSceneDescriptor3D* descriptor =
        &pair_request->resolved_pair;
    const BallCollisionRepresentationArtifact3D* assets[2] = {
        find_artifact(&descriptor->bodies[0].shape, artifacts),
        find_artifact(&descriptor->bodies[1].shape, artifacts)};
    if (!assets[0] || !assets[1]) {
        *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_ARTIFACT; goto failed;
    }
    BallRigid3DCompoundBody* bodies = owner->bodies;
    memset(bodies, 0, sizeof(owner->bodies));
    for (size_t i = 0; i < 2; ++i) {
        const BallRigidGeneratedSceneBodyDescriptor3D* source = &descriptor->bodies[i];
        if (!ball_rigid3d_compound_body_init_dynamic(&bodies[i], source->body_id,
                &assets[i]->owned.compound, add(source->position_m,
                    room_spec->dynamic_translation_m), source->linear_velocity_mps,
                source->mass_kg, ball_rigid_body_material_3d(source->restitution,
                    source->friction))) {
            *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_BODY; goto failed;
        }
        bodies[i].body.orientation = source->orientation;
        bodies[i].body.angular_velocity_radps = source->angular_velocity_radps;
        if (!ball_rigid3d_compound_body_validate(&bodies[i])) {
            *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_BODY; goto failed;
        }
    }
    BallCollisionConvexAsset3D* convex = owner->convex;
    BallCollisionCompoundAsset3D* compounds = owner->compounds;
    BallRigid3DCompoundBody* walls = owner->walls;
    memset(convex, 0, sizeof(owner->convex));
    memset(compounds, 0, sizeof(owner->compounds));
    memset(walls, 0, sizeof(owner->walls));
    bool room_built = true;
    for (size_t i = 0; i < 6; ++i) {
        char id[64];
        snprintf(id, sizeof(id), "phase43_pair_room_wall_%zu", i);
        room_built &= build_box_asset(id, room_spec->walls[i].half_extent_m,
            &convex[i], &compounds[i]) &&
            ball_rigid3d_compound_body_init_static(&walls[i], room_spec->walls[i].body_id,
                &compounds[i], room_spec->walls[i].center_m,
                ball_collision_quat3d_identity(), ball_rigid_body_material_3d(
                    room_spec->walls[i].restitution, room_spec->walls[i].friction));
    }
    bool overlap = false;
    if (room_built)
        room_built = pair_overlaps(&bodies[0], &bodies[1], &overlap) && !overlap;
    for (size_t dynamic = 0; room_built && dynamic < 2; ++dynamic)
        for (size_t wall = 0; room_built && wall < 6; ++wall)
            room_built = pair_overlaps(&bodies[dynamic], &walls[wall], &overlap) && !overlap;
    if (!room_built) {
        *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_INITIAL_CLEARANCE; goto failed;
    }
    result.exact_initial_clearance = true;
    BallRigid3DCompoundConstraintWorld* world = owner->world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = owner->step = malloc(sizeof(*step));
    if (!world || !step) {
        goto failed;
    }
    ball_rigid3d_compound_constraint_world_init(world);
    bool added = true;
    for (size_t index = 0; index < 8; ++index) {
        const size_t ordered = reverse_registration ? 7 - index : index;
        BallRigid3DCompoundBody* body = ordered < 2 ? &bodies[ordered] :
            &walls[ordered - 2];
        added &= ball_rigid3d_compound_constraint_world_add_body(world, body);
    }
    if (!added) {
        *failure = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_WORLD; goto failed;
    }
    result.frames = calloc((size_t)room_spec->maximum_ticks + 1, sizeof(*result.frames));
    if (!result.frames) {
        goto failed;
    }
    result.frame_count = 1;
    capture_frame(&result.frames[0], 0, bodies);
    const double characteristic = fmax(.01, fmin(
        descriptor->bodies[0].shape.bounding_radius_m,
        descriptor->bodies[1].shape.bounding_radius_m));
    BallRigid3DCompoundWorldConfig config = ball_rigid3d_compound_world_default_config();
    const BallCollisionVec3 floor_half = room_spec->walls[0].half_extent_m;
    if (floor_half.x <= floor_half.y && floor_half.x <= floor_half.z)
        config.support_up = ball_collision_vec3(1.0, 0.0, 0.0);
    else if (floor_half.y <= floor_half.z)
        config.support_up = ball_collision_vec3(0.0, 1.0, 0.0);
    else
        config.support_up = ball_collision_vec3(0.0, 0.0, 1.0);
    config.contact_anchor_scale = config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic * 1e-8);
    config.pair_solver.position_slop_m = characteristic * .0005;
    config.pair_solver.max_position_correction_m = characteristic * .05;
    config.deep_overlap_threshold_m = characteristic * .05;
    config.split_max_correction_m = characteristic * .025;
    config.finalize_static_overlap_velocity = false;
    owner->spec=*room_spec; owner->config=config; owner->result=result;
    *failure=BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONE;
    *output=owner; return true;
failed:
    free(result.frames);
    ball_rigid_compound_scene_pair_room_owner_destroy_3d(owner); return false;
}
bool ball_rigid_compound_scene_pair_room_owner_step_3d(
    BallRigidCompoundScenePairRoomOwner3D* owner) {
    if (!owner || owner->result.failure ||
        owner->result.ticks_executed>=owner->spec.maximum_ticks) return false;
    BallRigidCompoundScenePairRoomResult3D result=owner->result;
    BallRigid3DCompoundBody* bodies=owner->bodies;
    BallRigid3DCompoundConstraintWorld* world=owner->world;
    BallRigid3DCompoundWorldStepResult* step=owner->step;
    const BallRigidCompoundScenePairRoomSpec3D* room_spec=&owner->spec;
    BallRigid3DCompoundWorldConfig config=owner->config;
    const uint32_t tick=result.ticks_executed+1;
        for (size_t i = 0; i < 2; ++i) {
            bodies[i].body.position_m = add(bodies[i].body.position_m,
                (BallCollisionVec3){bodies[i].body.velocity_mps.x * room_spec->fixed_dt_s,
                    bodies[i].body.velocity_mps.y * room_spec->fixed_dt_s,
                    bodies[i].body.velocity_mps.z * room_spec->fixed_dt_s});
            if (!ball_rigid_body_integrate_orientation_3d(&bodies[i].body,
                    room_spec->fixed_dt_s))
                result.finite_state = false;
        }
        if (!result.finite_state || !ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) {
            reject(&result, result.finite_state ?
                BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_WORLD :
                BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONFINITE);
            owner->result.failure=result.failure; return false;
        }
        result.ticks_executed = tick;
        result.tested_body_pairs += step->tested_body_pairs;
        result.static_static_skips += step->static_static_skips;
        result.maximum_retained_contacts = result.maximum_retained_contacts >
            step->retained_contacts ? result.maximum_retained_contacts : step->retained_contacts;
        result.maximum_constraints_solved = result.maximum_constraints_solved >
            step->constraints_solved ? result.maximum_constraints_solved : step->constraints_solved;
        result.maximum_penetration_m = fmax(result.maximum_penetration_m,
            step->maximum_penetration_m);
        result.maximum_position_correction_m = fmax(result.maximum_position_correction_m,
            correction(step));
        result.maximum_normal_impulse_kg_mps = fmax(result.maximum_normal_impulse_kg_mps,
            step->solved_impulse_kg_mps);
        result.capacity_pressure |= step->capacity_pressure || step->dropped_contacts > 0;
        BallRigidCompoundScenePairRoomFrame3D* frame = &result.frames[result.frame_count++];
        capture_frame(frame, tick, bodies);
        frame->retained_contacts = step->retained_contacts;
        if (!collect_contacts(step, bodies, frame, &result)) {
            reject(&result, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_ACCOUNTING);
            owner->result.failure=result.failure; return false;
        }
        if (!ball_rigid3d_compound_body_validate(&bodies[0]) ||
            !ball_rigid3d_compound_body_validate(&bodies[1])) {
            result.finite_state = false;
            reject(&result, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_NONFINITE);
            owner->result.failure=result.failure; return false;
        }
        if (result.capacity_pressure) {
            reject(&result, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_CAPACITY);
            owner->result.failure=result.failure; return false;
        }
        if (step->tested_body_pairs != 28 || step->static_static_skips != 15) {
            reject(&result, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_FAILURE_3D_ACCOUNTING);
            owner->result.failure=result.failure; return false;
        }
    result.contact_provenance_complete=true;
    owner->result=result; return true;
}
bool ball_rigid_compound_scene_pair_room_owner_copy_frame_3d(
    const BallRigidCompoundScenePairRoomOwner3D* owner,
    BallRigidCompoundScenePairRoomFrame3D* frame) {
    if (!owner || !frame || !owner->result.frame_count) return false;
    *frame=owner->result.frames[owner->result.frame_count-1]; return true;
}
const BallRigid3DCompoundWorldStepResult*
ball_rigid_compound_scene_pair_room_owner_contacts_3d(
    const BallRigidCompoundScenePairRoomOwner3D* owner) {
    return owner && owner->result.ticks_executed ? owner->step : NULL;
}
bool ball_rigid_compound_scene_pair_room_owner_copy_result_3d(
    const BallRigidCompoundScenePairRoomOwner3D* owner,
    BallRigidCompoundScenePairRoomResult3D* output) {
    if (!owner || !output || !owner->result.ticks_executed) return false;
    BallRigidCompoundScenePairRoomResult3D result=owner->result;
    result.frames=malloc(result.frame_count*sizeof(*result.frames));
    if (!result.frames) return false;
    memcpy(result.frames,owner->result.frames,result.frame_count*sizeof(*result.frames));
    result.accepted=true; result.result_digest=result_digest(&result);
    if (!ball_rigid_compound_scene_pair_room_result_3d_validate(&result)) {
        free(result.frames); return false;
    }
    *output=result; return true;
}

bool ball_rigid_compound_scene_pair_room_execute_3d(
    const BallRigidCompoundSceneRequest3D* pair_request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallCollisionRepresentationArtifact3D* const artifacts[5],
    bool reverse_registration, BallRigidCompoundScenePairRoomResult3D* output) {
    if (!output) return false;
    BallRigidCompoundScenePairRoomOwner3D* owner=NULL;
    BallRigidCompoundScenePairRoomFailure3D failure;
    if (!ball_rigid_compound_scene_pair_room_owner_create_3d(pair_request,
            room_spec,artifacts,reverse_registration,&owner,&failure)) {
        BallRigidCompoundScenePairRoomResult3D result={.finite_state=true};
        if (pair_request && ball_rigid_compound_scene_request_3d_validate(pair_request,NULL)) {
            result.pair_request_digest=pair_request->request_digest;
            if (ball_rigid_compound_scene_pair_room_spec_3d_validate(room_spec))
                result.room_spec_digest=room_spec->spec_digest;
        }
        reject(&result,failure); *output=result; return true;
    }
    bool ok=true;
    for (uint32_t tick=0;ok && tick<room_spec->maximum_ticks;++tick)
        ok=ball_rigid_compound_scene_pair_room_owner_step_3d(owner);
    if (ok) ok=ball_rigid_compound_scene_pair_room_owner_copy_result_3d(owner,output);
    else {
        BallRigidCompoundScenePairRoomResult3D result=owner->result;
        result.frames=NULL; result.frame_count=0;
        reject(&result,owner->result.failure);
        *output=result;
    }
    ball_rigid_compound_scene_pair_room_owner_destroy_3d(owner); return true;
}

static uint64_t elapsed_cpu_ns(clock_t start) {
    const clock_t elapsed = clock() - start;
    return elapsed <= 0 || CLOCKS_PER_SEC <= 0 ? 0 :
        (uint64_t)elapsed * UINT64_C(1000000000) / CLOCKS_PER_SEC;
}
static bool result_equal(const BallRigidCompoundScenePairRoomResult3D* a,
                         const BallRigidCompoundScenePairRoomResult3D* b) {
    return a && b && a->result_digest == b->result_digest &&
        a->accepted == b->accepted && a->failure == b->failure;
}
uint64_t ball_rigid_compound_scene_pair_room_corpus_manifest_3d_digest(
    const BallRigidCompoundScenePairRoomCorpusManifest3D* manifest) {
    if (!manifest)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, manifest->schema_version);
    hash = hash_u64(hash, manifest->room_spec_digest);
    hash = hash_u64(hash, manifest->cell_count);
    for (size_t i = 0; i < manifest->cell_count; ++i) {
        const BallRigidCompoundScenePairRoomCorpusCell3D* cell = &manifest->cells[i];
        hash = hash_u64(hash, cell->seed);
        hash = hash_u64(hash, cell->representation_role);
        hash = hash_u64(hash, cell->classification);
        hash = hash_u64(hash, cell->pair_request_digest);
        hash = hash_u64(hash, cell->baseline_result_digest);
        hash = hash_u64(hash, cell->repeat_result_digest);
        hash = hash_u64(hash, cell->reversed_result_digest);
        hash = hash_u64(hash, cell->failure);
        hash = hash_u64(hash, cell->ticks_executed);
        hash = hash_u64(hash, cell->tested_body_pairs);
        hash = hash_u64(hash, cell->static_static_skips);
        hash = hash_u64(hash, cell->maximum_retained_contacts);
        hash = hash_u64(hash, cell->contacted_static_wall_mask);
    }
    return hash;
}
bool ball_rigid_compound_scene_pair_room_corpus_manifest_3d_validate(
    const BallRigidCompoundScenePairRoomCorpusManifest3D* manifest) {
    if (!manifest || strcmp(manifest->schema,
            BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SCHEMA_3D) ||
        manifest->schema_version != 1 || strcmp(manifest->corpus_id,
            BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_ID_3D) ||
        manifest->cell_count != BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CELL_COUNT_3D)
        return false;
    BallRigidCompoundScenePairRoomSpec3D spec;
    if (!ball_rigid_compound_scene_pair_room_default_spec_3d(&spec) ||
        manifest->room_spec_digest != spec.spec_digest)
        return false;
    size_t counts[BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CLASS_COUNT_3D] = {0};
    uint64_t work = 0;
    size_t maximum_contacts = 0;
    for (size_t i = 0; i < manifest->cell_count; ++i) {
        const BallRigidCompoundScenePairRoomCorpusCell3D* cell = &manifest->cells[i];
        const size_t role = i / BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SEED_COUNT_3D;
        const size_t seed = i % BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SEED_COUNT_3D;
        if (role >= 2 || cell->representation_role != (BallCollisionRepresentationRole3D)role ||
            cell->seed != ball_rigid_generated_scene_batch_seed_3d(seed) ||
            (size_t)cell->classification >=
                BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CLASS_COUNT_3D)
            return false;
        ++counts[cell->classification];
        work += cell->ticks_executed * 3;
        maximum_contacts = maximum_contacts > cell->maximum_retained_contacts ?
            maximum_contacts : cell->maximum_retained_contacts;
    }
    return !memcmp(counts, manifest->classification_counts, sizeof(counts)) &&
        work == manifest->total_work_ticks &&
        maximum_contacts == manifest->maximum_retained_contacts &&
        manifest->manifest_digest ==
            ball_rigid_compound_scene_pair_room_corpus_manifest_3d_digest(manifest);
}
bool ball_rigid_compound_scene_pair_room_corpus_run_3d(
    const BallRigidCompoundScenePairRoomCorpusRoleInput3D roles[2],
    BallRigidCompoundScenePairRoomCorpusManifest3D* output) {
    if (!roles || !output)
        return false;
    BallRigidCompoundScenePairRoomSpec3D spec;
    if (!ball_rigid_compound_scene_pair_room_default_spec_3d(&spec))
        return false;
    BallRigidCompoundScenePairRoomCorpusManifest3D manifest;
    memset(&manifest, 0, sizeof(manifest));
    snprintf(manifest.schema, sizeof(manifest.schema), "%s",
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_SCHEMA_3D);
    manifest.schema_version = 1;
    snprintf(manifest.corpus_id, sizeof(manifest.corpus_id), "%s",
        BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_ID_3D);
    manifest.room_spec_digest = spec.spec_digest;
    manifest.cell_count = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_CELL_COUNT_3D;
    for (size_t role = 0; role < 2; ++role) {
        if (!roles[role].catalog || !roles[role].artifacts ||
            !ball_rigid_generated_scene_catalog_3d_validate(roles[role].catalog) ||
            roles[role].catalog->representation_role !=
                (BallCollisionRepresentationRole3D)role)
            return false;
        for (size_t seed = 0; seed < 8; ++seed) {
            BallRigidCompoundScenePairRoomCorpusCell3D* cell = &manifest.cells[role * 8 + seed];
            cell->seed = ball_rigid_generated_scene_batch_seed_3d(seed);
            cell->representation_role = (BallCollisionRepresentationRole3D)role;
            const BallRigidGeneratedSceneGeneratorConfig3D config =
                ball_rigid_generated_scene_generator_default_config_3d(cell->seed,
                    cell->representation_role);
            BallRigidGeneratedSceneDescriptor3D descriptor;
            BallRigidGeneratedSceneFailure3D generation_failure;
            BallRigidCompoundSceneRequest3D request;
            const bool input_ok = ball_rigid_generated_scene_generate_3d(&config,
                roles[role].catalog, &descriptor, &generation_failure) &&
                ball_rigid_compound_scene_request_3d_from_generated(&descriptor, &request) &&
                ball_rigid_compound_scene_request_3d_validate(&request, NULL);
            BallRigidCompoundScenePairRoomResult3D first, repeat, reversed;
            ball_rigid_compound_scene_pair_room_result_3d_init(&first);
            ball_rigid_compound_scene_pair_room_result_3d_init(&repeat);
            ball_rigid_compound_scene_pair_room_result_3d_init(&reversed);
            const clock_t start = clock();
            const bool executed = input_ok &&
                ball_rigid_compound_scene_pair_room_execute_3d(&request, &spec,
                    roles[role].artifacts, false, &first) &&
                ball_rigid_compound_scene_pair_room_execute_3d(&request, &spec,
                    roles[role].artifacts, false, &repeat) &&
                ball_rigid_compound_scene_pair_room_execute_3d(&request, &spec,
                    roles[role].artifacts, true, &reversed);
            cell->profile_cpu_ns = elapsed_cpu_ns(start);
            if (input_ok)
                cell->pair_request_digest = request.request_digest;
            if (!input_ok)
                cell->classification = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_INPUT_3D;
            else if (!executed || !first.accepted)
                cell->classification = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_EXECUTION_3D;
            else if (!result_equal(&first, &repeat) || !result_equal(&first, &reversed))
                cell->classification = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_REJECTED_DETERMINISM_3D;
            else
                cell->classification = BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_CORPUS_ACCEPTED_3D;
            if (executed) {
                cell->baseline_result_digest = first.result_digest;
                cell->repeat_result_digest = repeat.result_digest;
                cell->reversed_result_digest = reversed.result_digest;
                cell->failure = first.failure;
                cell->ticks_executed = first.ticks_executed;
                cell->tested_body_pairs = first.tested_body_pairs;
                cell->static_static_skips = first.static_static_skips;
                cell->maximum_retained_contacts = first.maximum_retained_contacts;
                cell->contacted_static_wall_mask = first.contacted_static_wall_mask;
            }
            ++manifest.classification_counts[cell->classification];
            manifest.total_work_ticks += cell->ticks_executed * 3;
            manifest.maximum_retained_contacts = manifest.maximum_retained_contacts >
                cell->maximum_retained_contacts ? manifest.maximum_retained_contacts :
                cell->maximum_retained_contacts;
            ball_rigid_compound_scene_pair_room_result_3d_free(&reversed);
            ball_rigid_compound_scene_pair_room_result_3d_free(&repeat);
            ball_rigid_compound_scene_pair_room_result_3d_free(&first);
        }
    }
    manifest.manifest_digest =
        ball_rigid_compound_scene_pair_room_corpus_manifest_3d_digest(&manifest);
    if (!ball_rigid_compound_scene_pair_room_corpus_manifest_3d_validate(&manifest))
        return false;
    *output = manifest;
    return true;
}
const char* ball_rigid_compound_scene_pair_room_failure_3d_name(
    BallRigidCompoundScenePairRoomFailure3D failure) {
    static const char* const names[] = {"none", "input", "spec", "artifact",
        "initial_clearance", "body", "world", "nonfinite", "capacity", "accounting"};
    return (size_t)failure < sizeof(names) / sizeof(names[0]) ? names[failure] : "unknown";
}
const char* ball_rigid_compound_scene_pair_room_corpus_class_3d_name(
    BallRigidCompoundScenePairRoomCorpusClass3D classification) {
    static const char* const names[] = {"accepted", "rejected_input",
        "rejected_execution", "rejected_determinism"};
    return (size_t)classification < sizeof(names) / sizeof(names[0]) ?
        names[classification] : "unknown";
}
