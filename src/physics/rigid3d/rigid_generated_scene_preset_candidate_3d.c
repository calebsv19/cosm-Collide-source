#include "physics/rigid3d/rigid_generated_scene_preset_candidate_3d.h"

#include <string.h>

typedef struct FrozenBody3D {
    BallCollisionRepresentationFixtureId3D fixture_id;
    uint64_t geometry_hash;
    uint64_t body_hash;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 linear_velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    double mass_kg;
    double restitution;
    double friction;
} FrozenBody3D;

typedef struct FrozenRole3D {
    uint64_t descriptor_digest;
    uint64_t generator_final_state;
    uint32_t attempts_used;
    double initial_gap_m;
    double initial_closing_speed_mps;
    FrozenBody3D bodies[BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D];
} FrozenRole3D;

typedef struct FrozenCandidate3D {
    BallRigidGeneratedScenePresetCandidate3D public_record;
    FrozenRole3D roles[BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D];
} FrozenCandidate3D;

#define V3(x_value, y_value, z_value) \
    { .x = (x_value), .y = (y_value), .z = (z_value) }
#define Q4(w_value, x_value, y_value, z_value) \
    { .w = (w_value), .x = (x_value), .y = (y_value), .z = (z_value) }

static const FrozenCandidate3D CANDIDATES[
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D] = {
    {
        .public_record = {
            .profile_id = "generated_compound_max_deflection_v1",
            .title = "Generated Compound - Maximum Deflection Candidate",
            .purpose_note =
                "Largest compiler-role linear velocity change in the frozen "
                "P41-S3 corpus; C4 crescent versus C0 box.",
            .purpose =
                BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_DEFLECTION,
            .seed = UINT64_C(0x202607270041000e),
            .expected = {
                {UINT64_C(0x107f56b4d88d7d21),
                 UINT64_C(0x269e9877de552938),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
                 411, 4, 1, 0x1.75306bc9f4cacp-1, 0x1.a516d3c81f283p-3},
                {UINT64_C(0x03242f38fbbe3d7b),
                 UINT64_C(0x6e0d760aa2ca20f3),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
                 409, 4, 1, 0x1.7491a5634c82cp-1, 0x1.b397e2381ffd1p-3}
            }
        },
        .roles = {
            {
                UINT64_C(0x107f56b4d88d7d21),
                UINT64_C(0xaaa64ae3eafb8a84), 1,
                0x1.48c6cad4f1895p-1, 0x1.1ef278695603ep+0,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
                     UINT64_C(0x66e09896c84b9019),
                     UINT64_C(0x97b7a4ba80ddc40e),
                     V3(-0x1.2714c62d440f2p+0, -0x1.f273e844c84afp-2,
                        0x1.026366eb733a8p+0),
                     Q4(0x1.9204dd9198267p-1, -0x1.b79b0b7d9f87fp-2,
                        0x1.bc5a7e12fd899p-2, 0x1.ab00d0e4d579ep-4),
                     V3(0x1.2af369c0168b7p-1, 0x1.8a8d951eedf8fp-3,
                        -0x1.3736d8917d774p-2),
                     V3(0x1.0455a4589c141p-1, -0x1.0b29dd9846c14p-1,
                        -0x1.3f2e82b48c883p-1),
                     0x1.e4f9e72fd8637p+0, 0x1.40b750c75f654p-5,
                     0x1.2c912d8d92c34p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
                     UINT64_C(0x72a3fd1c31915523),
                     UINT64_C(0x0f1c140ce1833e37),
                     V3(0x1.cc7561a401aecp+0, 0x1.7288c0c29fe7bp-2,
                        -0x1.04ff0b23905f1p-1),
                     Q4(0x1.44a64e37626e7p-4, 0x1.da80bdaf629dap-1,
                        -0x1.156a0de18993p-3, -0x1.5d7b264f6f294p-2),
                     V3(-0x1.78abf79a9894p-2, -0x1.108cf5767bc67p-3,
                        0x1.8b66fb2d7136dp-3),
                     V3(0x1.f7d0d63fb87cp-3, 0x1.b26d17ad8f4c5p-2,
                        -0x1.78d94c2d87b8p-1),
                     0x1.1d9229429fcf2p+0, 0x1.d6ef91b059287p-3,
                     0x1.a19fee227adap-3}
                }
            },
            {
                UINT64_C(0x03242f38fbbe3d7b),
                UINT64_C(0xaaa64ae3eafb8a84), 1,
                0x1.48c6cad4f1895p-1, 0x1.1ef278695603ep+0,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
                     UINT64_C(0x61b2e1ec2433e2af),
                     UINT64_C(0x97b7a4ba80ddc40e),
                     V3(-0x1.260e5219baaf7p+0, -0x1.f1460ba2bc978p-2,
                        0x1.01dc50506120ap+0),
                     Q4(0x1.9204dd9198267p-1, -0x1.b79b0b7d9f87fp-2,
                        0x1.bc5a7e12fd899p-2, 0x1.ab00d0e4d579ep-4),
                     V3(0x1.2af369c0168b7p-1, 0x1.8a8d951eedf8fp-3,
                        -0x1.3736d8917d774p-2),
                     V3(0x1.0455a4589c141p-1, -0x1.0b29dd9846c14p-1,
                        -0x1.3f2e82b48c883p-1),
                     0x1.e4f9e72fd8637p+0, 0x1.40b750c75f654p-5,
                     0x1.2c912d8d92c34p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
                     UINT64_C(0x72a3fd1c31915523),
                     UINT64_C(0x0f1c140ce1833e37),
                     V3(0x1.cb6eed90784f1p+0, 0x1.715ae42094344p-2,
                        -0x1.03f0dded6c2b6p-1),
                     Q4(0x1.44a64e37626e7p-4, 0x1.da80bdaf629dap-1,
                        -0x1.156a0de18993p-3, -0x1.5d7b264f6f294p-2),
                     V3(-0x1.78abf79a9894p-2, -0x1.108cf5767bc67p-3,
                        0x1.8b66fb2d7136dp-3),
                     V3(0x1.f7d0d63fb87cp-3, 0x1.b26d17ad8f4c5p-2,
                        -0x1.78d94c2d87b8p-1),
                     0x1.1d9229429fcf2p+0, 0x1.d6ef91b059287p-3,
                     0x1.a19fee227adap-3}
                }
            }
        }
    },
    {
        .public_record = {
            .profile_id = "generated_compound_max_rotation_v1",
            .title = "Generated Compound - Maximum Rotation Candidate",
            .purpose_note =
                "Largest compiler-role angular velocity change in the frozen "
                "P41-S3 corpus; C1 L-bracket versus C2 U-channel.",
            .purpose =
                BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_ROTATION,
            .seed = UINT64_C(0x202607270041000a),
            .expected = {
                {UINT64_C(0x8b0618963aa56fd1),
                 UINT64_C(0x1da463fe60ffc5de),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
                 551, 2, 1, 0x1.c1d4bcf3c47dfp-2, 0x1.069ac3ad11182p+0},
                {UINT64_C(0xf0e3c1e3d4d84b28),
                 UINT64_C(0x10b8d5c4ef394df5),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
                 551, 2, 1, 0x1.c1d4bcf3c47dfp-2, 0x1.069ac3ad11183p+0}
            }
        },
        .roles = {
            {
                UINT64_C(0x8b0618963aa56fd1),
                UINT64_C(0xaaa64ae3eafb8a80), 1,
                0x1.0838a573dc739p-1, 0x1.ce48fc282b6bep-1,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
                     UINT64_C(0x98a089cbe316f4c5),
                     UINT64_C(0x8a3552b4edf79413),
                     V3(0x1.5f0b870c49eb2p+0, -0x1.464dbc0314b0dp+0,
                        0x1.76b16d43dbd2cp-3),
                     Q4(0x1.ffa4f9ec39ae3p-1, 0x1.c981bf3f629d4p-8,
                        0x1.2bd2a8f6a054bp-5, 0x1.b5488c015fb8bp-12),
                     V3(-0x1.2b5e3756458f9p-2, 0x1.df8b6dc43618ep-3,
                        0x1.7becbb194587p-7),
                     V3(-0x1.df0f7d82deb2fp-2, -0x1.2f9e3c89c3e4cp-1,
                        0x1.447cda24ff5e5p-1),
                     0x1.860c1ae6e9d9bp-1, 0x1.fefdc752bf28cp-4,
                     0x1.c80c8ebf71556p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
                     UINT64_C(0x4eab5b20b0fc338f),
                     UINT64_C(0x89c9c5c61fdb917d),
                     V3(-0x1.a116646125312p+0, 0x1.8cfda32c3633bp+0,
                        0x1.3e673a23216cp-2),
                     Q4(0x1.2bcd5004a7b4fp-2, 0x1.ac8b8fb4530dfp-1,
                        0x1.a927c877c34c3p-3, -0x1.a6f7b9e512cb9p-2),
                     V3(0x1.469862d96cc48p-2, -0x1.bb7cb3fed689dp-2,
                        -0x1.0d334b1243926p-6),
                     V3(-0x1.2603a5dc742eep-2, 0x1.6675a4128c67fp-1,
                        -0x1.4da309f792b26p-1),
                     0x1.5699138e3f1dbp+0, 0x1.d75c6463818ddp-3,
                     0x1.3279e6c43cd1ap-3}
                }
            },
            {
                UINT64_C(0xf0e3c1e3d4d84b28),
                UINT64_C(0xaaa64ae3eafb8a80), 1,
                0x1.0838a573dc739p-1, 0x1.ce48fc282b6bep-1,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
                     UINT64_C(0x775c114ea53a75da),
                     UINT64_C(0x8a3552b4edf79413),
                     V3(0x1.5f0b870c49eb2p+0, -0x1.464dbc0314b0dp+0,
                        0x1.76b16d43dbd2cp-3),
                     Q4(0x1.ffa4f9ec39ae3p-1, 0x1.c981bf3f629d4p-8,
                        0x1.2bd2a8f6a054bp-5, 0x1.b5488c015fb8bp-12),
                     V3(-0x1.2b5e3756458f9p-2, 0x1.df8b6dc43618ep-3,
                        0x1.7becbb194587p-7),
                     V3(-0x1.df0f7d82deb2fp-2, -0x1.2f9e3c89c3e4cp-1,
                        0x1.447cda24ff5e5p-1),
                     0x1.860c1ae6e9d9bp-1, 0x1.fefdc752bf28cp-4,
                     0x1.c80c8ebf71556p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
                     UINT64_C(0x49ebcf0cc4c51cd6),
                     UINT64_C(0x89c9c5c61fdb917d),
                     V3(-0x1.a116646125312p+0, 0x1.8cfda32c3633bp+0,
                        0x1.3e673a23216cp-2),
                     Q4(0x1.2bcd5004a7b4fp-2, 0x1.ac8b8fb4530dfp-1,
                        0x1.a927c877c34c3p-3, -0x1.a6f7b9e512cb9p-2),
                     V3(0x1.469862d96cc48p-2, -0x1.bb7cb3fed689dp-2,
                        -0x1.0d334b1243926p-6),
                     V3(-0x1.2603a5dc742eep-2, 0x1.6675a4128c67fp-1,
                        -0x1.4da309f792b26p-1),
                     0x1.5699138e3f1dbp+0, 0x1.d75c6463818ddp-3,
                     0x1.3279e6c43cd1ap-3}
                }
            }
        }
    },
    {
        .public_record = {
            .profile_id = "generated_compound_recontact_v1",
            .title = "Generated Compound - Recontact Candidate",
            .purpose_note =
                "Sole representation-divergent episode classification in "
                "the frozen P41-S3 corpus; C4 crescent versus C0 box.",
            .purpose =
                BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_RECONTACT,
            .seed = UINT64_C(0x2026072700410007),
            .expected = {
                {UINT64_C(0x720ee79174443f45),
                 UINT64_C(0x9162730277817240),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_SINGLE_EPISODE_RESPONSE,
                 353, 8, 1, 0x1.15527bd146bb5p-1, 0x1.7014aa485449bp-1},
                {UINT64_C(0x23422b292d28587f),
                 UINT64_C(0x6fb14ad34c1f6dac),
                 BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_MULTI_EPISODE_RESPONSE,
                 373, 28, 2, 0x1.0a3366e86644cp-1, 0x1.afb763759c37cp-1}
            }
        },
        .roles = {
            {
                UINT64_C(0x720ee79174443f45),
                UINT64_C(0xaaa64ae3eafb8a7d), 1,
                0x1.1dba6f0e382ccp-1, 0x1.1a15fcef75972p+0,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
                     UINT64_C(0x66e09896c84b9019),
                     UINT64_C(0x97b7a4ba80ddc40e),
                     V3(-0x1.f25ecd5ead47ap-1, -0x1.b811dca6a8bddp-2,
                        0x1.798fe638ac909p-1),
                     Q4(0x1.e29c1c847145ep-1, -0x1.97409a8fc17b9p-3,
                        -0x1.0731a2d7052b4p-2, -0x1.3ac4aa0cf1a29p-4),
                     V3(0x1.4083b05a4868ap-2, 0x1.eb8532069a56cp-3,
                        -0x1.222bfa2509c0fp-2),
                     V3(0x1.cfd8d40cc434ap-2, -0x1.4d57f02343873p-1,
                        -0x1.1a3bf871ea8e2p-1),
                     0x1.1f4f482093c62p+0, 0x1.a9566af59a7f4p-3,
                     0x1.5de9996ee0b62p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
                     UINT64_C(0x72a3fd1c31915523),
                     UINT64_C(0x0f1c140ce1833e37),
                     V3(0x1.5318b7d0302b5p+0, 0x1.01aed70cf5373p+0,
                        -0x1.37ea3d197f0a4p+0),
                     Q4(0x1.927a70df39356p-1, -0x1.2c42bf12f9f3ap-1,
                        -0x1.dc36177c6b97dp-4, 0x1.41615c69d5595p-3),
                     V3(-0x1.90bc5c816584ap-2, -0x1.4688e62c60bacp-2,
                        0x1.722aec4a8381dp-2),
                     V3(-0x1.74fecbe78c35cp-1, 0x1.616ccb15bd212p-3,
                        0x1.8dee42a6ceb68p-5),
                     0x1.f4d73237015cp+0, 0x1.1a9cca6b9c7p-10,
                     0x1.646c527d19acfp-4}
                }
            },
            {
                UINT64_C(0x23422b292d28587f),
                UINT64_C(0xaaa64ae3eafb8a7d), 1,
                0x1.1dba6f0e382ccp-1, 0x1.1a15fcef75972p+0,
                {
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
                     UINT64_C(0x61b2e1ec2433e2af),
                     UINT64_C(0x97b7a4ba80ddc40e),
                     V3(-0x1.f0bbd08c57c6cp-1, -0x1.b60617bf88e3bp-2,
                        0x1.782b4acebe5e3p-1),
                     Q4(0x1.e29c1c847145ep-1, -0x1.97409a8fc17b9p-3,
                        -0x1.0731a2d7052b4p-2, -0x1.3ac4aa0cf1a29p-4),
                     V3(0x1.4083b05a4868ap-2, 0x1.eb8532069a56cp-3,
                        -0x1.222bfa2509c0fp-2),
                     V3(0x1.cfd8d40cc434ap-2, -0x1.4d57f02343873p-1,
                        -0x1.1a3bf871ea8e2p-1),
                     0x1.1f4f482093c62p+0, 0x1.a9566af59a7f4p-3,
                     0x1.5de9996ee0b62p-3},
                    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
                     UINT64_C(0x72a3fd1c31915523),
                     UINT64_C(0x0f1c140ce1833e37),
                     V3(0x1.52473967056aep+0, 0x1.012be5d32d40ap+0,
                        -0x1.3737ef6487f11p+0),
                     Q4(0x1.927a70df39356p-1, -0x1.2c42bf12f9f3ap-1,
                        -0x1.dc36177c6b97dp-4, 0x1.41615c69d5595p-3),
                     V3(-0x1.90bc5c816584ap-2, -0x1.4688e62c60bacp-2,
                        0x1.722aec4a8381dp-2),
                     V3(-0x1.74fecbe78c35cp-1, 0x1.616ccb15bd212p-3,
                        0x1.8dee42a6ceb68p-5),
                     0x1.f4d73237015cp+0, 0x1.1a9cca6b9c7p-10,
                     0x1.646c527d19acfp-4}
                }
            }
        }
    }
};

#undef Q4
#undef V3

static size_t role_index(BallCollisionRepresentationRole3D role) {
    return role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
        ? 0 : role == BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT
            ? 1 : BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D;
}

static const BallRigidGeneratedSceneShape3D* catalog_shape(
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallCollisionRepresentationFixtureId3D fixture_id) {
    if (!catalog)
        return NULL;
    for (size_t i = 0; i < catalog->shape_count; ++i)
        if (catalog->shapes[i].fixture_id == fixture_id)
            return &catalog->shapes[i];
    return NULL;
}

size_t ball_rigid_generated_scene_preset_candidate_3d_count(void) {
    return BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D;
}

const BallRigidGeneratedScenePresetCandidate3D*
ball_rigid_generated_scene_preset_candidate_3d_get(size_t index) {
    return index < BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D
        ? &CANDIDATES[index].public_record : NULL;
}

const BallRigidGeneratedScenePresetCandidate3D*
ball_rigid_generated_scene_preset_candidate_3d_find(const char* profile_id) {
    if (!profile_id)
        return NULL;
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D; ++i)
        if (!strcmp(profile_id, CANDIDATES[i].public_record.profile_id))
            return &CANDIDATES[i].public_record;
    return NULL;
}

bool ball_rigid_generated_scene_preset_candidate_3d_resolve(
    const BallRigidGeneratedScenePresetCandidate3D* candidate,
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallRigidGeneratedSceneDescriptor3D* output) {
    if (!candidate || !catalog || !output ||
        !ball_rigid_generated_scene_catalog_3d_validate(catalog))
        return false;
    size_t candidate_index =
        BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D;
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D; ++i)
        if (candidate == &CANDIDATES[i].public_record)
            candidate_index = i;
    const size_t selected_role = role_index(catalog->representation_role);
    if (candidate_index >=
            BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D ||
        selected_role >=
            BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D)
        return false;

    const FrozenRole3D* frozen =
        &CANDIDATES[candidate_index].roles[selected_role];
    BallRigidGeneratedSceneDescriptor3D descriptor;
    memset(&descriptor, 0, sizeof(descriptor));
    memcpy(descriptor.schema, BALL_RIGID_GENERATED_SCENE_SCHEMA_3D,
           sizeof(BALL_RIGID_GENERATED_SCENE_SCHEMA_3D));
    memcpy(descriptor.generator_id, BALL_RIGID_GENERATED_SCENE_GENERATOR_3D,
           sizeof(BALL_RIGID_GENERATED_SCENE_GENERATOR_3D));
    memcpy(descriptor.prng_id, BALL_RIGID_GENERATED_SCENE_PRNG_3D,
           sizeof(BALL_RIGID_GENERATED_SCENE_PRNG_3D));
    descriptor.generator_version =
        BALL_RIGID_GENERATED_SCENE_GENERATOR_VERSION_3D;
    descriptor.seed = candidate->seed;
    descriptor.generator_final_state = frozen->generator_final_state;
    descriptor.representation_role = catalog->representation_role;
    descriptor.attempts_used = frozen->attempts_used;
    descriptor.maximum_attempts = BALL_RIGID_GENERATED_SCENE_MAX_ATTEMPTS_3D;
    descriptor.fixed_dt_s = 1.0 / 240.0;
    descriptor.maximum_ticks = BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D;
    descriptor.separation_hold_ticks =
        BALL_RIGID_GENERATED_SCENE_SEPARATION_HOLD_TICKS_3D;
    descriptor.episode_capacity =
        BALL_RIGID_GENERATED_SCENE_EPISODE_CAPACITY_3D;
    descriptor.initial_gap_m = frozen->initial_gap_m;
    descriptor.initial_closing_speed_mps =
        frozen->initial_closing_speed_mps;

    for (size_t i = 0; i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i) {
        const FrozenBody3D* frozen_body = &frozen->bodies[i];
        const BallRigidGeneratedSceneShape3D* shape =
            catalog_shape(catalog, frozen_body->fixture_id);
        if (!shape || shape->geometry_hash != frozen_body->geometry_hash ||
            shape->body_hash != frozen_body->body_hash)
            return false;
        BallRigidGeneratedSceneBodyDescriptor3D* body =
            &descriptor.bodies[i];
        body->body_id = BALL_RIGID_GENERATED_SCENE_BODY_ID_BASE_3D + (int)i;
        body->shape = *shape;
        body->position_m = frozen_body->position_m;
        body->orientation = frozen_body->orientation;
        body->linear_velocity_mps = frozen_body->linear_velocity_mps;
        body->angular_velocity_radps = frozen_body->angular_velocity_radps;
        body->mass_kg = frozen_body->mass_kg;
        body->restitution = frozen_body->restitution;
        body->friction = frozen_body->friction;
    }
    descriptor.descriptor_digest =
        ball_rigid_generated_scene_descriptor_3d_digest(&descriptor);
    if (descriptor.descriptor_digest != frozen->descriptor_digest ||
        !ball_rigid_generated_scene_descriptor_3d_validate(&descriptor))
        return false;
    *output = descriptor;
    return true;
}

static uint64_t hash_bytes(uint64_t hash, const void* bytes, size_t count) {
    const unsigned char* data = bytes;
    for (size_t i = 0; i < count; ++i) {
        hash ^= data[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (i * 8));
    return hash_bytes(hash, bytes, sizeof(bytes));
}

uint64_t ball_rigid_generated_scene_preset_candidate_set_3d_digest(void) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_bytes(hash,
        BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_SCHEMA_3D,
        strlen(BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_SCHEMA_3D));
    hash = hash_u64(hash,
        BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_VERSION_3D);
    hash = hash_u64(hash,
        BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D; ++i) {
        const BallRigidGeneratedScenePresetCandidate3D* candidate =
            &CANDIDATES[i].public_record;
        hash = hash_bytes(hash, candidate->profile_id,
                          strlen(candidate->profile_id));
        hash = hash_u64(hash, candidate->purpose);
        hash = hash_u64(hash, candidate->seed);
        for (size_t role = 0;
             role <
                BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D;
             ++role) {
            const BallRigidGeneratedScenePresetCandidateExpected3D* expected =
                &candidate->expected[role];
            hash = hash_u64(hash, expected->descriptor_digest);
            hash = hash_u64(hash, expected->execution_digest);
            hash = hash_u64(hash, expected->behavior);
            hash = hash_u64(hash, expected->ticks_executed);
            hash = hash_u64(hash, expected->contact_frames);
            hash = hash_u64(hash, expected->episode_count);
        }
    }
    return hash;
}
