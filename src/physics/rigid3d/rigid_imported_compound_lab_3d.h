#ifndef BALL_RIGID_IMPORTED_COMPOUND_LAB_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_LAB_3D_H
#include "physics/collision3d/collision_convex_decompose_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"
#include "physics/rigid3d/rigid_compound_contact_3d.h"
#include "physics/rigid3d/rigid_compound_manifold_adapter_3d.h"
#include "physics/rigid3d/rigid_imported_compound_diagnostics_3d.h"
#include "physics/rigid3d/rigid_imported_compound_profiles_3d.h"
#include "physics/rigid3d/rigid_imported_compound_semantics_3d.h"
#include "physics/rigid3d/rigid_motion_plane_constraint_3d.h"
#include "physics/rigid3d/rigid_support_patch_3d.h"

typedef struct BallRigid3DImportedCompoundLabState {
    const char *profile_name;
    const char *title;
    const char *coordinate_system;
    bool native_z_up;
    const BallRigid3DImportedCompoundProfile *source_profile;
    BallRigid3DImportedCompoundProfile effective_profile;
    const BallRigid3DImportedCompoundProfile *profile;
    double dt_s;
    int frame;
    int loop_frame_limit;
    bool gravity_enabled;
    bool expected_contact;
    BallCollisionVec3 gravity_mps2;
    BallCollisionConvexDecomposition3D dynamic_asset;
    BallCollisionConvexDecomposition3D static_asset;
    BallRigid3DCompoundBody dynamic_body;
    BallRigid3DCompoundBody static_body;
    size_t candidate_pairs_last;
    size_t contacts_last;
    size_t contact_frames;
    size_t solver_responses;
    double maximum_penetration_m;
    BallRigid3DContactCache contact_cache;
    BallRigidCompoundContactSet3D latest_contacts;
    BallConvexSupportManifold3D latest_manifold;
    BallRigid3DCompoundManifoldAdapterResult latest_manifold_adapter;
    BallRigid3DConvexManifoldSolverResult latest_solver_result;
    BallRigid3DImportedCompoundDiagnostics diagnostics;
    BallRigid3DImportedCompoundSemantics semantics;
    BallRigid3DMotionPlaneConstraint motion_plane_constraint;
    BallRigid3DSupportPatch latest_support_patch;
    double maximum_support_patch_area_m2;
    size_t full3d_support_patch_frames;
    size_t contact_signature_changes;
    size_t consecutive_contact_frames;
    size_t maximum_consecutive_contact_frames;
    size_t sleep_candidate_frames;
    size_t maximum_sleep_candidate_frames;
    size_t sleep_candidate_resets;
    int sleep_frame;
    int first_sleep_candidate_frame;
    unsigned long contact_signature;
    bool contact_signature_initialized;
    bool sleeping;
} BallRigid3DImportedCompoundLabState;

bool ball_rigid3d_imported_compound_lab_profile(const char *profile_name);
bool ball_rigid3d_imported_compound_lab_init(const char *profile_name, BallRigid3DImportedCompoundLabState *out);
bool ball_rigid3d_imported_compound_lab_reset(BallRigid3DImportedCompoundLabState *state);
bool ball_rigid3d_imported_compound_lab_should_loop_reset(
    const BallRigid3DImportedCompoundLabState *state);
bool ball_rigid3d_imported_compound_lab_step(BallRigid3DImportedCompoundLabState *state);
bool ball_rigid3d_imported_compound_lab_diagnostics_write(
    const BallRigid3DImportedCompoundLabState* state,
    char* buffer,
    size_t buffer_size);
void ball_rigid3d_imported_compound_lab_free(BallRigid3DImportedCompoundLabState *state);
#endif
