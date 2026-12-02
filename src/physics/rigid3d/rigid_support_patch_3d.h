#ifndef BALL_RIGID_SUPPORT_PATCH_3D_H
#define BALL_RIGID_SUPPORT_PATCH_3D_H

#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"

#include <stdbool.h>
#include <stddef.h>

typedef struct BallRigid3DSupportPatch {
    size_t point_count;
    size_t unique_point_count;
    size_t hull_point_count;
    double projected_area_m2;
    double center_margin_m;
    bool non_collinear;
    bool center_inside;
    bool supporting_face_derived;
    bool temporal_contact_derived;
} BallRigid3DSupportPatch;

/* Projects an unreduced set of simultaneous support points onto an explicit
 * support plane. Compound bodies can retain differently oriented child
 * contacts here even when the impulse manifold is reduced to one normal. */
bool ball_rigid3d_support_points_analyze(
    const BallCollisionVec3* points_m,
    size_t point_count,
    BallCollisionVec3 support_normal,
    BallCollisionVec3 body_center_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch);

/* Projects the contact manifold onto its support plane, builds the bounded
 * convex hull, and classifies whether the projected body center is supported
 * by a real area patch rather than only a point or edge. */
bool ball_rigid3d_support_patch_analyze(
    const BallConvexSupportManifold3D* manifold,
    BallCollisionVec3 body_center_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch);

/* Reconstructs the body's lowest supporting face from immutable compound hull
 * vertices when a reduced solver manifold cannot retain the face area. */
bool ball_rigid3d_compound_supporting_face_patch(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    double plane_tolerance_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch);

/* Builds a bounded four-point manifold from the same exact transformed face.
 * Returns false unless the selected patch has area and contains the projected
 * center, so point and edge contacts remain solver contacts rather than being
 * promoted into false support. */
bool ball_rigid3d_compound_supporting_face_manifold(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    BallCollisionVec3 normal_from_a_to_b,
    double plane_tolerance_m,
    double penetration_depth_m,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DSupportPatch* out_patch);

#endif
