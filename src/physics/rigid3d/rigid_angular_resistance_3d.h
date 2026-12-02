#ifndef BALL_RIGID_ANGULAR_RESISTANCE_3D_H
#define BALL_RIGID_ANGULAR_RESISTANCE_3D_H
#include "physics/rigid3d/rigid_body_3d.h"

/* Dry contact moment model. A length times normal impulse is an angular
 * impulse (kg m^2/s). Zero lengths preserve the existing contact law. */
typedef struct BallRigid3DAngularResistanceMaterial {
    double rolling_length_m;
    double torsional_length_m;
} BallRigid3DAngularResistanceMaterial;

typedef struct BallRigid3DAngularResistanceResult {
    double rolling_impulse_kg_m2ps;
    double torsional_impulse_kg_m2ps;
    double dissipated_energy_j;
} BallRigid3DAngularResistanceResult;

/* Once per accepted contact solve, using accumulated normal impulse INCLUDING
 * warm start, not the sum of absolute solver corrections. Pair lengths combine
 * by maximum. Opposite angular impulses preserve dynamic-pair angular momentum.
 * Each channel caps its impulse at the zero-relative-speed solution, so it
 * cannot reverse that channel or add kinetic energy. No translational drag,
 * velocity threshold, sleep state or independent dt is introduced.
 * Atomic on failure; static-body bytes are never changed. */
bool ball_rigid3d_apply_angular_resistance(
    BallRigidBody3D *a, BallRigidBody3D *b, BallCollisionVec3 normal,
    double normal_impulse_kg_mps,
    BallRigid3DAngularResistanceMaterial material_a,
    BallRigid3DAngularResistanceMaterial material_b,
    BallRigid3DAngularResistanceResult *result);
#endif
