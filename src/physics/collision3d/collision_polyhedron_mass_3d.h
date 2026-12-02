#ifndef BALL_COLLISION_POLYHEDRON_MASS_3D_H
#define BALL_COLLISION_POLYHEDRON_MASS_3D_H

#include <stdbool.h>
#include "physics/collision3d/collision_mesh_source_3d.h"

typedef struct BallCollisionMat3D { double m[3][3]; } BallCollisionMat3D;
typedef struct BallCollisionPolyhedronMass3D {
    double signed_volume_m3, volume_m3, density_kg_m3, mass_kg;
    BallCollisionVec3 center_of_mass_m;
    BallCollisionMat3D inertia_origin_kg_m2, inertia_center_kg_m2;
} BallCollisionPolyhedronMass3D;

bool ball_collision_polyhedron_mass_3d_compute(const BallCollisionMeshSource3D* source, double mass_kg, BallCollisionPolyhedronMass3D* out_properties);
bool ball_collision_polyhedron_mass_3d_validate(const BallCollisionPolyhedronMass3D* properties);

#endif
