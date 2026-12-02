#ifndef BALL_RIGID_COMPOUND_BODY_3D_H
#define BALL_RIGID_COMPOUND_BODY_3D_H
#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_gjk_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"
#include "physics/collision3d/collision_static_mesh_bvh_3d.h"
/* A nonzero verified radius selects one analytical sphere child. The retained
 * compound carries asset provenance/bounds; its triangles do not define sphere
 * collision support, contacts or inertia. Zero preserves the convex path. */
typedef struct BallRigid3DCompoundBody { BallRigidBody3D body; const BallCollisionCompoundAsset3D* compound; double analytic_sphere_radius_m; const BallCollisionStaticMesh3D *static_surface; } BallRigid3DCompoundBody;
bool ball_rigid3d_compound_body_init_dynamic(BallRigid3DCompoundBody*out,int id,const BallCollisionCompoundAsset3D*compound,BallCollisionVec3 center,BallCollisionVec3 velocity,double mass,BallRigidBodyMaterial3D material);
bool ball_rigid3d_compound_body_init_static(BallRigid3DCompoundBody*out,int id,const BallCollisionCompoundAsset3D*compound,BallCollisionVec3 center,BallCollisionQuat3D orientation,BallRigidBodyMaterial3D material);
bool ball_rigid3d_compound_body_validate(const BallRigid3DCompoundBody*body);
bool ball_rigid3d_compound_body_child_shape(const BallRigid3DCompoundBody*body,size_t child_index,BallGjkShape3D*out_shape);
/* Conservative carrier bounds only; never a collision support shape. */
bool ball_rigid3d_compound_body_broad_bounds(const BallRigid3DCompoundBody *body,double padding_m,BallCollisionAabb3D *out);
#endif
