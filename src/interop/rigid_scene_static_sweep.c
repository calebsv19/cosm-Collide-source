#include "interop/rigid_scene_static_sweep.h"
#include "physics/collision3d/collision_static_mesh_cast_3d.h"
#include "physics/rigid3d/rigid_static_surface_pair_3d.h"
#include <math.h>
bool ball_rigid_scene_static_sweep_find(
    const BallRigid3DCompoundBody *a, const BallRigid3DCompoundBody *b,
    const BallRigid3DCompoundBody *ea, const BallRigid3DCompoundBody *eb,
    const BallCollisionConvexCastConfig3D *config,
    BallRigidCompoundCastDecision3D *out) {
  bool first = a->static_surface != NULL;
  const BallRigid3DCompoundBody *fixed = first ? a : b, *moving = first ? b : a,
                                *end = first ? eb : ea;
  if (!fixed->static_surface || moving->static_surface ||
      !fixed->body.is_static)
    return false;
  BallCollisionStaticMesh3D mesh = *fixed->static_surface;
  mesh.position_m = fixed->body.position_m;
  mesh.orientation = fixed->body.orientation;
  *out = (BallRigidCompoundCastDecision3D){
      .kind = BALL_COLLISION_CONVEX_CAST_3D_NO_HIT, .toi_fraction = 1};
  for (size_t c = 0; c < moving->compound->child_count; c++) {
    BallCollisionConvexMotion3D motion;
    BallCollisionStaticMeshCastResult3D cast;
    if (!ball_rigid3d_compound_body_child_shape(moving, c,
                                                &motion.start_shape) ||
        !ball_rigid3d_compound_body_child_shape(end, c, &motion.end_shape) ||
        !ball_collision_static_mesh_cast_3d(&motion, &mesh, config, &cast))
      return false;
    if (!cast.hit || cast.toi_fraction >= out->toi_fraction)
      continue;
    BallCollisionVec3 v[3], normal;
    if (!ball_collision_static_mesh_3d_triangle_world(
            &mesh, cast.triangle_index, v, &normal))
      return false;
    BallCollisionVec3 travel = ball_collision_geometry_vec3_sub(
                          end->body.position_m, moving->body.position_m),
                      at = ball_collision_geometry_vec3_add(
                          moving->body.position_m,
                          ball_collision_geometry_vec3_scale(
                              travel, cast.toi_fraction));
    BallRigid3DCompoundBody ma = *a, mb = *b;
    if (!ma.body.is_static)
      ma.body.position_m = at;
    else
      mb.body.position_m = at;
    size_t ca = first ? cast.triangle_index : c,
           cb = first ? c : cast.triangle_index;
    BallGjkShape3D sa, sb;
    BallCollisionVec3 pa, pb;
    double side;
    if (!ball_rigid3d_compound_body_child_shape(&ma, ca, &sa) ||
        !ball_rigid3d_compound_body_child_shape(&mb, cb, &sb) ||
        !ball_rigid3d_static_surface_side(first ? &sb : &sa, v[0], normal,
                                          &side))
      return false;
    normal = ball_collision_geometry_vec3_scale(normal, (side >= 0 ? -1 : 1) *
                                                            (first ? -1 : 1));
    if (!ball_gjk_shape_support_3d(&sa, normal, &pa) ||
        !ball_gjk_shape_support_3d(
            &sb, ball_collision_geometry_vec3_scale(normal, -1), &pb))
      return false;
    double gap = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(pb, pa), normal);
    if (!isfinite(gap) || gap < -1e-12)
      return false;
    *out = (BallRigidCompoundCastDecision3D){
        .kind = BALL_COLLISION_CONVEX_CAST_3D_HIT,
        .child_a = ca,
        .child_b = cb,
        .toi_fraction = cast.toi_fraction,
        .response_normal_valid = true,
        .response_normal_from_a_to_b = normal,
        .support_gap_m = fmax(0, gap)};
  }
  return true;
}
