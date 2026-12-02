#include "interop/rigid_scene_contact_resistance.h"
#include "physics/rigid3d/rigid_angular_resistance_3d.h"

static const CoreSceneRigidBinding *binding(const BallRigidSceneRuntime *s, int id) {
    for (size_t i = 0; i < s->contract.binding_count; i++)
        if (s->contract.bindings[i].body_id == (uint32_t)id) return &s->contract.bindings[i];
    return NULL;
}
static BallRigidBody3D *body(BallRigid3DCompoundConstraintWorld *w, int id) {
    for (size_t i = 0; i < w->body_count; i++)
        if (w->bodies[i]->body.id == id) return &w->bodies[i]->body;
    return NULL;
}
bool ball_rigid_scene_apply_contact_resistance(
    const BallRigidSceneRuntime *s, BallRigid3DCompoundConstraintWorld *w) {
    for (size_t i = 0; i < w->last_result.constraints_solved; i++) {
        const BallRigid3DCompoundWorldConstraintResult *c = &w->last_result.constraints[i];
        const CoreSceneRigidBinding *a = binding(s, c->body_a_id), *b = binding(s, c->body_b_id);
        if (!a || !b) return false;
        if (!(a->rolling_resistance_length_m || a->torsional_resistance_length_m ||
              b->rolling_resistance_length_m || b->torsional_resistance_length_m)) continue;
        BallRigid3DAngularResistanceResult result;
        if (!ball_rigid3d_apply_angular_resistance(
                body(w, c->body_a_id), body(w, c->body_b_id), c->manifold.normal_from_a_to_b,
                c->normal_load_impulse_kg_mps,
                (BallRigid3DAngularResistanceMaterial){a->rolling_resistance_length_m, a->torsional_resistance_length_m},
                (BallRigid3DAngularResistanceMaterial){b->rolling_resistance_length_m, b->torsional_resistance_length_m},
                &result)) return false;
    }
    return true;
}
