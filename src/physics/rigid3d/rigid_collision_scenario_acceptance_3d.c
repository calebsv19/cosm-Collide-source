#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"

BallRigidCollisionScenarioDefectRoute3D
ball_rigid_collision_scenario_defect_route_3d(
    bool initial_state_valid,
    bool reference_passed,
    bool compiler_passed,
    bool physics_passed,
    bool visual_passed) {
    if (!initial_state_valid)
        return BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
    if (reference_passed && !compiler_passed)
        return BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_REPRESENTATION_COMPILER;
    if (!reference_passed && !compiler_passed)
        return BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_SOLVER_CONTACT;
    if (physics_passed && !visual_passed)
        return BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_RENDERER_PRESENTATION;
    return BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_NONE;
}

bool ball_rigid_collision_scenario_acceptance_3d_finalize(
    BallRigidCollisionScenarioAcceptance3D* a) {
    if (!a || !a->required_checks || (a->passed_checks & ~a->required_checks))
        return false;
    a->status = a->passed_checks == a->required_checks
        ? BALL_RIGID_COLLISION_SCENARIO_ACCEPTANCE_3D_PASS
        : BALL_RIGID_COLLISION_SCENARIO_ACCEPTANCE_3D_FAIL;
    return true;
}
