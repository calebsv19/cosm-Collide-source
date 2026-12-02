#include "physics/rigid3d/rigid_collision_scenario_s2_3d.h"

#include <math.h>
#include <stdio.h>

static BallCollisionQuat3D quat_axis_angle(BallCollisionVec3 axis, double angle) {
    const double length = sqrt(ball_collision_geometry_vec3_dot(axis, axis));
    if (!(length > 0.0)) return ball_collision_quat3d_identity();
    const double scale = sin(angle * .5) / length;
    return (BallCollisionQuat3D){cos(angle * .5), axis.x*scale,
        axis.y*scale, axis.z*scale};
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a,
                                    BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

bool ball_rigid_collision_scenario_s2_descriptor_3d(
    BallRigidCollisionScenarioS2Case3D contact_case,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS2Descriptor3D* output) {
    if (!output || contact_case < BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE ||
        contact_case >= BALL_RIGID_COLLISION_SCENARIO_S2_3D_CASE_COUNT ||
        !ball_rigid_collision_scenario_s1_descriptor_3d(role, &output->drop))
        return false;
    output->contact_case = contact_case;
    output->drop.base.kind = BALL_RIGID_COLLISION_SCENARIO_3D_S2_EDGE_CORNER_DROP;
    output->drop.initial_clearance_relative = .4;
    output->drop.restitution = .28;
    output->drop.friction = .45;
    output->drop.maximum_penetration_relative = .04;
    output->drop.maximum_correction_relative = .04;
    output->minimum_angular_speed_radps = .1;
    output->minimum_orientation_change_rad = .005;
    output->minimum_primary_axis_speed_radps = .08;
    output->minimum_secondary_axis_speed_radps =
        contact_case == BALL_RIGID_COLLISION_SCENARIO_S2_3D_CORNER ? .03 : 0.0;
    if (contact_case == BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE) {
        output->drop.initial_orientation = quat_axis_angle(
            ball_collision_vec3(0.0, 0.0, 1.0), .45);
    } else {
        output->drop.initial_orientation = quat_mul(
            quat_axis_angle(ball_collision_vec3(1.0, 0.0, 0.0), .37),
            quat_axis_angle(ball_collision_vec3(0.0, 0.0, 1.0), .41));
    }
    snprintf(output->drop.base.scenario_id,
             sizeof(output->drop.base.scenario_id), "s2_v1_C0_%s_%s_drop",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output",
             contact_case == BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE
                 ? "edge" : "corner");
    return ball_rigid_collision_scenario_s2_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s2_z_up_descriptor_3d(
    BallRigidCollisionScenarioS2Case3D contact_case,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS2Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s2_descriptor_3d(
            contact_case, role, output))
        return false;
    output->drop.base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->drop.base.scenario_version = 2;
    output->drop.base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->drop.base.placement_axis = 2;
    output->drop.gravity_mps2 = (BallCollisionVec3){0.0, 0.0, -9.81};
    if (contact_case == BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE) {
        output->drop.initial_orientation = quat_axis_angle(
            ball_collision_vec3(0.0, -1.0, 0.0), .45);
    } else {
        output->drop.initial_orientation = quat_mul(
            quat_axis_angle(ball_collision_vec3(1.0, 0.0, 0.0), .37),
            quat_axis_angle(ball_collision_vec3(0.0, -1.0, 0.0), .41));
    }
    snprintf(output->drop.base.scenario_id,
             sizeof(output->drop.base.scenario_id), "s2_z_up_v2_C0_%s_%s_drop",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output",
             contact_case == BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE
                 ? "edge" : "corner");
    return ball_rigid_collision_scenario_s2_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s2_descriptor_validate_3d(
    const BallRigidCollisionScenarioS2Descriptor3D* d) {
    return d && d->drop.base.kind ==
        BALL_RIGID_COLLISION_SCENARIO_3D_S2_EDGE_CORNER_DROP &&
        d->contact_case >= BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE &&
        d->contact_case < BALL_RIGID_COLLISION_SCENARIO_S2_3D_CASE_COUNT &&
        d->minimum_angular_speed_radps > 0.0 &&
        d->minimum_orientation_change_rad > 0.0 &&
        d->minimum_primary_axis_speed_radps > 0.0 &&
        d->minimum_secondary_axis_speed_radps >= 0.0;
}

bool ball_rigid_collision_scenario_s2_run_3d(
    const BallRigidCollisionScenarioS2Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS2Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS2Result3D result = {0};
    result.descriptor = *descriptor;
    if (!ball_rigid_collision_scenario_s2_descriptor_validate_3d(descriptor)) {
        result.acceptance.required_checks =
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    BallRigidCollisionScenarioS1Result3D drop_result;
    if (!ball_rigid_collision_scenario_drop_run_3d(
            &descriptor->drop, set, &drop_result))
        return false;
    result.trace = drop_result.trace;
    result.evidence = drop_result.evidence;
    result.acceptance = drop_result.acceptance;
    result.acceptance.required_checks &=
        ~BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    result.acceptance.passed_checks &=
        ~BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    result.acceptance.required_checks |=
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ANGULAR_RESPONSE;
    const BallCollisionVec3 w =
        result.evidence.maximum_abs_angular_velocity_radps;
    const bool native_z_up = descriptor->drop.base.placement_axis == 2;
    const double transverse = native_z_up ? w.y : w.z;
    const double primary = descriptor->contact_case ==
        BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE
            ? transverse : fmax(w.x, transverse);
    const double secondary = descriptor->contact_case ==
        BALL_RIGID_COLLISION_SCENARIO_S2_3D_EDGE
            ? 0.0 : fmin(w.x, transverse);
    if (result.evidence.maximum_angular_speed_radps >=
            descriptor->minimum_angular_speed_radps &&
        result.evidence.maximum_orientation_change_rad >=
            descriptor->minimum_orientation_change_rad &&
        primary >= descriptor->minimum_primary_axis_speed_radps &&
        secondary >= descriptor->minimum_secondary_axis_speed_radps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ANGULAR_RESPONSE;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    *output = result;
    return true;
}
