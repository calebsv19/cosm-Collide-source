#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

#include <math.h>
#include <string.h>

void ball_rigid_collision_scenario_trace_3d_init(
    BallRigidCollisionScenarioTrace3D* trace) {
    if (trace) memset(trace, 0, sizeof(*trace));
}

bool ball_rigid_collision_scenario_trace_3d_append(
    BallRigidCollisionScenarioTrace3D* trace,
    const BallRigidCollisionScenarioEvent3D* event) {
    if (!trace || !event || trace->event_count >= BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_MAX_EVENTS ||
        !isfinite(event->penetration_depth_m) || event->penetration_depth_m < 0.0 ||
        !isfinite(event->normal_impulse_kg_mps) || event->normal_impulse_kg_mps < 0.0 ||
        !isfinite(event->position_correction_m) || event->position_correction_m < 0.0 ||
        !isfinite(event->kinetic_energy_j) || event->kinetic_energy_j < 0.0 ||
        !isfinite(event->body_position_m.x) || !isfinite(event->body_position_m.y) ||
        !isfinite(event->body_position_m.z) || !isfinite(event->body_velocity_mps.x) ||
        !isfinite(event->body_velocity_mps.y) || !isfinite(event->body_velocity_mps.z) ||
        !isfinite(event->body_angular_velocity_radps.x) ||
        !isfinite(event->body_angular_velocity_radps.y) ||
        !isfinite(event->body_angular_velocity_radps.z) ||
        (trace->event_count && event->tick < trace->events[trace->event_count - 1].tick))
        return false;
    trace->events[trace->event_count++] = *event;
    return true;
}

bool ball_rigid_collision_scenario_trace_3d_validate(
    const BallRigidCollisionScenarioTrace3D* trace) {
    if (!trace || trace->event_count == 0 ||
        trace->event_count > BALL_RIGID_COLLISION_SCENARIO_TRACE_3D_MAX_EVENTS)
        return false;
    for (size_t i = 0; i < trace->event_count; ++i) {
        const BallRigidCollisionScenarioEvent3D* event = &trace->events[i];
        if (event->kind < BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED ||
            event->kind > BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_SLEEP_ENTERED ||
            !isfinite(event->penetration_depth_m) || event->penetration_depth_m < 0.0 ||
            !isfinite(event->normal_impulse_kg_mps) || event->normal_impulse_kg_mps < 0.0 ||
            !isfinite(event->position_correction_m) || event->position_correction_m < 0.0 ||
            !isfinite(event->kinetic_energy_j) || event->kinetic_energy_j < 0.0 ||
            !isfinite(event->body_position_m.x) || !isfinite(event->body_position_m.y) ||
            !isfinite(event->body_position_m.z) || !isfinite(event->body_velocity_mps.x) ||
            !isfinite(event->body_velocity_mps.y) || !isfinite(event->body_velocity_mps.z) ||
            !isfinite(event->body_angular_velocity_radps.x) ||
            !isfinite(event->body_angular_velocity_radps.y) ||
            !isfinite(event->body_angular_velocity_radps.z) ||
            (i && event->tick < trace->events[i - 1].tick))
            return false;
    }
    return true;
}
