// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_generated_pair_internal_2d.h"

#include <stdio.h>
#include <string.h>

static const char* BALL_RIGID_GENERATED_PAIR_SET_NAME = "phase11_generated_v1";

enum {
    BALL_RIGID_GENERATED_PAIR_BODY_A_ID = 741,
    BALL_RIGID_GENERATED_PAIR_BODY_B_ID = 742,
    BALL_RIGID_GENERATED_PAIR_SELECTED_PART_INDEX = 2
};

static const BallRigidGeneratedPairDescriptor2D BALL_RIGID_GENERATED_PAIR_DESCRIPTORS[] = {
    {
        "generated_pair_notch_box_head_on_v1",
        "mask_notch_v1",
        "mask_notch_compound_v1",
        BALL_RIGID_GENERATED_PAIR_BODY_A_ID,
        BALL_RIGID_GENERATED_PAIR_BODY_B_ID,
        BALL_RIGID_GENERATED_PAIR_SELECTED_PART_INDEX
    },
    {
        "generated_pair_stair_box_head_on_v1",
        "mask_stair_v1",
        "mask_stair_compound_v1",
        743,
        744,
        3
    },
    {
        "generated_pair_t_box_head_on_v1",
        "mask_t_v1",
        "mask_t_compound_v1",
        745,
        746,
        1
    }
};

const char* ball_rigid_generated_pair_set_name(void) {
    return BALL_RIGID_GENERATED_PAIR_SET_NAME;
}

int ball_rigid_generated_pair_descriptor_count(void) {
    return (int)(sizeof(BALL_RIGID_GENERATED_PAIR_DESCRIPTORS) /
                 sizeof(BALL_RIGID_GENERATED_PAIR_DESCRIPTORS[0]));
}

const BallRigidGeneratedPairDescriptor2D* ball_rigid_generated_pair_descriptor_at(int index) {
    if (index < 0 || index >= ball_rigid_generated_pair_descriptor_count()) {
        return NULL;
    }
    return &BALL_RIGID_GENERATED_PAIR_DESCRIPTORS[index];
}

static BallCollisionAabb2D ball_rigid_generated_pair_box_aabb(double half_width_m, double half_height_m) {
    BallCollisionAabb2D aabb = {0};
    aabb.min_x = -half_width_m;
    aabb.min_y = -half_height_m;
    aabb.max_x = half_width_m;
    aabb.max_y = half_height_m;
    return aabb;
}

bool ball_rigid_generated_pair_fixture_summary_valid(
    const BallRigidGeneratedPairFixtureSummary2D* summary) {
    return summary != NULL &&
           summary->set_name != NULL &&
           summary->fixture_name != NULL &&
           summary->source_fixture_name != NULL &&
           summary->generated_fixture_name != NULL &&
           summary->source_fixture.name != NULL &&
           summary->decomposition.fixture_name != NULL &&
           summary->compound_shape.part_count > 0 &&
           summary->compound_mass.total_mass_kg > 0.0 &&
           summary->body_a.body_id > 0 &&
           summary->body_b.body_id > 0 &&
           summary->body_a.body_id != summary->body_b.body_id;
}

bool ball_rigid_generated_pair_fixture_summary_init_descriptor(
    const char* set_name,
    const BallRigidGeneratedPairDescriptor2D* descriptor,
    BallRigidGeneratedPairFixtureSummary2D* out_summary) {
    if (out_summary == NULL ||
        descriptor == NULL ||
        set_name == NULL ||
        strcmp(set_name, BALL_RIGID_GENERATED_PAIR_SET_NAME) != 0) {
        return false;
    }

    BallRigidGeneratedPairFixtureSummary2D summary = {0};
    summary.set_name = BALL_RIGID_GENERATED_PAIR_SET_NAME;
    summary.fixture_name = descriptor->fixture_name;
    summary.source_fixture_name = descriptor->source_fixture_name;
    summary.generated_fixture_name = descriptor->generated_fixture_name;
    summary.density_kg_per_m2 = 1.0;
    summary.restitution = 1.0;
    summary.friction = 0.0;
    summary.positional_correction_percent = 0.8;
    summary.tolerances = ball_rigid_pair_response_tolerances_default();

    if (!ball_collision_mask_fixture_named(summary.source_fixture_name, &summary.source_fixture) ||
        !ball_collision_mask_decompose_named(summary.source_fixture_name, &summary.decomposition) ||
        !ball_collision_mask_decomposition_to_compound_shape(
            &summary.decomposition,
            &summary.compound_shape) ||
        !ball_collision_compound_shape_compute_mass_properties(
            &summary.compound_shape,
            summary.density_kg_per_m2,
            &summary.compound_mass)) {
        return false;
    }

    summary.body_a.body_id = descriptor->body_a_id;
    summary.body_a.role = "generated_compound";
    summary.body_a.shape_kind = "compound_shape";
    summary.body_a.position_m = ball_collision_vec2(-1.250, 0.000);
    summary.body_a.velocity_mps = ball_collision_vec2(1.000, 0.000);
    summary.body_a.mass_kg = summary.compound_mass.total_mass_kg;
    summary.body_a.inverse_mass = summary.compound_mass.inverse_mass;
    summary.body_a.inertia_kg_m2 = summary.compound_mass.inertia_kg_m2;
    summary.body_a.inverse_inertia = summary.compound_mass.inverse_inertia;
    summary.body_a.local_center_of_mass_m = summary.compound_mass.center_of_mass_m;
    summary.body_a.local_aabb = summary.compound_mass.local_aabb;

    const double body_b_half_width_m = 0.300;
    const double body_b_half_height_m = 0.500;
    const double body_b_area_m2 = (body_b_half_width_m * 2.0) * (body_b_half_height_m * 2.0);
    const double body_b_mass_kg = body_b_area_m2 * summary.density_kg_per_m2;
    const double body_b_inertia_kg_m2 =
        body_b_mass_kg *
        (body_b_half_width_m * body_b_half_width_m + body_b_half_height_m * body_b_half_height_m) /
        3.0;

    summary.body_b.body_id = descriptor->body_b_id;
    summary.body_b.role = "box_control";
    summary.body_b.shape_kind = "box";
    summary.body_b.position_m = ball_collision_vec2(1.250, 0.000);
    summary.body_b.velocity_mps = ball_collision_vec2(-1.000, 0.000);
    summary.body_b.half_width_m = body_b_half_width_m;
    summary.body_b.half_height_m = body_b_half_height_m;
    summary.body_b.mass_kg = body_b_mass_kg;
    summary.body_b.inverse_mass = 1.0 / body_b_mass_kg;
    summary.body_b.inertia_kg_m2 = body_b_inertia_kg_m2;
    summary.body_b.inverse_inertia = 1.0 / body_b_inertia_kg_m2;
    summary.body_b.local_center_of_mass_m = ball_collision_vec2(0.0, 0.0);
    summary.body_b.local_aabb = ball_rigid_generated_pair_box_aabb(
        body_b_half_width_m,
        body_b_half_height_m);

    *out_summary = summary;
    return true;
}

bool ball_rigid_generated_pair_fixture_summary_init(
    const char* set_name,
    BallRigidGeneratedPairFixtureSummary2D* out_summary) {
    return ball_rigid_generated_pair_fixture_summary_init_descriptor(
        set_name,
        ball_rigid_generated_pair_descriptor_at(0),
        out_summary);
}

bool ball_rigid_generated_pair_fixture_write_summary(
    const BallRigidGeneratedPairFixtureSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid_generated_pair_fixture_summary_valid(summary) ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    const int filled_cells = ball_collision_mask_fixture_filled_cell_count(&summary->source_fixture);
    const int empty_cells = ball_collision_mask_fixture_empty_cell_count(&summary->source_fixture);
    const int written = snprintf(
        buffer,
        buffer_size,
        "generated_pair_fixture set=%s fixtures=1\n"
        "generated_pair[0]=%s source_fixture=%s generated_fixture=%s body_a=%d body_b=%d\n"
        "generated_pair_source grid=%dx%d cell=%.3fm filled=%d empty=%d outline_vertices=%d source_area=%.3fm2 decomposition_parts=%d coverage=%.3f\n"
        "generated_pair_compound parts=%d area=%.3fm2 mass=%.3fkg local_com=(%.3f,%.3f)m inertia=%.3fkg_m2 inv_mass=%.3f inv_inertia=%.3f local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m\n"
        "generated_pair_body_a id=%d role=%s shape=%s pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f local_com=(%.3f,%.3f)m local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m\n"
        "generated_pair_body_b id=%d role=%s shape=%s half_extents=(%.3f,%.3f)m pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f local_com=(%.3f,%.3f)m local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m\n"
        "generated_pair_material density=%.3fkg_per_m2 restitution=%.3f friction=%.3f correction_percent=%.3f\n"
        "generated_pair_tolerances linear_momentum=%.6f angular_momentum=%.6f energy_ratio_min=%.6f energy_ratio_max=%.6f separation_slop=%.6fm\n"
        "generated_pair_scope contacts=deferred response=deferred visual=deferred worker=deferred runtime_default=unchanged runtime_behavior=summary_only",
        summary->set_name,
        summary->fixture_name,
        summary->source_fixture_name,
        summary->generated_fixture_name,
        summary->body_a.body_id,
        summary->body_b.body_id,
        summary->source_fixture.width_cells,
        summary->source_fixture.height_cells,
        summary->source_fixture.cell_size_m,
        filled_cells,
        empty_cells,
        summary->source_fixture.outline_vertex_count,
        summary->decomposition.source_area_m2,
        summary->decomposition.part_count,
        summary->decomposition.coverage,
        summary->compound_shape.part_count,
        summary->compound_mass.total_area_m2,
        summary->compound_mass.total_mass_kg,
        summary->compound_mass.center_of_mass_m.x,
        summary->compound_mass.center_of_mass_m.y,
        summary->compound_mass.inertia_kg_m2,
        summary->compound_mass.inverse_mass,
        summary->compound_mass.inverse_inertia,
        summary->compound_mass.local_aabb.min_x,
        summary->compound_mass.local_aabb.min_y,
        summary->compound_mass.local_aabb.max_x,
        summary->compound_mass.local_aabb.max_y,
        summary->body_a.body_id,
        summary->body_a.role,
        summary->body_a.shape_kind,
        summary->body_a.position_m.x,
        summary->body_a.position_m.y,
        summary->body_a.velocity_mps.x,
        summary->body_a.velocity_mps.y,
        summary->body_a.angle_rad,
        summary->body_a.angular_velocity_radps,
        summary->body_a.mass_kg,
        summary->body_a.inverse_mass,
        summary->body_a.inertia_kg_m2,
        summary->body_a.inverse_inertia,
        summary->body_a.local_center_of_mass_m.x,
        summary->body_a.local_center_of_mass_m.y,
        summary->body_a.local_aabb.min_x,
        summary->body_a.local_aabb.min_y,
        summary->body_a.local_aabb.max_x,
        summary->body_a.local_aabb.max_y,
        summary->body_b.body_id,
        summary->body_b.role,
        summary->body_b.shape_kind,
        summary->body_b.half_width_m,
        summary->body_b.half_height_m,
        summary->body_b.position_m.x,
        summary->body_b.position_m.y,
        summary->body_b.velocity_mps.x,
        summary->body_b.velocity_mps.y,
        summary->body_b.angle_rad,
        summary->body_b.angular_velocity_radps,
        summary->body_b.mass_kg,
        summary->body_b.inverse_mass,
        summary->body_b.inertia_kg_m2,
        summary->body_b.inverse_inertia,
        summary->body_b.local_center_of_mass_m.x,
        summary->body_b.local_center_of_mass_m.y,
        summary->body_b.local_aabb.min_x,
        summary->body_b.local_aabb.min_y,
        summary->body_b.local_aabb.max_x,
        summary->body_b.local_aabb.max_y,
        summary->density_kg_per_m2,
        summary->restitution,
        summary->friction,
        summary->positional_correction_percent,
        summary->tolerances.linear_momentum_tolerance_kg_mps,
        summary->tolerances.angular_momentum_tolerance_kg_m2ps,
        summary->tolerances.energy_ratio_min,
        summary->tolerances.energy_ratio_max,
        summary->tolerances.separation_slop_m);

    return written >= 0 && (size_t)written < buffer_size;
}
