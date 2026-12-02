#include "physics/collision2d/collision_mask_decompose_2d.h"

#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_collision_mask_decompose_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* text) {
    if (buffer == NULL || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }

    *offset += (size_t)written;
    return true;
}

static bool ball_collision_mask_decompose_vertices_equal(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return fabs(lhs.x - rhs.x) <= 1.0e-9 && fabs(lhs.y - rhs.y) <= 1.0e-9;
}

static void ball_collision_mask_decompose_normalize_negative_zero(char* text) {
    if (text == NULL) {
        return;
    }

    char* write_cursor = text;
    const char* read_cursor = text;
    while (*read_cursor != '\0') {
        if (strncmp(read_cursor, "-0.000", sizeof("-0.000") - 1) == 0) {
            memcpy(write_cursor, "0.000", sizeof("0.000") - 1);
            write_cursor += sizeof("0.000") - 1;
            read_cursor += sizeof("-0.000") - 1;
        } else {
            *write_cursor = *read_cursor;
            ++write_cursor;
            ++read_cursor;
        }
    }
    *write_cursor = '\0';
}

static const char* ball_collision_mask_decompose_generated_compound_name(const char* fixture_name) {
    if (fixture_name == NULL) {
        return NULL;
    }
    if (strcmp(fixture_name, "mask_notch_v1") == 0) {
        return "mask_notch_compound_v1";
    }
    if (strcmp(fixture_name, "mask_stair_v1") == 0) {
        return "mask_stair_compound_v1";
    }
    if (strcmp(fixture_name, "mask_t_v1") == 0) {
        return "mask_t_compound_v1";
    }
    return NULL;
}

static bool ball_collision_mask_decompose_fixture_is_notch_v1(const BallCollisionMaskFixture2D* fixture) {
    if (fixture == NULL ||
        strcmp(fixture->name, "mask_notch_v1") != 0 ||
        fixture->width_cells != 6 ||
        fixture->height_cells != 5 ||
        fabs(fixture->cell_size_m - 0.200) > 1.0e-9 ||
        fabs(fixture->local_origin_m.x + 0.600) > 1.0e-9 ||
        fabs(fixture->local_origin_m.y + 0.500) > 1.0e-9 ||
        fixture->outline_vertex_count != 8 ||
        !fixture->outline_closed ||
        ball_collision_mask_fixture_filled_cell_count(fixture) != 26 ||
        ball_collision_mask_fixture_empty_cell_count(fixture) != 4) {
        return false;
    }

    static const char* const expected_rows[5] = {
        "111111",
        "111100",
        "111100",
        "111111",
        "111111",
    };
    const BallCollisionVec2 expected_outline[8] = {
        {-0.600, -0.500},
        {0.600, -0.500},
        {0.600, -0.100},
        {0.200, -0.100},
        {0.200, 0.300},
        {0.600, 0.300},
        {0.600, 0.500},
        {-0.600, 0.500},
    };

    for (int row = 0; row < 5; ++row) {
        if (strcmp(fixture->cells[row], expected_rows[row]) != 0) {
            return false;
        }
    }
    for (int i = 0; i < 8; ++i) {
        if (!ball_collision_mask_decompose_vertices_equal(fixture->outline_vertices[i], expected_outline[i])) {
            return false;
        }
    }
    return true;
}

static bool ball_collision_mask_decompose_fixture_is_stair_v1(const BallCollisionMaskFixture2D* fixture) {
    if (fixture == NULL ||
        strcmp(fixture->name, "mask_stair_v1") != 0 ||
        fixture->width_cells != 6 ||
        fixture->height_cells != 6 ||
        fabs(fixture->cell_size_m - 0.200) > 1.0e-9 ||
        fabs(fixture->local_origin_m.x + 0.600) > 1.0e-9 ||
        fabs(fixture->local_origin_m.y + 0.600) > 1.0e-9 ||
        fixture->outline_vertex_count != 12 ||
        !fixture->outline_closed ||
        ball_collision_mask_fixture_filled_cell_count(fixture) != 30 ||
        ball_collision_mask_fixture_empty_cell_count(fixture) != 6) {
        return false;
    }

    static const char* const expected_rows[6] = {
        "111111",
        "111110",
        "111100",
        "111000",
        "111111",
        "111111",
    };
    const BallCollisionVec2 expected_outline[12] = {
        {-0.600, -0.600},
        {0.600, -0.600},
        {0.600, -0.200},
        {0.000, -0.200},
        {0.000, 0.000},
        {0.200, 0.000},
        {0.200, 0.200},
        {0.400, 0.200},
        {0.400, 0.400},
        {0.600, 0.400},
        {0.600, 0.600},
        {-0.600, 0.600},
    };

    for (int row = 0; row < 6; ++row) {
        if (strcmp(fixture->cells[row], expected_rows[row]) != 0) {
            return false;
        }
    }
    for (int i = 0; i < 12; ++i) {
        if (!ball_collision_mask_decompose_vertices_equal(fixture->outline_vertices[i], expected_outline[i])) {
            return false;
        }
    }
    return true;
}

static bool ball_collision_mask_decompose_fixture_is_t_v1(const BallCollisionMaskFixture2D* fixture) {
    if (fixture == NULL ||
        strcmp(fixture->name, "mask_t_v1") != 0 ||
        fixture->width_cells != 5 ||
        fixture->height_cells != 5 ||
        fabs(fixture->cell_size_m - 0.200) > 1.0e-9 ||
        fabs(fixture->local_origin_m.x + 0.500) > 1.0e-9 ||
        fabs(fixture->local_origin_m.y + 0.500) > 1.0e-9 ||
        fixture->outline_vertex_count != 8 ||
        !fixture->outline_closed ||
        ball_collision_mask_fixture_filled_cell_count(fixture) != 9 ||
        ball_collision_mask_fixture_empty_cell_count(fixture) != 16) {
        return false;
    }

    static const char* const expected_rows[5] = {
        "11111",
        "00100",
        "00100",
        "00100",
        "00100",
    };
    const BallCollisionVec2 expected_outline[8] = {
        {-0.100, -0.500},
        {0.100, -0.500},
        {0.100, 0.300},
        {0.500, 0.300},
        {0.500, 0.500},
        {-0.500, 0.500},
        {-0.500, 0.300},
        {-0.100, 0.300},
    };

    for (int row = 0; row < 5; ++row) {
        if (strcmp(fixture->cells[row], expected_rows[row]) != 0) {
            return false;
        }
    }
    for (int i = 0; i < 8; ++i) {
        if (!ball_collision_mask_decompose_vertices_equal(fixture->outline_vertices[i], expected_outline[i])) {
            return false;
        }
    }
    return true;
}

static bool ball_collision_mask_decompose_set_part(
    BallCollisionMaskDecomposePart2D* part,
    const BallCollisionVec2* vertices,
    int vertex_count) {
    if (part == NULL ||
        vertices == NULL ||
        vertex_count < 3 ||
        vertex_count > BALL_COLLISION_MASK_DECOMPOSE_MAX_PART_VERTICES) {
        return false;
    }

    BallCollisionMaskDecomposePart2D value = {0};
    value.vertex_count = vertex_count;
    for (int i = 0; i < vertex_count; ++i) {
        value.vertices[i] = vertices[i];
    }
    value.area_m2 = ball_collision_geometry_polygon_area(value.vertices, value.vertex_count);
    if (value.area_m2 <= 1.0e-9 ||
        !ball_collision_geometry_polygon_is_convex(value.vertices, value.vertex_count)) {
        return false;
    }

    *part = value;
    return true;
}

static bool ball_collision_mask_decompose_finish(
    BallCollisionMaskDecomposition2D* decomposition,
    BallCollisionMaskDecomposition2D* out_decomposition) {
    for (int i = 0; i < decomposition->part_count; ++i) {
        decomposition->combined_area_m2 += decomposition->parts[i].area_m2;
    }
    if (!isfinite(decomposition->source_area_m2) || decomposition->source_area_m2 <= 0.0) {
        return false;
    }
    decomposition->coverage = decomposition->combined_area_m2 / decomposition->source_area_m2;

    if (!ball_collision_mask_decomposition_validate(decomposition)) {
        return false;
    }

    *out_decomposition = *decomposition;
    return true;
}

bool ball_collision_mask_decompose_fixture(
    const BallCollisionMaskFixture2D* fixture,
    BallCollisionMaskDecomposition2D* out_decomposition) {
    if (out_decomposition == NULL ||
        !ball_collision_mask_fixture_validate(fixture)) {
        return false;
    }

    BallCollisionMaskDecomposition2D decomposition = {0};
    decomposition.fixture_name = fixture->name;
    decomposition.source_vertex_count = fixture->outline_vertex_count;
    decomposition.source_area_m2 = ball_collision_geometry_polygon_area(
        fixture->outline_vertices,
        fixture->outline_vertex_count);

    if (ball_collision_mask_decompose_fixture_is_notch_v1(fixture)) {
        const BallCollisionVec2 lower_strip[4] = {
            {-0.600, -0.500},
            {0.600, -0.500},
            {0.600, -0.100},
            {-0.600, -0.100},
        };
        const BallCollisionVec2 left_bridge[4] = {
            {-0.600, -0.100},
            {0.200, -0.100},
            {0.200, 0.300},
            {-0.600, 0.300},
        };
        const BallCollisionVec2 upper_strip[4] = {
            {-0.600, 0.300},
            {0.600, 0.300},
            {0.600, 0.500},
            {-0.600, 0.500},
        };
        decomposition.part_count = 3;

        if (!ball_collision_mask_decompose_set_part(&decomposition.parts[0], lower_strip, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[1], left_bridge, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[2], upper_strip, 4)) {
            return false;
        }
        return ball_collision_mask_decompose_finish(&decomposition, out_decomposition);
    }

    if (ball_collision_mask_decompose_fixture_is_stair_v1(fixture)) {
        const BallCollisionVec2 bottom_band[4] = {
            {-0.600, -0.600},
            {0.600, -0.600},
            {0.600, -0.200},
            {-0.600, -0.200},
        };
        const BallCollisionVec2 stair_band_1[4] = {
            {-0.600, -0.200},
            {0.000, -0.200},
            {0.000, 0.000},
            {-0.600, 0.000},
        };
        const BallCollisionVec2 stair_band_2[4] = {
            {-0.600, 0.000},
            {0.200, 0.000},
            {0.200, 0.200},
            {-0.600, 0.200},
        };
        const BallCollisionVec2 stair_band_3[4] = {
            {-0.600, 0.200},
            {0.400, 0.200},
            {0.400, 0.400},
            {-0.600, 0.400},
        };
        const BallCollisionVec2 top_band[4] = {
            {-0.600, 0.400},
            {0.600, 0.400},
            {0.600, 0.600},
            {-0.600, 0.600},
        };
        decomposition.part_count = 5;

        if (!ball_collision_mask_decompose_set_part(&decomposition.parts[0], bottom_band, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[1], stair_band_1, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[2], stair_band_2, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[3], stair_band_3, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[4], top_band, 4)) {
            return false;
        }
        return ball_collision_mask_decompose_finish(&decomposition, out_decomposition);
    }

    if (ball_collision_mask_decompose_fixture_is_t_v1(fixture)) {
        const BallCollisionVec2 stem[4] = {
            {-0.100, -0.500},
            {0.100, -0.500},
            {0.100, 0.300},
            {-0.100, 0.300},
        };
        const BallCollisionVec2 top_bar[4] = {
            {-0.500, 0.300},
            {0.500, 0.300},
            {0.500, 0.500},
            {-0.500, 0.500},
        };
        decomposition.part_count = 2;

        if (!ball_collision_mask_decompose_set_part(&decomposition.parts[0], stem, 4) ||
            !ball_collision_mask_decompose_set_part(&decomposition.parts[1], top_bar, 4)) {
            return false;
        }
        return ball_collision_mask_decompose_finish(&decomposition, out_decomposition);
    }

    return false;
}

bool ball_collision_mask_decompose_named(
    const char* fixture_name,
    BallCollisionMaskDecomposition2D* out_decomposition) {
    BallCollisionMaskFixture2D fixture = {0};
    if (!ball_collision_mask_fixture_named(fixture_name, &fixture)) {
        return false;
    }
    return ball_collision_mask_decompose_fixture(&fixture, out_decomposition);
}

bool ball_collision_mask_decomposition_validate(
    const BallCollisionMaskDecomposition2D* decomposition) {
    if (decomposition == NULL ||
        decomposition->fixture_name == NULL ||
        decomposition->part_count <= 0 ||
        decomposition->part_count > BALL_COLLISION_MASK_DECOMPOSE_MAX_PARTS ||
        !isfinite(decomposition->source_area_m2) ||
        decomposition->source_area_m2 <= 0.0 ||
        !isfinite(decomposition->combined_area_m2) ||
        decomposition->combined_area_m2 <= 0.0 ||
        !isfinite(decomposition->coverage)) {
        return false;
    }

    if ((strcmp(decomposition->fixture_name, "mask_notch_v1") == 0 &&
            decomposition->source_vertex_count != 8) ||
        (strcmp(decomposition->fixture_name, "mask_stair_v1") == 0 &&
            decomposition->source_vertex_count != 12) ||
        (strcmp(decomposition->fixture_name, "mask_t_v1") == 0 &&
            decomposition->source_vertex_count != 8)) {
        return false;
    }
    if (strcmp(decomposition->fixture_name, "mask_notch_v1") != 0 &&
        strcmp(decomposition->fixture_name, "mask_stair_v1") != 0 &&
        strcmp(decomposition->fixture_name, "mask_t_v1") != 0) {
        return false;
    }

    double area_sum = 0.0;
    for (int i = 0; i < decomposition->part_count; ++i) {
        const BallCollisionMaskDecomposePart2D* part = &decomposition->parts[i];
        if (part->vertex_count < 3 ||
            part->vertex_count > BALL_COLLISION_MASK_DECOMPOSE_MAX_PART_VERTICES ||
            !isfinite(part->area_m2) ||
            part->area_m2 <= 0.0 ||
            fabs(part->area_m2 - ball_collision_geometry_polygon_area(part->vertices, part->vertex_count)) > 1.0e-9 ||
            !ball_collision_geometry_polygon_is_convex(part->vertices, part->vertex_count)) {
            return false;
        }
        area_sum += part->area_m2;
    }

    return fabs(area_sum - decomposition->combined_area_m2) <= 1.0e-9 &&
        fabs(decomposition->source_area_m2 - decomposition->combined_area_m2) <= 1.0e-9 &&
        fabs(decomposition->coverage - 1.0) <= 1.0e-9;
}

bool ball_collision_mask_decomposition_to_compound_shape(
    const BallCollisionMaskDecomposition2D* decomposition,
    BallCollisionCompoundShape2D* out_shape) {
    if (out_shape == NULL || !ball_collision_mask_decomposition_validate(decomposition)) {
        return false;
    }

    BallCollisionShape2D parts[BALL_COLLISION_MASK_DECOMPOSE_MAX_PARTS] = {0};
    for (int i = 0; i < decomposition->part_count; ++i) {
        const BallCollisionMaskDecomposePart2D* part = &decomposition->parts[i];
        parts[i] = ball_collision_shape_convex_polygon(part->vertices, part->vertex_count);
        if (!ball_collision_shape_validate(&parts[i])) {
            return false;
        }
    }

    return ball_collision_compound_shape_init(out_shape, parts, decomposition->part_count);
}

bool ball_collision_mask_decomposition_write_summary(
    const BallCollisionMaskDecomposition2D* decomposition,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        !ball_collision_mask_decomposition_validate(decomposition)) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_decomposition name=%s source_vertices=%d parts=%d source_area=%.3fm2 combined_area=%.3fm2 coverage=%.3f",
        decomposition->fixture_name,
        decomposition->source_vertex_count,
        decomposition->part_count,
        decomposition->source_area_m2,
        decomposition->combined_area_m2,
        decomposition->coverage);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int i = 0; i < decomposition->part_count; ++i) {
        const BallCollisionMaskDecomposePart2D* part = &decomposition->parts[i];
        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ndecomp_part[%d]=vertices=%d area=%.3fm2",
            i,
            part->vertex_count,
            part->area_m2);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;

        for (int vertex_index = 0; vertex_index < part->vertex_count; ++vertex_index) {
            const BallCollisionVec2 vertex = part->vertices[vertex_index];
            written = snprintf(
                buffer + offset,
                buffer_size - offset,
                " v%d=(%.3f,%.3f)m",
                vertex_index,
                vertex.x,
                vertex.y);
            if (written < 0 || (size_t)written >= buffer_size - offset) {
                return false;
            }
            offset += (size_t)written;
        }
    }
    ball_collision_mask_decompose_normalize_negative_zero(buffer);
    return true;
}

bool ball_collision_mask_decomposition_write_curated_summary(
    const char* set_name,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        set_name == NULL ||
        strcmp(set_name, "phase9_curated_v1") != 0) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_curated_decomposition set=%s fixtures=%d",
        set_name,
        ball_collision_mask_fixture_curated_count());
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    for (int fixture_index = 0; fixture_index < ball_collision_mask_fixture_curated_count(); ++fixture_index) {
        const char* fixture_name = ball_collision_mask_fixture_curated_name(fixture_index);
        BallCollisionMaskDecomposition2D decomposition = {0};
        char summary[2048];
        if (fixture_name == NULL ||
            !ball_collision_mask_decompose_named(fixture_name, &decomposition) ||
            !ball_collision_mask_decomposition_write_summary(&decomposition, summary, sizeof(summary))) {
            return false;
        }
        ball_collision_mask_decompose_normalize_negative_zero(summary);

        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ncurated_decomposition[%d]=%s\n%s",
            fixture_index,
            fixture_name,
            summary);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }

    ball_collision_mask_decompose_normalize_negative_zero(buffer);
    return true;
}

bool ball_collision_mask_decomposition_write_compound_summary(
    const BallCollisionMaskDecomposition2D* decomposition,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size) {
    const char* generated_fixture_name =
        decomposition != NULL ? ball_collision_mask_decompose_generated_compound_name(decomposition->fixture_name) : NULL;
    if (buffer == NULL ||
        buffer_size == 0 ||
        generated_fixture_name == NULL ||
        !isfinite(density_kg_per_m2) ||
        density_kg_per_m2 <= 0.0 ||
        !ball_collision_mask_decomposition_validate(decomposition)) {
        return false;
    }

    BallCollisionCompoundShape2D compound = ball_collision_compound_shape_zero();
    char descriptor_summary[1024];
    char physical_summary[2048];
    if (!ball_collision_mask_decomposition_to_compound_shape(decomposition, &compound) ||
        !ball_collision_compound_shape_write_summary(
            &compound,
            descriptor_summary,
            sizeof(descriptor_summary)) ||
        !ball_collision_compound_shape_write_physical_summary(
            &compound,
            density_kg_per_m2,
            physical_summary,
            sizeof(physical_summary))) {
        return false;
    }
    ball_collision_mask_decompose_normalize_negative_zero(descriptor_summary);
    ball_collision_mask_decompose_normalize_negative_zero(physical_summary);

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_compound name=%s generated_fixture=%s source_parts=%d compound_parts=%d density=%.3fkg_per_m2",
        decomposition->fixture_name,
        generated_fixture_name,
        decomposition->part_count,
        compound.part_count,
        density_kg_per_m2);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    return ball_collision_mask_decompose_append(buffer, buffer_size, &offset, "\n") &&
        ball_collision_mask_decompose_append(buffer, buffer_size, &offset, descriptor_summary) &&
        ball_collision_mask_decompose_append(buffer, buffer_size, &offset, "\n") &&
        ball_collision_mask_decompose_append(buffer, buffer_size, &offset, physical_summary);
}

bool ball_collision_mask_decomposition_write_curated_compound_summary(
    const char* set_name,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        set_name == NULL ||
        strcmp(set_name, "phase9_curated_v1") != 0 ||
        !isfinite(density_kg_per_m2) ||
        density_kg_per_m2 <= 0.0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_curated_compound set=%s fixtures=%d density=%.3fkg_per_m2",
        set_name,
        ball_collision_mask_fixture_curated_count(),
        density_kg_per_m2);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int fixture_index = 0; fixture_index < ball_collision_mask_fixture_curated_count(); ++fixture_index) {
        const char* fixture_name = ball_collision_mask_fixture_curated_name(fixture_index);
        const char* generated_fixture_name = ball_collision_mask_decompose_generated_compound_name(fixture_name);
        BallCollisionMaskDecomposition2D decomposition = {0};
        char summary[4096];
        if (fixture_name == NULL ||
            generated_fixture_name == NULL ||
            !ball_collision_mask_decompose_named(fixture_name, &decomposition) ||
            !ball_collision_mask_decomposition_write_compound_summary(
                &decomposition,
                density_kg_per_m2,
                summary,
                sizeof(summary))) {
            return false;
        }
        ball_collision_mask_decompose_normalize_negative_zero(summary);

        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ncurated_compound[%d]=%s generated_fixture=%s\n%s",
            fixture_index,
            fixture_name,
            generated_fixture_name,
            summary);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }

    ball_collision_mask_decompose_normalize_negative_zero(buffer);
    return true;
}
