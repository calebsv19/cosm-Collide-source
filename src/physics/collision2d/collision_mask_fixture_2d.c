#include "physics/collision2d/collision_mask_fixture_2d.h"

#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_collision_mask_fixture_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_collision_mask_fixture_vertices_equal(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return fabs(lhs.x - rhs.x) <= 1.0e-9 && fabs(lhs.y - rhs.y) <= 1.0e-9;
}

static void ball_collision_mask_fixture_normalize_negative_zero(char* text) {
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

static bool ball_collision_mask_fixture_valid_name(const char* name) {
    return name != NULL && name[0] != '\0';
}

static bool ball_collision_mask_fixture_validate_rows(
    const BallCollisionMaskFixture2D* fixture,
    int* out_filled_count,
    int* out_empty_count) {
    if (fixture == NULL) {
        return false;
    }

    int filled_count = 0;
    int empty_count = 0;
    for (int y = 0; y < fixture->height_cells; ++y) {
        if (fixture->cells[y][fixture->width_cells] != '\0') {
            return false;
        }
        for (int x = 0; x < fixture->width_cells; ++x) {
            const char cell = fixture->cells[y][x];
            if (cell == '1') {
                ++filled_count;
            } else if (cell == '0') {
                ++empty_count;
            } else {
                return false;
            }
        }
    }

    if (filled_count <= 0) {
        return false;
    }
    if (out_filled_count != NULL) {
        *out_filled_count = filled_count;
    }
    if (out_empty_count != NULL) {
        *out_empty_count = empty_count;
    }
    return true;
}

static bool ball_collision_mask_fixture_validate_outline(const BallCollisionMaskFixture2D* fixture) {
    if (fixture == NULL ||
        fixture->outline_vertex_count < 3 ||
        fixture->outline_vertex_count > BALL_COLLISION_MASK_FIXTURE_MAX_OUTLINE_VERTICES ||
        !fixture->outline_closed) {
        return false;
    }

    for (int i = 0; i < fixture->outline_vertex_count; ++i) {
        const BallCollisionVec2 vertex = fixture->outline_vertices[i];
        if (!ball_collision_mask_fixture_is_finite_vec2(vertex)) {
            return false;
        }
        for (int j = i + 1; j < fixture->outline_vertex_count; ++j) {
            if (ball_collision_mask_fixture_vertices_equal(vertex, fixture->outline_vertices[j])) {
                return false;
            }
        }
    }

    return ball_collision_geometry_polygon_area(
               fixture->outline_vertices,
               fixture->outline_vertex_count) > 1.0e-9;
}

bool ball_collision_mask_fixture_init(
    BallCollisionMaskFixture2D* out_fixture,
    const char* name,
    int width_cells,
    int height_cells,
    double cell_size_m,
    BallCollisionVec2 local_origin_m,
    const char* const* rows,
    const BallCollisionVec2* outline_vertices,
    int outline_vertex_count,
    bool outline_closed) {
    if (out_fixture == NULL ||
        !ball_collision_mask_fixture_valid_name(name) ||
        width_cells <= 0 ||
        width_cells > BALL_COLLISION_MASK_FIXTURE_MAX_WIDTH ||
        height_cells <= 0 ||
        height_cells > BALL_COLLISION_MASK_FIXTURE_MAX_HEIGHT ||
        !isfinite(cell_size_m) ||
        cell_size_m <= 0.0 ||
        !ball_collision_mask_fixture_is_finite_vec2(local_origin_m) ||
        rows == NULL ||
        outline_vertices == NULL ||
        outline_vertex_count < 3 ||
        outline_vertex_count > BALL_COLLISION_MASK_FIXTURE_MAX_OUTLINE_VERTICES) {
        return false;
    }

    BallCollisionMaskFixture2D fixture = {0};
    fixture.name = name;
    fixture.width_cells = width_cells;
    fixture.height_cells = height_cells;
    fixture.cell_size_m = cell_size_m;
    fixture.local_origin_m = local_origin_m;
    fixture.outline_vertex_count = outline_vertex_count;
    fixture.outline_closed = outline_closed;

    for (int y = 0; y < height_cells; ++y) {
        if (rows[y] == NULL || strlen(rows[y]) != (size_t)width_cells) {
            return false;
        }
        for (int x = 0; x < width_cells; ++x) {
            fixture.cells[y][x] = rows[y][x];
        }
        fixture.cells[y][width_cells] = '\0';
    }

    for (int i = 0; i < outline_vertex_count; ++i) {
        fixture.outline_vertices[i] = outline_vertices[i];
    }

    if (!ball_collision_mask_fixture_validate(&fixture)) {
        return false;
    }

    *out_fixture = fixture;
    return true;
}

bool ball_collision_mask_fixture_mask_notch_v1(BallCollisionMaskFixture2D* out_fixture) {
    static const char* const rows[5] = {
        "111111",
        "111100",
        "111100",
        "111111",
        "111111",
    };
    const BallCollisionVec2 outline[8] = {
        {-0.600, -0.500},
        {0.600, -0.500},
        {0.600, -0.100},
        {0.200, -0.100},
        {0.200, 0.300},
        {0.600, 0.300},
        {0.600, 0.500},
        {-0.600, 0.500},
    };

    return ball_collision_mask_fixture_init(
        out_fixture,
        "mask_notch_v1",
        6,
        5,
        0.200,
        ball_collision_vec2(-0.600, -0.500),
        rows,
        outline,
        8,
        true);
}

bool ball_collision_mask_fixture_mask_stair_v1(BallCollisionMaskFixture2D* out_fixture) {
    static const char* const rows[6] = {
        "111111",
        "111110",
        "111100",
        "111000",
        "111111",
        "111111",
    };
    const BallCollisionVec2 outline[12] = {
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

    return ball_collision_mask_fixture_init(
        out_fixture,
        "mask_stair_v1",
        6,
        6,
        0.200,
        ball_collision_vec2(-0.600, -0.600),
        rows,
        outline,
        12,
        true);
}

bool ball_collision_mask_fixture_mask_t_v1(BallCollisionMaskFixture2D* out_fixture) {
    static const char* const rows[5] = {
        "11111",
        "00100",
        "00100",
        "00100",
        "00100",
    };
    const BallCollisionVec2 outline[8] = {
        {-0.100, -0.500},
        {0.100, -0.500},
        {0.100, 0.300},
        {0.500, 0.300},
        {0.500, 0.500},
        {-0.500, 0.500},
        {-0.500, 0.300},
        {-0.100, 0.300},
    };

    return ball_collision_mask_fixture_init(
        out_fixture,
        "mask_t_v1",
        5,
        5,
        0.200,
        ball_collision_vec2(-0.500, -0.500),
        rows,
        outline,
        8,
        true);
}

bool ball_collision_mask_fixture_named(const char* name, BallCollisionMaskFixture2D* out_fixture) {
    if (name == NULL) {
        return false;
    }
    if (strcmp(name, "mask_notch_v1") == 0) {
        return ball_collision_mask_fixture_mask_notch_v1(out_fixture);
    }
    if (strcmp(name, "mask_stair_v1") == 0) {
        return ball_collision_mask_fixture_mask_stair_v1(out_fixture);
    }
    if (strcmp(name, "mask_t_v1") == 0) {
        return ball_collision_mask_fixture_mask_t_v1(out_fixture);
    }
    return false;
}

int ball_collision_mask_fixture_curated_count(void) {
    return 3;
}

const char* ball_collision_mask_fixture_curated_name(int index) {
    static const char* const names[3] = {
        "mask_notch_v1",
        "mask_stair_v1",
        "mask_t_v1",
    };

    if (index < 0 || index >= ball_collision_mask_fixture_curated_count()) {
        return NULL;
    }
    return names[index];
}

bool ball_collision_mask_fixture_validate(const BallCollisionMaskFixture2D* fixture) {
    if (fixture == NULL ||
        !ball_collision_mask_fixture_valid_name(fixture->name) ||
        fixture->width_cells <= 0 ||
        fixture->width_cells > BALL_COLLISION_MASK_FIXTURE_MAX_WIDTH ||
        fixture->height_cells <= 0 ||
        fixture->height_cells > BALL_COLLISION_MASK_FIXTURE_MAX_HEIGHT ||
        !isfinite(fixture->cell_size_m) ||
        fixture->cell_size_m <= 0.0 ||
        !ball_collision_mask_fixture_is_finite_vec2(fixture->local_origin_m)) {
        return false;
    }

    return ball_collision_mask_fixture_validate_rows(fixture, NULL, NULL) &&
        ball_collision_mask_fixture_validate_outline(fixture);
}

int ball_collision_mask_fixture_filled_cell_count(const BallCollisionMaskFixture2D* fixture) {
    int filled_count = 0;
    if (!ball_collision_mask_fixture_validate_rows(fixture, &filled_count, NULL)) {
        return -1;
    }
    return filled_count;
}

int ball_collision_mask_fixture_empty_cell_count(const BallCollisionMaskFixture2D* fixture) {
    int empty_count = 0;
    if (!ball_collision_mask_fixture_validate_rows(fixture, NULL, &empty_count)) {
        return -1;
    }
    return empty_count;
}

bool ball_collision_mask_fixture_outline_aabb(
    const BallCollisionMaskFixture2D* fixture,
    BallCollisionAabb2D* out_aabb) {
    if (out_aabb == NULL || !ball_collision_mask_fixture_validate_outline(fixture)) {
        return false;
    }

    double min_x = fixture->outline_vertices[0].x;
    double min_y = fixture->outline_vertices[0].y;
    double max_x = fixture->outline_vertices[0].x;
    double max_y = fixture->outline_vertices[0].y;
    for (int i = 1; i < fixture->outline_vertex_count; ++i) {
        const BallCollisionVec2 vertex = fixture->outline_vertices[i];
        if (vertex.x < min_x) {
            min_x = vertex.x;
        }
        if (vertex.y < min_y) {
            min_y = vertex.y;
        }
        if (vertex.x > max_x) {
            max_x = vertex.x;
        }
        if (vertex.y > max_y) {
            max_y = vertex.y;
        }
    }

    out_aabb->min_x = min_x;
    out_aabb->min_y = min_y;
    out_aabb->max_x = max_x;
    out_aabb->max_y = max_y;
    return ball_collision_aabb_validate(out_aabb);
}

bool ball_collision_mask_fixture_write_fixture_summary(
    const BallCollisionMaskFixture2D* fixture,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0 || !ball_collision_mask_fixture_validate(fixture)) {
        return false;
    }

    const int filled_count = ball_collision_mask_fixture_filled_cell_count(fixture);
    const int empty_count = ball_collision_mask_fixture_empty_cell_count(fixture);
    if (filled_count < 0 || empty_count < 0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_fixture name=%s grid=%dx%d cell=%.3fm origin=(%.3f,%.3f)m filled=%d empty=%d outline_vertices=%d closed=%d",
        fixture->name,
        fixture->width_cells,
        fixture->height_cells,
        fixture->cell_size_m,
        fixture->local_origin_m.x,
        fixture->local_origin_m.y,
        filled_count,
        empty_count,
        fixture->outline_vertex_count,
        fixture->outline_closed ? 1 : 0);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int y = 0; y < fixture->height_cells; ++y) {
        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\nmask_row[%d]=%s",
            y,
            fixture->cells[y]);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }
    ball_collision_mask_fixture_normalize_negative_zero(buffer);
    return true;
}

bool ball_collision_mask_fixture_write_outline_summary(
    const BallCollisionMaskFixture2D* fixture,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0 || !ball_collision_mask_fixture_validate(fixture)) {
        return false;
    }

    BallCollisionVec2 centroid = {0};
    BallCollisionAabb2D aabb = {0};
    if (!ball_collision_geometry_polygon_centroid(
            fixture->outline_vertices,
            fixture->outline_vertex_count,
            &centroid) ||
        !ball_collision_mask_fixture_outline_aabb(fixture, &aabb)) {
        return false;
    }

    const double signed_area = ball_collision_geometry_polygon_signed_area(
        fixture->outline_vertices,
        fixture->outline_vertex_count);
    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_outline name=%s vertices=%d signed_area=%.3fm2 area=%.3fm2 centroid=(%.3f,%.3f)m convex=%d winding=%s aabb=(%.3f,%.3f)-(%.3f,%.3f)m",
        fixture->name,
        fixture->outline_vertex_count,
        signed_area,
        fabs(signed_area),
        centroid.x,
        centroid.y,
        ball_collision_geometry_polygon_is_convex(fixture->outline_vertices, fixture->outline_vertex_count) ? 1 : 0,
        signed_area >= 0.0 ? "ccw" : "cw",
        aabb.min_x,
        aabb.min_y,
        aabb.max_x,
        aabb.max_y);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int i = 0; i < fixture->outline_vertex_count; ++i) {
        const BallCollisionVec2 vertex = fixture->outline_vertices[i];
        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\noutline_vertex[%d]=(%.3f,%.3f)m",
            i,
            vertex.x,
            vertex.y);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }
    ball_collision_mask_fixture_normalize_negative_zero(buffer);
    return true;
}

bool ball_collision_mask_fixture_write_curated_summary(
    const char* set_name,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        set_name == NULL ||
        strcmp(set_name, "phase9_curated_v1") != 0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "collider_mask_curated_fixture set=%s fixtures=%d",
        set_name,
        ball_collision_mask_fixture_curated_count());
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int i = 0; i < ball_collision_mask_fixture_curated_count(); ++i) {
        BallCollisionMaskFixture2D fixture = {0};
        char fixture_summary[1024];
        char outline_summary[2048];
        const char* name = ball_collision_mask_fixture_curated_name(i);

        if (name == NULL ||
            !ball_collision_mask_fixture_named(name, &fixture) ||
            !ball_collision_mask_fixture_write_fixture_summary(&fixture, fixture_summary, sizeof(fixture_summary)) ||
            !ball_collision_mask_fixture_write_outline_summary(&fixture, outline_summary, sizeof(outline_summary))) {
            return false;
        }

        written = snprintf(
            buffer + offset,
            buffer_size - offset,
            "\ncurated_fixture[%d]=%s\n%s\n%s",
            i,
            fixture.name,
            fixture_summary,
            outline_summary);
        if (written < 0 || (size_t)written >= buffer_size - offset) {
            return false;
        }
        offset += (size_t)written;
    }
    return true;
}
