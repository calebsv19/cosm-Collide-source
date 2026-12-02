#include "physics/collision2d/collision_compound_contacts_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision2d/collision_geometry_2d.h"

static bool ball_compound_contact_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_compound_contact_append(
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

static int ball_compound_contact_wall_index(int wall_body_id, int wall_body_id_base) {
    const int wall_index = wall_body_id - wall_body_id_base;
    return wall_index >= 0 && wall_index < BALL_ROOM_WALL_COUNT ? wall_index : -1;
}

static bool ball_compound_contact_store_records(
    BallCompoundRoomContactSummary2D* summary,
    int part_index,
    BallCollisionShapeKind2D part_shape_kind,
    int wall_body_id_base,
    const BallContactManifold2D* contacts,
    int contact_count) {
    if (summary == NULL ||
        contacts == NULL ||
        part_index < 0 ||
        part_index >= BALL_COLLISION_COMPOUND_MAX_PARTS ||
        contact_count < 0 ||
        summary->total_count < 0 ||
        summary->total_count + contact_count > BALL_COMPOUND_ROOM_MAX_CONTACTS) {
        return false;
    }

    for (int i = 0; i < contact_count; ++i) {
        const int wall_index = ball_compound_contact_wall_index(
            contacts[i].body_b_id,
            wall_body_id_base);
        if (wall_index < 0 || !ball_contact_manifold_validate(&contacts[i])) {
            return false;
        }

        BallCompoundRoomContactRecord2D* record = &summary->records[summary->total_count];
        record->part_index = part_index;
        record->part_shape_kind = part_shape_kind;
        record->manifold = contacts[i];
        ++summary->total_count;
        ++summary->wall_counts[wall_index];
        ++summary->part_counts[part_index];
    }

    return true;
}

static int ball_compound_contact_part_room_walls(
    int compound_body_id,
    int wall_body_id_base,
    const BallCollisionShape2D* part,
    BallCollisionVec2 compound_position_m,
    double compound_angle_rad,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_contacts,
    int contact_capacity) {
    if (!ball_collision_shape_validate(part) ||
        !ball_compound_contact_is_finite_vec2(compound_position_m) ||
        !isfinite(compound_angle_rad) ||
        out_contacts == NULL ||
        contact_capacity < BALL_ROOM_WALL_COUNT) {
        return -1;
    }

    const BallCollisionVec2 part_position_m =
        ball_collision_geometry_transform_point(part->offset_m, compound_position_m, compound_angle_rad);

    switch (part->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return ball_contact_circle_room_walls(
                compound_body_id,
                wall_body_id_base,
                part_position_m,
                part->data.circle.radius_m,
                room_width_m,
                room_height_m,
                out_contacts,
                contact_capacity);

        case BALL_COLLISION_SHAPE_BOX: {
            const double half_width = part->data.box.half_width_m;
            const double half_height = part->data.box.half_height_m;
            const BallCollisionVec2 box_vertices[4] = {
                {-half_width, -half_height},
                {half_width, -half_height},
                {half_width, half_height},
                {-half_width, half_height},
            };
            return ball_contact_polygon_room_walls(
                compound_body_id,
                wall_body_id_base,
                box_vertices,
                4,
                part_position_m,
                compound_angle_rad,
                room_width_m,
                room_height_m,
                out_contacts,
                contact_capacity);
        }

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            return ball_contact_polygon_room_walls(
                compound_body_id,
                wall_body_id_base,
                part->data.polygon.vertices,
                part->data.polygon.vertex_count,
                part_position_m,
                compound_angle_rad,
                room_width_m,
                room_height_m,
                out_contacts,
                contact_capacity);

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return -1;
    }
}

bool ball_compound_room_contact_summary_validate(
    const BallCompoundRoomContactSummary2D* summary,
    int part_count) {
    if (summary == NULL ||
        part_count <= 0 ||
        part_count > BALL_COLLISION_COMPOUND_MAX_PARTS ||
        summary->total_count < 0 ||
        summary->total_count > BALL_COMPOUND_ROOM_MAX_CONTACTS) {
        return false;
    }

    int wall_total = 0;
    for (int i = 0; i < BALL_ROOM_WALL_COUNT; ++i) {
        if (summary->wall_counts[i] < 0) {
            return false;
        }
        wall_total += summary->wall_counts[i];
    }

    int part_total = 0;
    for (int i = 0; i < BALL_COLLISION_COMPOUND_MAX_PARTS; ++i) {
        if (summary->part_counts[i] < 0) {
            return false;
        }
        if (i >= part_count && summary->part_counts[i] != 0) {
            return false;
        }
        part_total += summary->part_counts[i];
    }

    if (wall_total != summary->total_count || part_total != summary->total_count) {
        return false;
    }

    for (int i = 0; i < summary->total_count; ++i) {
        const BallCompoundRoomContactRecord2D* record = &summary->records[i];
        if (record->part_index < 0 ||
            record->part_index >= part_count ||
            record->part_shape_kind == BALL_COLLISION_SHAPE_INVALID ||
            !ball_contact_manifold_validate(&record->manifold)) {
            return false;
        }
    }

    return true;
}

int ball_contact_compound_room_walls(
    int compound_body_id,
    int wall_body_id_base,
    const BallCollisionCompoundShape2D* compound_shape,
    BallCollisionVec2 compound_position_m,
    double compound_angle_rad,
    double room_width_m,
    double room_height_m,
    BallCompoundRoomContactSummary2D* out_summary) {
    if (compound_body_id < 0 ||
        wall_body_id_base < 0 ||
        !ball_collision_compound_shape_validate(compound_shape) ||
        !ball_compound_contact_is_finite_vec2(compound_position_m) ||
        !isfinite(compound_angle_rad) ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0 ||
        out_summary == NULL) {
        return -1;
    }

    BallCompoundRoomContactSummary2D summary = {0};
    for (int part_index = 0; part_index < compound_shape->part_count; ++part_index) {
        BallContactManifold2D part_contacts[BALL_ROOM_WALL_COUNT];
        memset(part_contacts, 0, sizeof(part_contacts));
        const BallCollisionShape2D* part = &compound_shape->parts[part_index].shape;
        const int part_count = ball_compound_contact_part_room_walls(
            compound_body_id,
            wall_body_id_base,
            part,
            compound_position_m,
            compound_angle_rad,
            room_width_m,
            room_height_m,
            part_contacts,
            BALL_ROOM_WALL_COUNT);
        if (part_count < 0 ||
            !ball_compound_contact_store_records(
                &summary,
                part_index,
                part->kind,
                wall_body_id_base,
                part_contacts,
                part_count)) {
            return -1;
        }
    }

    if (!ball_compound_room_contact_summary_validate(&summary, compound_shape->part_count)) {
        return -1;
    }

    *out_summary = summary;
    return summary.total_count;
}

bool ball_compound_room_contact_summary_write(
    const BallCompoundRoomContactSummary2D* summary,
    int part_count,
    char* buffer,
    size_t buffer_size) {
    if (!ball_compound_room_contact_summary_validate(summary, part_count) ||
        buffer == NULL ||
        buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "compound_contacts total=%d parts=%d wall_left=%d wall_right=%d wall_floor=%d wall_ceiling=%d",
        summary->total_count,
        part_count,
        summary->wall_counts[BALL_ROOM_WALL_LEFT],
        summary->wall_counts[BALL_ROOM_WALL_RIGHT],
        summary->wall_counts[BALL_ROOM_WALL_FLOOR],
        summary->wall_counts[BALL_ROOM_WALL_CEILING]);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    for (int part_index = 0; part_index < part_count; ++part_index) {
        char part_line[128];
        written = snprintf(
            part_line,
            sizeof(part_line),
            "\ncompound_part_contacts[%d]=%d",
            part_index,
            summary->part_counts[part_index]);
        if (written < 0 || (size_t)written >= sizeof(part_line) ||
            !ball_compound_contact_append(buffer, buffer_size, &offset, part_line)) {
            return false;
        }
    }

    for (int i = 0; i < summary->total_count; ++i) {
        char manifold_summary[512];
        char record_prefix[128];
        const BallCompoundRoomContactRecord2D* record = &summary->records[i];
        if (!ball_contact_manifold_write_summary(
                &record->manifold,
                manifold_summary,
                sizeof(manifold_summary))) {
            return false;
        }

        written = snprintf(
            record_prefix,
            sizeof(record_prefix),
            "\ncompound_contact[%d]=part=%d part_shape=%s ",
            i,
            record->part_index,
            ball_collision_shape_kind_name(record->part_shape_kind));
        if (written < 0 || (size_t)written >= sizeof(record_prefix) ||
            !ball_compound_contact_append(buffer, buffer_size, &offset, record_prefix) ||
            !ball_compound_contact_append(buffer, buffer_size, &offset, manifold_summary)) {
            return false;
        }
    }

    return true;
}
