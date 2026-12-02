#ifndef BALL_BOUNCE_COLLISION_COMPOUND_CONTACTS_2D_H
#define BALL_BOUNCE_COLLISION_COMPOUND_CONTACTS_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"

enum {
    BALL_COMPOUND_ROOM_MAX_CONTACTS =
        BALL_COLLISION_COMPOUND_MAX_PARTS * BALL_ROOM_WALL_COUNT
};

typedef struct BallCompoundRoomContactRecord2D {
    int part_index;
    BallCollisionShapeKind2D part_shape_kind;
    BallContactManifold2D manifold;
} BallCompoundRoomContactRecord2D;

typedef struct BallCompoundRoomContactSummary2D {
    int total_count;
    int wall_counts[BALL_ROOM_WALL_COUNT];
    int part_counts[BALL_COLLISION_COMPOUND_MAX_PARTS];
    BallCompoundRoomContactRecord2D records[BALL_COMPOUND_ROOM_MAX_CONTACTS];
} BallCompoundRoomContactSummary2D;

bool ball_compound_room_contact_summary_validate(
    const BallCompoundRoomContactSummary2D* summary,
    int part_count);
int ball_contact_compound_room_walls(
    int compound_body_id,
    int wall_body_id_base,
    const BallCollisionCompoundShape2D* compound_shape,
    BallCollisionVec2 compound_position_m,
    double compound_angle_rad,
    double room_width_m,
    double room_height_m,
    BallCompoundRoomContactSummary2D* out_summary);
bool ball_compound_room_contact_summary_write(
    const BallCompoundRoomContactSummary2D* summary,
    int part_count,
    char* buffer,
    size_t buffer_size);

#endif
