#ifndef BALL_COLLISION_REPRESENTATION_DIGEST_3D_H
#define BALL_COLLISION_REPRESENTATION_DIGEST_3D_H

#include <stdbool.h>
#include <stddef.h>

bool ball_collision_representation_sha256_file_3d(
    const char* path, char output_hex[65]);
bool ball_collision_representation_sha256_bytes_3d(
    const void* bytes, size_t size, char output_hex[65]);

#endif
