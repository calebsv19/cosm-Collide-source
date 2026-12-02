#ifndef BALL_APP_COLLISION_SESSION_H
#define BALL_APP_COLLISION_SESSION_H
#include <stdint.h>
int run_collision_session_app(const char* asset_root, uint64_t seed);
int run_collision_document_app(const char* asset_root, const char* path);
#endif
