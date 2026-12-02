#ifndef BALL_BOUNDED_JSON_H
#define BALL_BOUNDED_JSON_H
#include <stddef.h>

/* Application v1 documents are flat objects containing strings and integers.
 * The vendored cJSON codec owns string decoding/encoding; this layer enforces
 * strict integer spelling, bounds, Unicode and duplicate-key rules. */
#define BALL_JSON_FIELD_LIMIT 16
typedef struct BallJsonField {
    char *key;
    char *string;
    long long integer;
    int is_integer;
} BallJsonField;
typedef struct BallJsonObject {
    BallJsonField fields[BALL_JSON_FIELD_LIMIT];
    size_t count;
} BallJsonObject;
int ball_json_load(const char *path, size_t limit, BallJsonObject *out,
                   char *error, size_t error_cap);
void ball_json_dispose(BallJsonObject *object);
const BallJsonField *ball_json_field(const BallJsonObject *object, const char *key);
int ball_json_string(const BallJsonObject *object, const char *key, char *out,
                     size_t cap, int required, char *error, size_t error_cap);
int ball_json_integer(const BallJsonObject *object, const char *key, long long *out,
                      char *error, size_t error_cap);
int ball_json_keys(const BallJsonObject *object, const char *const *keys, size_t count,
                   char *error, size_t error_cap);
int ball_json_utf8(const char *string);
char *ball_json_quote(const char *string);
void ball_json_error(char *error, size_t cap, const char *message);
#endif
