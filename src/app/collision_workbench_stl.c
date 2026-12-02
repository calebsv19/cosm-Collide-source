#define _POSIX_C_SOURCE 200809L
#include "app/collision_workbench_stl.h"
#include "cJSON.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#ifdef __APPLE__
/* Darwin hides this POSIX function in strict mode. Keep spawn.h POSIX-only. */
extern char *mkdtemp(char *);
#endif

extern char **environ;
enum { BALL_STL_BRIDGE_BYTES = 512 * 1024, BALL_STL_BRIDGE_SECONDS = 330 };

static const cJSON *field(const cJSON *object, const char *key) {
    return cJSON_GetObjectItemCaseSensitive(object, key);
}

static bool error_message(char *message, size_t size, const char *text) {
    snprintf(message, size, "%s", text);
    return false;
}

static bool copy_string(char *target, size_t size, const char *text) {
    if (!text || strlen(text) >= size)
        return false;
    strcpy(target, text);
    return true;
}

static const char *setting(const char *key, const char *fallback) {
    const char *value = getenv(key);
    return value && *value ? value : fallback;
}

static double monotonic_seconds(void) {
    struct timespec time;
    if (clock_gettime(CLOCK_MONOTONIC, &time))
        return 0;
    return (double)time.tv_sec + (double)time.tv_nsec / 1e9;
}

static void scratch_path(const BallStlInspection *s, char *path, size_t size, const char *name) {
    snprintf(path, size, "%s/%s", s->temporary, name);
}

static void clean_scratch(BallStlInspection *s) {
    if (s->temporary[0]) {
        char path[BALL_STL_PATH_CAP + sizeof("/response.json")];
        scratch_path(s, path, sizeof(path), "request.json");
        unlink(path);
        scratch_path(s, path, sizeof(path), "response.json");
        unlink(path);
        rmdir(s->temporary);
        s->temporary[0] = 0;
    }
}

static void stop_child(BallStlInspection *s) {
    if (s->child > 0) {
        kill(-s->child, SIGKILL);
        while (waitpid(s->child, NULL, 0) < 0 && errno == EINTR) {}
        s->child = 0;
    }
    s->pending = false;
}

void ball_stl_inspection_close(BallStlInspection *s) {
    stop_child(s);
    clean_scratch(s);
    s->open = false;
    s->checking = false;
    s->count = s->triangle_count = 0;
    ball_stl_inspection_clear_result(s);
}

void ball_stl_inspection_clear_result(BallStlInspection *s) {
    s->result = (BallStlResult){.cell=-1, .triangle=-1, .segment=-1};
}

bool ball_stl_inspection_number(const char *text, double *value) {
    char *end = NULL;
    errno = 0;
    const double number = strtod(text, &end);
    if (end == text || *end || errno || !isfinite(number) || fabs(number) > 1e6)
        return false;
    *value = number;
    return true;
}

static void mid_slice(BallStlInspection *s) {
    const int normal[] = {2,1,0};
    const int axis = normal[s->plane];
    snprintf(s->depth, sizeof(s->depth), "%.12g", (s->bounds[0][axis]+s->bounds[1][axis])*.5);
}

void ball_stl_inspection_next_plane(BallStlInspection *s) {
    s->plane = (s->plane+1)%3;
    mid_slice(s);
}

static bool make_scratch(BallStlInspection *s) {
    int length = snprintf(s->temporary, sizeof(s->temporary), "%s/ball-stl-view-XXXXXX",
                          setting("TMPDIR", "/tmp"));
    if (length < 0 || (size_t)length >= sizeof(s->temporary)) {
        s->temporary[0] = 0;
        return false;
    }
    if (mkdtemp(s->temporary))
        return true;
    s->temporary[0] = 0;
    return false;
}

static bool start(BallStlInspection *s, const char *bundle, const char *revision,
                  const char *query, char *error, size_t size) {
    const char *python = setting("BALL_STL_WORKBENCH_PYTHON", "python3");
    const char *bridge = setting("BALL_STL_WORKBENCH_BRIDGE", "tools/collision3d/stl_workbench_bridge.py");
    const char *native = setting("BALL_STL_WORKBENCH_NATIVE", "build/contracts/rigid_scene_native");
    char out[BALL_STL_PATH_CAP + sizeof("/response.json")];
    scratch_path(s, out, sizeof(out), "response.json");
    const char *argv[] = {python, "-B", bridge, "--native", native, "--bundle", bundle,
                          "--revision", revision, query ? "--openings" : NULL, query, NULL};
    posix_spawn_file_actions_t files;
    posix_spawnattr_t attributes;
    int status = posix_spawn_file_actions_init(&files);
    if (status)
        return error_message(error, size, strerror(status));
    status = posix_spawn_file_actions_addopen(&files, STDOUT_FILENO, out, O_WRONLY|O_CREAT|O_EXCL, 0600);
    if (!status)
        status = posix_spawnattr_init(&attributes);
    if (!status) {
        status = posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
        if (!status)
            status = posix_spawnattr_setpgroup(&attributes, 0);
        if (!status)
            status = posix_spawnp(&s->child, python, &files, &attributes, (char *const *)argv, environ);
        posix_spawnattr_destroy(&attributes);
    }
    posix_spawn_file_actions_destroy(&files);
    if (status) {
        s->child = 0;
        return error_message(error, size, strerror(status));
    }
    s->deadline = monotonic_seconds()+BALL_STL_BRIDGE_SECONDS;
    s->checking = query != NULL;
    s->pending = true;
    return true;
}

bool ball_stl_inspection_open(BallStlInspection *s, const char *bundle, const char *revision,
                              char *error, size_t size) {
    if (s->pending)
        return error_message(error, size, "An STL request is already running");
    if (bundle[0] != '/' || strlen(bundle) >= sizeof(s->pending_bundle))
        return error_message(error, size, "Enter an absolute bundle directory path");
    if (strlen(revision) != 64 || strspn(revision, "0123456789abcdef") != 64)
        return error_message(error, size, "Enter the 64-character preparation revision");
    if (!make_scratch(s))
        return error_message(error, size, "Could not create a private STL inspection request");
    if (!start(s, bundle, revision, NULL, error, size)) {
        clean_scratch(s);
        return false;
    }
    strcpy(s->pending_bundle, bundle);
    strcpy(s->pending_revision, revision);
    return true;
}

static bool write_request(const BallStlInspection *s, const char *location, double radius, double clearance) {
    FILE *out = fopen(location, "wx");
    if (!out)
        return false;
    fprintf(out, "{\"schema\":\"ball_functional_openings_v1\",\"coordinate_frame\":\"prepared_source_m\","
                 "\"probes\":[{\"id\":\"workbench-path\",\"radius_m\":%.17g,\"clearance_m\":%.17g,\"path_m\":[",
            radius, clearance);
    for (size_t i=0; i<s->count; i++)
        fprintf(out, "%s[%.17g,%.17g,%.17g]", i?",":"", s->path[i][0], s->path[i][1], s->path[i][2]);
    fputs("]}]}\n",out);
    const bool written = !ferror(out);
    return fclose(out)==0 && written;
}

bool ball_stl_inspection_check(BallStlInspection *s, char *error, size_t size) {
    double radius, clearance;
    if (!s->open || s->pending || s->count<2)
        return error_message(error, size, "Pick at least two points before checking a path");
    if (!ball_stl_inspection_number(s->radius,&radius) || radius<=0 ||
        !ball_stl_inspection_number(s->clearance,&clearance) || clearance<0)
        return error_message(error, size, "Enter a positive radius and nonnegative clearance in meters");
    if (!make_scratch(s))
        return error_message(error, size, "Could not create a private probe request");
    char path[BALL_STL_PATH_CAP + sizeof("/response.json")];
    scratch_path(s, path, sizeof(path), "request.json");
    if (!write_request(s, path, radius, clearance)) {
        clean_scratch(s);
        return error_message(error, size, "Could not write the probe request");
    }
    if (!start(s, s->bundle, s->revision, path, error, size)) {
        clean_scratch(s);
        return false;
    }
    ball_stl_inspection_clear_result(s);
    return true;
}

static cJSON *read_response(BallStlInspection *s) {
    char path[BALL_STL_PATH_CAP + sizeof("/response.json")];
    scratch_path(s, path, sizeof(path), "response.json");
    FILE *stream = fopen(path, "rb");
    if (!stream)
        return NULL;
    char *buffer = malloc(BALL_STL_BRIDGE_BYTES+1);
    cJSON *value = NULL;
    if (buffer) {
        size_t len = fread(buffer, 1, BALL_STL_BRIDGE_BYTES, stream);
        if (feof(stream) && !ferror(stream)) {
            buffer[len] = 0;
            value = cJSON_ParseWithLengthOpts(buffer, len+1, NULL, 1);
        }
        free(buffer);
    }
    fclose(stream);
    return value;
}

static bool point(const cJSON *row, BallStlPoint p) {
    if (cJSON_GetArraySize(row)!=3 || !cJSON_IsArray(row))
        return false;
    for (int i=0; i<3; i++) {
        const cJSON *v = cJSON_GetArrayItem(row,i);
        if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble) || fabs(v->valuedouble)>1e6)
            return false;
        p[i] = v->valuedouble;
    }
    return true;
}

static bool triangle(const cJSON *row, BallStlTriangle *result, int cell) {
    if (!cJSON_IsArray(row) || cJSON_GetArraySize(row)!=3)
        return false;
    result->cell = cell;
    for (int i=0; i<3; i++)
        if (!point(cJSON_GetArrayItem(row,i), result->vertices[i]))
            return false;
    return true;
}

static bool triangles(const cJSON *array, BallStlInspection *s, int cell) {
    if (!cJSON_IsArray(array) || cJSON_GetArraySize(array)==0)
        return false;
    const cJSON *element;
    cJSON_ArrayForEach(element,array) {
        if (s->triangle_count>=BALL_STL_PREVIEW_TRIANGLES ||
            !triangle(element,&s->triangles[s->triangle_count],cell))
            return false;
        s->triangle_count++;
    }
    return true;
}

static bool load_preview(const cJSON *response, BallStlInspection *s) {
    const cJSON *bounds = field(response,"bounds");
    const cJSON *cells = field(response,"cells");
    const char *role = cJSON_GetStringValue(field(response,"role"));
    if (!role || (strcmp(role,"static") && strcmp(role,"dynamic")) ||
        !cJSON_IsArray(cells) || cJSON_GetArraySize(cells)>64 ||
        !point(cJSON_GetArrayItem(bounds,0),s->bounds[0]) ||
        !point(cJSON_GetArrayItem(bounds,1),s->bounds[1]) ||
        !copy_string(s->name,sizeof(s->name),cJSON_GetStringValue(field(response,"name"))) ||
        !triangles(field(response,"source"),s,-1))
        return false;
    s->fixed = !strcmp(role,"static");
    if (s->fixed != (cJSON_GetArraySize(cells)==0))
        return false;
    for (int i=0; i<3; i++)
        if (!(s->bounds[1][i]>s->bounds[0][i]))
            return false;
    int cell = 0;
    const cJSON *array;
    cJSON_ArrayForEach(array,cells)
        if (!triangles(array,s,cell++))
            return false;
    s->open = true;
    s->sampled = cJSON_IsTrue(field(response,"sampled"));
    strcpy(s->radius,"0.0005");
    strcpy(s->clearance,"0.0001");
    mid_slice(s);
    ball_stl_inspection_clear_result(s);
    return true;
}

static int optional_index(const cJSON *row, const char *key) {
    const cJSON *value = field(row,key);
    if (!cJSON_IsNumber(value) || value->valuedouble<0 || value->valuedouble>262144 ||
        value->valuedouble!=(double)value->valueint)
        return -1;
    return value->valueint;
}

static bool optional_distance(const cJSON *row, const char *key, double *distance) {
    const cJSON *value = field(row,key);
    if (!cJSON_IsNumber(value) || !isfinite(value->valuedouble) || value->valuedouble<0)
        return false;
    *distance = value->valuedouble;
    return true;
}

static bool load_result(const cJSON *row, BallStlInspection *s) {
    BallStlResult r = {.cell=-1, .triangle=-1, .segment=-1};
    const char *status = cJSON_GetStringValue(field(row,"status"));
    const char *reason = cJSON_GetStringValue(field(row,"reason"));
    if (!copy_string(r.status,sizeof(r.status),status) ||
        !copy_string(r.source,sizeof(r.source),cJSON_GetStringValue(field(row,"source"))) ||
        !copy_string(r.collider,sizeof(r.collider),cJSON_GetStringValue(field(row,"collider"))))
        return false;
    if (!strcmp(status,"passed")) {
        if (!optional_distance(row,"lower_bound_m",&r.distance_m) ||
            !optional_distance(row,"required_m",&r.required_m) || r.distance_m<=r.required_m)
            return false;
    } else if (!strcmp(status,"blocked")) {
        r.cell = optional_index(row,"cell");
        r.triangle = optional_index(row,"triangle_index");
        r.segment = optional_index(row,"segment");
        if (r.cell>=64 || r.triangle<0 || r.segment<0 ||
            !triangle(field(row,"triangle_m"),&r.witness,r.cell) ||
            !point(field(row,"center_m"),r.center) || !point(field(row,"surface_m"),r.surface) ||
            !optional_distance(row,"distance_m",&r.distance_m) ||
            !optional_distance(row,"required_m",&r.required_m) || r.distance_m>=r.required_m)
            return false;
        r.has_witness = true;
    } else if (strcmp(status,"unqualified")) {
        return false;
    }
    snprintf(r.reason,sizeof(r.reason),"%s",reason?reason:"");
    s->result = r;
    return true;
}

bool ball_stl_inspection_poll(BallStlInspection *s, char *message, size_t size, bool *failed) {
    if (!s->pending)
        return false;
    int status;
    const pid_t done = waitpid(s->child,&status,WNOHANG);
    if (done==0 || (done<0 && errno==EINTR)) {
        if (monotonic_seconds()<s->deadline)
            return false;
        stop_child(s);
        clean_scratch(s);
        *failed = true;
        snprintf(message,size,"STL inspection timed out");
        return true;
    }
    s->child = 0;
    s->pending = false;
    cJSON *report = read_response(s);
    clean_scratch(s);
    const char *error = cJSON_GetStringValue(field(report,"error"));
    const char *revision = cJSON_GetStringValue(field(report,"revision"));
    const char *expected = s->checking ? s->revision : s->pending_revision;
    *failed = true;
    if (done<0 || !WIFEXITED(status) || WEXITSTATUS(status)!=0 ||
        !cJSON_IsTrue(field(report,"ok")) || !revision || strcmp(revision,expected)) {
        snprintf(message,size,"%s",error?error:"STL bridge failed. Check the Python, bridge, and native tool paths.");
    } else if (s->checking) {
        *failed = !load_result(field(report,"result"),s);
        const char *verdict = !strcmp(s->result.status,"passed") ? "Probe clears" :
            !strcmp(s->result.status,"blocked") ? "Path blocked. Witness highlighted." :
            "Path unqualified";
        snprintf(message,size,"%s",*failed?"Invalid STL clearance response":verdict);
    } else {
        BallStlInspection *loaded = calloc(1,sizeof(*loaded));
        if (loaded && load_preview(report,loaded)) {
            strcpy(loaded->bundle,s->pending_bundle);
            strcpy(loaded->revision,s->pending_revision);
            *s = *loaded;
            *failed = false;
        }
        free(loaded);
        snprintf(message,size,"%s",*failed?"Invalid STL overlay response":"Bundle verified and admitted");
    }
    cJSON_Delete(report);
    return true;
}
