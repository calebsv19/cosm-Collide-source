#include "render/ball_bounce_sim_render3d_transform_canary.h"

#include <SDL2/SDL.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct CanaryProjection {
    double center_x;
    double center_y;
    double scale;
} CanaryProjection;

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const unsigned char* bytes = data;
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8u * i));
    return hash_bytes(hash, bytes, sizeof(bytes));
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}

static double raw_x(BallCollisionVec3 position) {
    return position.x - 0.42 * position.z;
}

static double raw_y(BallCollisionVec3 position) {
    return -position.y + 0.22 * position.z;
}

static void project(const CanaryProjection* projection,
                    BallCollisionVec3 position, int* x, int* y) {
    *x = (int)lround(BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX * 0.5 +
        (raw_x(position) - projection->center_x) * projection->scale);
    *y = (int)lround(BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX * 0.5 +
        (raw_y(position) - projection->center_y) * projection->scale);
}

static bool projection_init(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index, CanaryProjection* output) {
    if (!fixture || !output || body_index >=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D)
        return false;
    double min_x = INFINITY, min_y = INFINITY;
    double max_x = -INFINITY, max_y = -INFINITY;
    for (size_t i = 0; i < fixture->frame_count; ++i) {
        const BallCollisionVec3 position =
            fixture->frames[i].bodies[body_index].position_m;
        const double x = raw_x(position);
        const double y = raw_y(position);
        min_x = fmin(min_x, x); max_x = fmax(max_x, x);
        min_y = fmin(min_y, y); max_y = fmax(max_y, y);
    }
    const double span_x = fmax(max_x - min_x, 0.5);
    const double span_y = fmax(max_y - min_y, 0.5);
    const double usable_width =
        BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX - 120.0;
    const double usable_height =
        BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX - 140.0;
    *output = (CanaryProjection){
        .center_x = 0.5 * (min_x + max_x),
        .center_y = 0.5 * (min_y + max_y),
        .scale = fmin(usable_width / span_x, usable_height / span_y)};
    return isfinite(output->scale) && output->scale > 0.0;
}

static BallCollisionVec3 rotate_vector(
    BallCollisionQuat3D q, BallCollisionVec3 value) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!isfinite(length) || length <= 1.0e-12)
        return value;
    q.w /= length; q.x /= length; q.y /= length; q.z /= length;
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const double dot = u.x*value.x + u.y*value.y + u.z*value.z;
    const BallCollisionVec3 cross = {
        u.y*value.z - u.z*value.y,
        u.z*value.x - u.x*value.z,
        u.x*value.y - u.y*value.x};
    return (BallCollisionVec3){
        2.0*dot*u.x + (q.w*q.w - (u.x*u.x+u.y*u.y+u.z*u.z))*value.x +
            2.0*q.w*cross.x,
        2.0*dot*u.y + (q.w*q.w - (u.x*u.x+u.y*u.y+u.z*u.z))*value.y +
            2.0*q.w*cross.y,
        2.0*dot*u.z + (q.w*q.w - (u.x*u.x+u.y*u.y+u.z*u.z))*value.z +
            2.0*q.w*cross.z};
}

static void set_color(SDL_Renderer* renderer, SDL_Color color) {
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
}

static void draw_circle(SDL_Renderer* renderer, int center_x, int center_y,
                        int radius, SDL_Color color) {
    set_color(renderer, color);
    for (int y = -radius; y <= radius; ++y) {
        const int half = (int)floor(sqrt((double)(radius*radius - y*y)));
        SDL_RenderDrawLine(renderer, center_x - half, center_y + y,
            center_x + half, center_y + y);
    }
}

static void draw_orientation_axis(
    SDL_Renderer* renderer, const CanaryProjection* projection,
    BallCollisionVec3 position, BallCollisionQuat3D orientation,
    BallCollisionVec3 local_axis, SDL_Color color) {
    int center_x = 0, center_y = 0;
    project(projection, position, &center_x, &center_y);
    const BallCollisionVec3 world_axis = rotate_vector(orientation, local_axis);
    const double world_length = 42.0 / projection->scale;
    const BallCollisionVec3 end = {
        position.x + world_axis.x * world_length,
        position.y + world_axis.y * world_length,
        position.z + world_axis.z * world_length};
    int end_x = 0, end_y = 0;
    project(projection, end, &end_x, &end_y);
    set_color(renderer, color);
    SDL_RenderDrawLine(renderer, center_x, center_y, end_x, end_y);
    SDL_RenderDrawLine(renderer, center_x + 1, center_y, end_x + 1, end_y);
    draw_circle(renderer, end_x, end_y, 3, color);
}

static uint64_t surface_digest(SDL_Surface* surface) {
    if (!surface ||
        (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0))
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    for (int y = 0; y < surface->h; ++y)
        hash = hash_bytes(hash,
            (const unsigned char*)surface->pixels + (size_t)y * surface->pitch,
            (size_t)surface->w * surface->format->BytesPerPixel);
    if (SDL_MUSTLOCK(surface))
        SDL_UnlockSurface(surface);
    return hash;
}

static bool render_sample(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index, const CanaryProjection* projection,
    size_t fixture_frame_index, size_t sample_index, const char* path,
    BallRender3DTransformCanarySample* output) {
    static const SDL_Color sample_colors[4] = {
        {68, 190, 242, 255}, {98, 222, 157, 255},
        {244, 179, 68, 255}, {220, 105, 239, 255}};
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(
        0, BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX,
        BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX, 32,
        SDL_PIXELFORMAT_ARGB8888);
    SDL_Renderer* renderer = surface ? SDL_CreateSoftwareRenderer(surface) : NULL;
    if (!renderer) {
        if (surface) SDL_FreeSurface(surface);
        return false;
    }
    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);
    set_color(renderer, (SDL_Color){10, 15, 25, 255});
    SDL_RenderClear(renderer);
    set_color(renderer, (SDL_Color){39, 52, 70, 255});
    SDL_Rect frame = {36, 36,
        BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX - 72,
        BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX - 100};
    SDL_RenderDrawRect(renderer, &frame);

    int prior_x = 0, prior_y = 0;
    for (size_t i = 0; i < fixture->frame_count; i += 4) {
        int x = 0, y = 0;
        project(projection, fixture->frames[i].bodies[body_index].position_m,
            &x, &y);
        if (i) {
            set_color(renderer, i <= fixture_frame_index
                ? (SDL_Color){75, 145, 178, 210}
                : (SDL_Color){43, 59, 78, 180});
            SDL_RenderDrawLine(renderer, prior_x, prior_y, x, y);
        }
        prior_x = x; prior_y = y;
    }

    const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
        &fixture->frames[fixture_frame_index].bodies[body_index];
    int center_x = 0, center_y = 0;
    project(projection, transform->position_m, &center_x, &center_y);
    draw_circle(renderer, center_x, center_y, 15, sample_colors[sample_index]);
    draw_circle(renderer, center_x, center_y, 6,
        (SDL_Color){238, 246, 255, 255});
    draw_orientation_axis(renderer, projection, transform->position_m,
        transform->orientation, (BallCollisionVec3){1.0, 0.0, 0.0},
        (SDL_Color){255, 102, 112, 255});
    draw_orientation_axis(renderer, projection, transform->position_m,
        transform->orientation, (BallCollisionVec3){0.0, 1.0, 0.0},
        (SDL_Color){104, 238, 154, 255});
    draw_orientation_axis(renderer, projection, transform->position_m,
        transform->orientation, (BallCollisionVec3){0.0, 0.0, 1.0},
        (SDL_Color){105, 165, 255, 255});

    const int timeline_y = BALL_RENDER3D_TRANSFORM_CANARY_HEIGHT_PX - 34;
    set_color(renderer, (SDL_Color){58, 72, 92, 255});
    SDL_RenderDrawLine(renderer, 70, timeline_y,
        BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX - 70, timeline_y);
    for (size_t i = 0; i < BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT; ++i) {
        const int x = 70 + (int)i *
            (BALL_RENDER3D_TRANSFORM_CANARY_WIDTH_PX - 140) /
            (BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT - 1);
        draw_circle(renderer, x, timeline_y, i == sample_index ? 8 : 5,
            sample_colors[i]);
    }
    SDL_RenderPresent(renderer);
    const uint64_t pixel_digest = surface_digest(surface);
    SDL_Surface* saved_surface = SDL_ConvertSurfaceFormat(
        surface, SDL_PIXELFORMAT_RGB24, 0);
    const bool saved = pixel_digest != 0 && saved_surface &&
        SDL_SaveBMP(saved_surface, path) == 0;
    if (saved_surface)
        SDL_FreeSurface(saved_surface);
    SDL_DestroyRenderer(renderer);
    SDL_FreeSurface(surface);
    if (!saved)
        return false;
    *output = (BallRender3DTransformCanarySample){
        .fixture_frame_index = fixture_frame_index,
        .tick = fixture->frames[fixture_frame_index].tick,
        .time_s = fixture->frames[fixture_frame_index].tick * fixture->fixed_dt_s,
        .body_id = transform->body_id,
        .position_m = transform->position_m,
        .orientation = transform->orientation,
        .center_x_px = center_x,
        .center_y_px = center_y,
        .pixel_digest = pixel_digest};
    snprintf(output->image_path, sizeof(output->image_path), "%s", path);
    return true;
}

static double world_distance(BallCollisionVec3 a, BallCollisionVec3 b) {
    const double x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
    return sqrt(x*x + y*y + z*z);
}

static double screen_distance(
    const BallRender3DTransformCanarySample* a,
    const BallRender3DTransformCanarySample* b) {
    const double x = (double)a->center_x_px - b->center_x_px;
    const double y = (double)a->center_y_px - b->center_y_px;
    return sqrt(x*x + y*y);
}

static uint64_t report_digest(
    const BallRender3DTransformCanaryReport* report) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_bytes(hash, report->schema, strlen(report->schema) + 1u);
    hash = hash_u64(hash, report->fixture_digest);
    hash = hash_u64(hash, report->body_index);
    hash = hash_u64(hash, (uint64_t)report->body_id);
    hash = hash_u64(hash, report->sample_count);
    for (size_t i = 0; i < report->sample_count; ++i) {
        const BallRender3DTransformCanarySample* sample = &report->samples[i];
        hash = hash_u64(hash, sample->fixture_frame_index);
        hash = hash_u64(hash, sample->tick);
        hash = hash_double(hash, sample->time_s);
        hash = hash_double(hash, sample->position_m.x);
        hash = hash_double(hash, sample->position_m.y);
        hash = hash_double(hash, sample->position_m.z);
        hash = hash_double(hash, sample->orientation.w);
        hash = hash_double(hash, sample->orientation.x);
        hash = hash_double(hash, sample->orientation.y);
        hash = hash_double(hash, sample->orientation.z);
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->center_x_px);
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->center_y_px);
        hash = hash_u64(hash, sample->pixel_digest);
    }
    hash = hash_double(hash, report->maximum_world_displacement_m);
    return hash_double(hash, report->maximum_screen_displacement_px);
}

bool ball_bounce_sim_render3d_transform_canary(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index, const char* output_directory,
    BallRender3DTransformCanaryReport* output) {
    if (!fixture || !output_directory || !output_directory[0] || !output ||
        body_index >= BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D ||
        !ball_rigid_compound_scene_transform_fixture_3d_validate(fixture))
        return false;
    CanaryProjection projection;
    if (!projection_init(fixture, body_index, &projection))
        return false;
    BallRender3DTransformCanaryReport report = {0};
    snprintf(report.schema, sizeof(report.schema), "%s",
        BALL_RENDER3D_TRANSFORM_CANARY_SCHEMA);
    report.fixture_digest = fixture->fixture_digest;
    report.body_index = body_index;
    report.body_id = fixture->sources[body_index].body_id;
    report.sample_count = BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT;
    for (size_t i = 0; i < report.sample_count; ++i) {
        const size_t frame_index = i * (fixture->frame_count - 1u) /
            (report.sample_count - 1u);
        char path[512];
        const int count = snprintf(path, sizeof(path), "%s/frame_%04llu.bmp",
            output_directory,
            (unsigned long long)fixture->frames[frame_index].tick);
        if (count <= 0 || (size_t)count >= sizeof(path) ||
            !render_sample(fixture, body_index, &projection, frame_index, i,
                path, &report.samples[i]))
            return false;
    }
    for (size_t i = 0; i < report.sample_count; ++i)
        for (size_t j = i + 1; j < report.sample_count; ++j) {
            report.maximum_world_displacement_m = fmax(
                report.maximum_world_displacement_m,
                world_distance(report.samples[i].position_m,
                    report.samples[j].position_m));
            report.maximum_screen_displacement_px = fmax(
                report.maximum_screen_displacement_px,
                screen_distance(&report.samples[i], &report.samples[j]));
        }
    report.report_digest = report_digest(&report);
    if (!ball_bounce_sim_render3d_transform_canary_report_validate(&report))
        return false;
    *output = report;
    return true;
}

bool ball_bounce_sim_render3d_transform_canary_report_validate(
    const BallRender3DTransformCanaryReport* report) {
    if (!report || strcmp(report->schema, BALL_RENDER3D_TRANSFORM_CANARY_SCHEMA) ||
        !report->fixture_digest || report->sample_count !=
            BALL_RENDER3D_TRANSFORM_CANARY_FRAME_COUNT ||
        report->body_index >=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D ||
        !report->body_id || !isfinite(report->maximum_world_displacement_m) ||
        !isfinite(report->maximum_screen_displacement_px) ||
        report->maximum_world_displacement_m <= 0.0 ||
        report->maximum_screen_displacement_px < 20.0)
        return false;
    for (size_t i = 0; i < report->sample_count; ++i) {
        const BallRender3DTransformCanarySample* sample = &report->samples[i];
        if (sample->body_id != report->body_id || !sample->image_path[0] ||
            !sample->pixel_digest || !isfinite(sample->time_s) ||
            (i && sample->tick <= report->samples[i - 1].tick))
            return false;
        for (size_t j = 0; j < i; ++j)
            if (sample->pixel_digest == report->samples[j].pixel_digest)
                return false;
    }
    return report->report_digest == report_digest(report);
}

bool ball_bounce_sim_render3d_transform_canary_report_write(
    const BallRender3DTransformCanaryReport* report, const char* path) {
    if (!ball_bounce_sim_render3d_transform_canary_report_validate(report) ||
        !path || !path[0])
        return false;
    FILE* file = fopen(path, "wb");
    if (!file)
        return false;
    bool ok = fprintf(file,
        "%s\nfixture_digest=%016llx\nbody_index=%zu\nbody_id=%d\n"
        "sample_count=%zu\nmaximum_world_displacement_m=%.12f\n"
        "maximum_screen_displacement_px=%.6f\nreport_digest=%016llx\n",
        report->schema, (unsigned long long)report->fixture_digest,
        report->body_index, report->body_id, report->sample_count,
        report->maximum_world_displacement_m,
        report->maximum_screen_displacement_px,
        (unsigned long long)report->report_digest) > 0;
    for (size_t i = 0; ok && i < report->sample_count; ++i) {
        const BallRender3DTransformCanarySample* sample = &report->samples[i];
        ok = fprintf(file,
            "sample=%zu tick=%llu time_s=%.6f body_id=%d "
            "position_m=(%.12f,%.12f,%.12f) "
            "orientation=(%.12f,%.12f,%.12f,%.12f) center_px=(%d,%d) "
            "pixel_digest=%016llx image=%s\n",
            i, (unsigned long long)sample->tick, sample->time_s,
            sample->body_id, sample->position_m.x, sample->position_m.y,
            sample->position_m.z, sample->orientation.w,
            sample->orientation.x, sample->orientation.y,
            sample->orientation.z, sample->center_x_px, sample->center_y_px,
            (unsigned long long)sample->pixel_digest,
            sample->image_path) > 0;
    }
    return fclose(file) == 0 && ok;
}
