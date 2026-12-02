#include "render/ball_bounce_sim_render3d_source_mesh_canary.h"

#include "core_mesh_asset.h"
#include "core_mesh_compile.h"

#include <SDL2/SDL.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct SourceMeshProjection {
    double center_x;
    double center_y;
    double scale;
} SourceMeshProjection;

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

static void project(const SourceMeshProjection* projection,
                    BallCollisionVec3 position, double* x, double* y) {
    *x = BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX * 0.5 +
        (raw_x(position) - projection->center_x) * projection->scale;
    *y = BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX * 0.5 +
        (raw_y(position) - projection->center_y) * projection->scale;
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x - b.x, a.y - b.y, a.z - b.z};
}

static BallCollisionVec3 scale_vector(BallCollisionVec3 value, double scale) {
    return (BallCollisionVec3){
        value.x * scale, value.y * scale, value.z * scale};
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

static BallCollisionVec3 cross(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){
        a.y*b.z - a.z*b.y,
        a.z*b.x - a.x*b.z,
        a.x*b.y - a.y*b.x};
}

static double length(BallCollisionVec3 value) {
    return sqrt(dot(value, value));
}

static BallCollisionVec3 normalize(BallCollisionVec3 value) {
    const double magnitude = length(value);
    return magnitude > 1.0e-12
        ? scale_vector(value, 1.0 / magnitude)
        : (BallCollisionVec3){0.0, 0.0, 1.0};
}

static BallCollisionVec3 rotate_vector(
    BallCollisionQuat3D q, BallCollisionVec3 value) {
    const double magnitude = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!isfinite(magnitude) || magnitude <= 1.0e-12)
        return value;
    q.w /= magnitude; q.x /= magnitude; q.y /= magnitude; q.z /= magnitude;
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    return add(add(scale_vector(u, 2.0 * dot(u, value)),
                   scale_vector(value, q.w*q.w - dot(u, u))),
               scale_vector(cross(u, value), 2.0 * q.w));
}

static BallCollisionVec3 source_to_principal(
    const BallCompoundSceneSourceMeshBinding3D* binding,
    BallCollisionVec3 source) {
    const BallCollisionVec3 centered = subtract(source, binding->source_center_m);
    const BallCollisionMat3D matrix = binding->principal_to_source;
    return (BallCollisionVec3){
        matrix.m[0][0]*centered.x + matrix.m[1][0]*centered.y +
            matrix.m[2][0]*centered.z,
        matrix.m[0][1]*centered.x + matrix.m[1][1]*centered.y +
            matrix.m[2][1]*centered.z,
        matrix.m[0][2]*centered.x + matrix.m[1][2]*centered.y +
            matrix.m[2][2]*centered.z};
}

static BallCollisionVec3 source_to_world(
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const BallRigidCompoundSceneTransformFixtureTransform3D* transform,
    CoreObjectVec3 source) {
    const BallCollisionVec3 principal = source_to_principal(binding,
        (BallCollisionVec3){source.x, source.y, source.z});
    return add(transform->position_m,
        rotate_vector(transform->orientation, principal));
}

static bool compile_source_mesh(
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const char* source_mesh_path, CoreMeshAssetRuntimeDocument* runtime) {
    if (!binding || !source_mesh_path || !source_mesh_path[0] || !runtime)
        return false;
    CoreMeshAssetAuthoringDocument authoring;
    core_mesh_asset_authoring_document_init(&authoring);
    const CoreResult id_result = core_mesh_asset_authoring_contract_set_asset_id(
        &authoring.contract, binding->source_asset_id);
    authoring.contract.source_mode = CORE_MESH_ASSET_SOURCE_MODE_IMPORTED_MESH;
    authoring.has_imported_mesh_source = true;
    authoring.imported_mesh_source.source_format =
        CORE_MESH_ASSET_IMPORTED_MESH_SOURCE_FORMAT_STL;
    snprintf(authoring.imported_mesh_source.import_id,
        sizeof(authoring.imported_mesh_source.import_id), "%s_import",
        binding->source_asset_id);
    snprintf(authoring.imported_mesh_source.source_uri,
        sizeof(authoring.imported_mesh_source.source_uri), "%s",
        source_mesh_path);
    authoring.imported_mesh_source.topology_closed_volume_observed = true;
    authoring.imported_mesh_source.topology_manifold_observed = true;
    char runtime_id[64];
    snprintf(runtime_id, sizeof(runtime_id), "%.54s_render_runtime",
        binding->source_asset_id);
    const CoreResult compile_result = id_result.code == CORE_OK
        ? core_mesh_compile_imported_mesh_to_runtime_document(
            &authoring, NULL, runtime_id, runtime)
        : id_result;
    core_mesh_asset_authoring_document_free(&authoring);
    return compile_result.code == CORE_OK &&
        core_mesh_asset_runtime_document_validate(runtime).code == CORE_OK &&
        !strcmp(runtime->contract.source_asset_id, binding->source_asset_id);
}

static bool projection_init(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const CoreMeshAssetRuntimeDocument* mesh, SourceMeshProjection* output) {
    double min_x = INFINITY, min_y = INFINITY;
    double max_x = -INFINITY, max_y = -INFINITY;
    for (size_t frame = 0; frame < fixture->frame_count; ++frame) {
        const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
            &fixture->frames[frame].bodies[binding->body_index];
        for (size_t vertex = 0; vertex < mesh->vertex_count; ++vertex) {
            const BallCollisionVec3 world = source_to_world(binding, transform,
                mesh->vertices[vertex].position);
            min_x = fmin(min_x, raw_x(world));
            max_x = fmax(max_x, raw_x(world));
            min_y = fmin(min_y, raw_y(world));
            max_y = fmax(max_y, raw_y(world));
        }
    }
    const double span_x = max_x - min_x;
    const double span_y = max_y - min_y;
    if (!isfinite(span_x) || !isfinite(span_y) || span_x <= 0 || span_y <= 0)
        return false;
    *output = (SourceMeshProjection){
        .center_x = 0.5 * (min_x + max_x),
        .center_y = 0.5 * (min_y + max_y),
        .scale = fmin(
            (BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX - 96.0) / span_x,
            (BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX - 152.0) / span_y)};
    return isfinite(output->scale) && output->scale > 0.0;
}

static uint64_t surface_digest(SDL_Surface* surface) {
    if (!surface || (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0))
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

static double edge(double ax, double ay, double bx, double by,
                   double px, double py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

static bool raster_triangle(SDL_Surface* surface, double* depth,
    const SourceMeshProjection* projection, const BallCollisionVec3 world[3],
    SDL_Color base_color, size_t* covered, int bounds[4]) {
    double x[3], y[3], z[3];
    const BallCollisionVec3 camera_ray = normalize(
        (BallCollisionVec3){-0.42, -0.22, -1.0});
    for (size_t i = 0; i < 3; ++i) {
        project(projection, world[i], &x[i], &y[i]);
        z[i] = dot(world[i], camera_ray);
    }
    const double area = edge(x[0], y[0], x[1], y[1], x[2], y[2]);
    if (fabs(area) <= 1.0e-9)
        return true;
    int min_x = (int)floor(fmin(x[0], fmin(x[1], x[2])));
    int max_x = (int)ceil(fmax(x[0], fmax(x[1], x[2])));
    int min_y = (int)floor(fmin(y[0], fmin(y[1], y[2])));
    int max_y = (int)ceil(fmax(y[0], fmax(y[1], y[2])));
    min_x = min_x < 0 ? 0 : min_x;
    min_y = min_y < 0 ? 0 : min_y;
    max_x = max_x >= surface->w ? surface->w - 1 : max_x;
    max_y = max_y >= surface->h ? surface->h - 1 : max_y;
    const BallCollisionVec3 normal = normalize(cross(
        subtract(world[1], world[0]), subtract(world[2], world[0])));
    const BallCollisionVec3 light = normalize(
        (BallCollisionVec3){-0.35, -0.75, -0.55});
    const double intensity = 0.32 + 0.68 * fabs(dot(normal, light));
    const Uint32 color = SDL_MapRGB(surface->format,
        (Uint8)fmin(255.0, base_color.r * intensity),
        (Uint8)fmin(255.0, base_color.g * intensity),
        (Uint8)fmin(255.0, base_color.b * intensity));
    for (int py = min_y; py <= max_y; ++py) {
        Uint32* row = (Uint32*)((unsigned char*)surface->pixels +
            (size_t)py * surface->pitch);
        for (int px = min_x; px <= max_x; ++px) {
            const double sample_x = px + 0.5;
            const double sample_y = py + 0.5;
            const double w0 = edge(x[1], y[1], x[2], y[2],
                sample_x, sample_y) / area;
            const double w1 = edge(x[2], y[2], x[0], y[0],
                sample_x, sample_y) / area;
            const double w2 = 1.0 - w0 - w1;
            if (w0 < -1.0e-9 || w1 < -1.0e-9 || w2 < -1.0e-9)
                continue;
            const size_t index = (size_t)py * (size_t)surface->w + (size_t)px;
            const double fragment_depth = w0*z[0] + w1*z[1] + w2*z[2];
            if (fragment_depth >= depth[index])
                continue;
            if (depth[index] == DBL_MAX) {
                ++*covered;
                bounds[0] = px < bounds[0] ? px : bounds[0];
                bounds[1] = py < bounds[1] ? py : bounds[1];
                bounds[2] = px > bounds[2] ? px : bounds[2];
                bounds[3] = py > bounds[3] ? py : bounds[3];
            }
            depth[index] = fragment_depth;
            row[px] = color;
        }
    }
    return true;
}

static void set_color(SDL_Renderer* renderer, SDL_Color color) {
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
}

static void draw_trajectory(SDL_Renderer* renderer,
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const SourceMeshProjection* projection, size_t fixture_frame_index) {
    int prior_x = 0, prior_y = 0;
    for (size_t frame = 0; frame < fixture->frame_count; frame += 4) {
        double projected_x = 0, projected_y = 0;
        project(projection,
            fixture->frames[frame].bodies[binding->body_index].position_m,
            &projected_x, &projected_y);
        const int x = (int)lround(projected_x);
        const int y = (int)lround(projected_y);
        if (frame) {
            set_color(renderer, frame <= fixture_frame_index
                ? (SDL_Color){66, 135, 171, 210}
                : (SDL_Color){39, 54, 73, 180});
            SDL_RenderDrawLine(renderer, prior_x, prior_y, x, y);
        }
        prior_x = x;
        prior_y = y;
    }
}

static bool render_sample(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const CoreMeshAssetRuntimeDocument* mesh,
    const SourceMeshProjection* projection, size_t fixture_frame_index,
    size_t sample_index, const char* path,
    BallRender3DSourceMeshCanarySample* output) {
    static const SDL_Color sample_colors[4] = {
        {54, 188, 242, 255}, {83, 221, 153, 255},
        {242, 170, 56, 255}, {210, 95, 235, 255}};
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(0,
        BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX,
        BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX, 32,
        SDL_PIXELFORMAT_ARGB8888);
    SDL_Renderer* renderer = surface ? SDL_CreateSoftwareRenderer(surface) : NULL;
    const size_t pixel_count = (size_t)BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX *
        BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX;
    double* depth = malloc(pixel_count * sizeof(*depth));
    if (!renderer || !depth) {
        free(depth);
        if (renderer) SDL_DestroyRenderer(renderer);
        if (surface) SDL_FreeSurface(surface);
        return false;
    }
    for (size_t pixel = 0; pixel < pixel_count; ++pixel)
        depth[pixel] = DBL_MAX;
    set_color(renderer, (SDL_Color){10, 15, 25, 255});
    SDL_RenderClear(renderer);
    set_color(renderer, (SDL_Color){38, 51, 69, 255});
    const SDL_Rect frame = {36, 36,
        BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX - 72,
        BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX - 100};
    SDL_RenderDrawRect(renderer, &frame);
    draw_trajectory(renderer, fixture, binding, projection,
        fixture_frame_index);
    SDL_RenderPresent(renderer);

    const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
        &fixture->frames[fixture_frame_index].bodies[binding->body_index];
    size_t covered = 0;
    int bounds[4] = {surface->w, surface->h, -1, -1};
    for (size_t triangle_index = 0; triangle_index < mesh->triangle_count;
         ++triangle_index) {
        const CoreMeshAssetRuntimeTriangle* triangle =
            &mesh->triangles[triangle_index];
        const BallCollisionVec3 world[3] = {
            source_to_world(binding, transform,
                mesh->vertices[triangle->a].position),
            source_to_world(binding, transform,
                mesh->vertices[triangle->b].position),
            source_to_world(binding, transform,
                mesh->vertices[triangle->c].position)};
        if (!raster_triangle(surface, depth, projection, world,
                sample_colors[sample_index], &covered, bounds)) {
            free(depth); SDL_DestroyRenderer(renderer); SDL_FreeSurface(surface);
            return false;
        }
    }
    free(depth);
    if (!covered || bounds[2] < bounds[0] || bounds[3] < bounds[1]) {
        SDL_DestroyRenderer(renderer); SDL_FreeSurface(surface);
        return false;
    }

    set_color(renderer, (SDL_Color){228, 241, 251, 190});
    for (size_t triangle_index = 0; triangle_index < mesh->triangle_count;
         ++triangle_index) {
        const CoreMeshAssetRuntimeTriangle* triangle =
            &mesh->triangles[triangle_index];
        const size_t indices[3] = {triangle->a, triangle->b, triangle->c};
        int x[3], y[3];
        for (size_t vertex = 0; vertex < 3; ++vertex) {
            double px = 0, py = 0;
            project(projection, source_to_world(binding, transform,
                mesh->vertices[indices[vertex]].position), &px, &py);
            x[vertex] = (int)lround(px); y[vertex] = (int)lround(py);
        }
        SDL_RenderDrawLine(renderer, x[0], y[0], x[1], y[1]);
        SDL_RenderDrawLine(renderer, x[1], y[1], x[2], y[2]);
        SDL_RenderDrawLine(renderer, x[2], y[2], x[0], y[0]);
    }

    double center_x_double = 0, center_y_double = 0;
    project(projection, transform->position_m,
        &center_x_double, &center_y_double);
    const int center_x = (int)lround(center_x_double);
    const int center_y = (int)lround(center_y_double);
    set_color(renderer, (SDL_Color){247, 250, 255, 230});
    SDL_RenderDrawLine(renderer, center_x - 4, center_y, center_x + 4, center_y);
    SDL_RenderDrawLine(renderer, center_x, center_y - 4, center_x, center_y + 4);

    const int timeline_y = BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX - 34;
    set_color(renderer, (SDL_Color){58, 72, 92, 255});
    SDL_RenderDrawLine(renderer, 70, timeline_y,
        BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX - 70, timeline_y);
    for (size_t i = 0; i < BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT; ++i) {
        const int x = 70 + (int)i *
            (BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX - 140) /
            (BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT - 1);
        const int radius = i == sample_index ? 7 : 4;
        set_color(renderer, sample_colors[i]);
        SDL_Rect marker = {x - radius, timeline_y - radius,
            2*radius + 1, 2*radius + 1};
        SDL_RenderFillRect(renderer, &marker);
    }
    SDL_RenderPresent(renderer);
    const uint64_t pixel_digest = surface_digest(surface);
    SDL_Surface* saved_surface = SDL_ConvertSurfaceFormat(
        surface, SDL_PIXELFORMAT_RGB24, 0);
    const bool saved = pixel_digest && saved_surface &&
        SDL_SaveBMP(saved_surface, path) == 0;
    if (saved_surface) SDL_FreeSurface(saved_surface);
    SDL_DestroyRenderer(renderer);
    SDL_FreeSurface(surface);
    if (!saved)
        return false;
    *output = (BallRender3DSourceMeshCanarySample){
        .fixture_frame_index = fixture_frame_index,
        .tick = fixture->frames[fixture_frame_index].tick,
        .time_s = fixture->frames[fixture_frame_index].tick * fixture->fixed_dt_s,
        .position_m = transform->position_m,
        .orientation = transform->orientation,
        .center_x_px = center_x,
        .center_y_px = center_y,
        .mesh_min_x_px = bounds[0],
        .mesh_min_y_px = bounds[1],
        .mesh_max_x_px = bounds[2],
        .mesh_max_y_px = bounds[3],
        .covered_pixel_count = covered,
        .pixel_digest = pixel_digest};
    snprintf(output->image_path, sizeof(output->image_path), "%s", path);
    return true;
}

static double world_distance(BallCollisionVec3 a, BallCollisionVec3 b) {
    return length(subtract(a, b));
}

static double screen_distance(
    const BallRender3DSourceMeshCanarySample* a,
    const BallRender3DSourceMeshCanarySample* b) {
    const double x = (double)a->center_x_px - b->center_x_px;
    const double y = (double)a->center_y_px - b->center_y_px;
    return sqrt(x*x + y*y);
}

static double orientation_delta(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    const double a_length = sqrt(a.w*a.w+a.x*a.x+a.y*a.y+a.z*a.z);
    const double b_length = sqrt(b.w*b.w+b.x*b.x+b.y*b.y+b.z*b.z);
    if (a_length <= 1.0e-12 || b_length <= 1.0e-12)
        return 0.0;
    double cosine = fabs((a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z) /
        (a_length*b_length));
    cosine = fmin(1.0, fmax(0.0, cosine));
    return 2.0 * acos(cosine);
}

static uint64_t report_digest(const BallRender3DSourceMeshCanaryReport* report) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_bytes(hash, report->schema, strlen(report->schema) + 1u);
    hash = hash_u64(hash, report->fixture_digest);
    hash = hash_u64(hash, report->binding_digest);
    hash = hash_bytes(hash, report->source_asset_id,
        strlen(report->source_asset_id) + 1u);
    hash = hash_bytes(hash, report->source_sha256,
        strlen(report->source_sha256) + 1u);
    hash = hash_u64(hash, report->body_index);
    hash = hash_u64(hash, (uint64_t)report->body_id);
    hash = hash_u64(hash, report->vertex_count);
    hash = hash_u64(hash, report->triangle_count);
    hash = hash_u64(hash, report->sample_count);
    for (size_t i = 0; i < report->sample_count; ++i) {
        const BallRender3DSourceMeshCanarySample* sample = &report->samples[i];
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
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->mesh_min_x_px);
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->mesh_min_y_px);
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->mesh_max_x_px);
        hash = hash_u64(hash, (uint64_t)(uint32_t)sample->mesh_max_y_px);
        hash = hash_u64(hash, sample->covered_pixel_count);
        hash = hash_u64(hash, sample->pixel_digest);
    }
    hash = hash_double(hash, report->maximum_world_displacement_m);
    hash = hash_double(hash, report->maximum_screen_displacement_px);
    return hash_double(hash, report->maximum_orientation_delta_rad);
}

bool ball_bounce_sim_render3d_source_mesh_canary(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCompoundSceneSourceMeshBinding3D* binding,
    const char* source_mesh_path, const char* output_directory,
    BallRender3DSourceMeshCanaryReport* output) {
    if (!fixture || !binding || !source_mesh_path || !output_directory ||
        !output || !ball_rigid_compound_scene_transform_fixture_3d_validate(
            fixture) ||
        !ball_compound_scene_source_mesh_binding_3d_validate(binding) ||
        binding->fixture_digest != fixture->fixture_digest ||
        binding->body_id != fixture->sources[binding->body_index].body_id ||
        strcmp(binding->source_asset_id,
            fixture->sources[binding->body_index].source_asset_id) ||
        strcmp(binding->source_sha256,
            fixture->sources[binding->body_index].source_sha256))
        return false;
    CoreMeshAssetRuntimeDocument mesh;
    core_mesh_asset_runtime_document_init(&mesh);
    if (!compile_source_mesh(binding, source_mesh_path, &mesh)) {
        core_mesh_asset_runtime_document_free(&mesh);
        return false;
    }
    SourceMeshProjection projection;
    if (!projection_init(fixture, binding, &mesh, &projection)) {
        core_mesh_asset_runtime_document_free(&mesh);
        return false;
    }
    BallRender3DSourceMeshCanaryReport report = {0};
    snprintf(report.schema, sizeof(report.schema), "%s",
        BALL_RENDER3D_SOURCE_MESH_CANARY_SCHEMA);
    report.fixture_digest = fixture->fixture_digest;
    report.binding_digest = binding->binding_digest;
    snprintf(report.source_asset_id, sizeof(report.source_asset_id), "%s",
        binding->source_asset_id);
    snprintf(report.source_sha256, sizeof(report.source_sha256), "%s",
        binding->source_sha256);
    report.body_index = binding->body_index;
    report.body_id = binding->body_id;
    report.vertex_count = mesh.vertex_count;
    report.triangle_count = mesh.triangle_count;
    report.sample_count = BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT;
    for (size_t i = 0; i < report.sample_count; ++i) {
        const size_t frame_index = i * (fixture->frame_count - 1u) /
            (report.sample_count - 1u);
        char path[512];
        const int count = snprintf(path, sizeof(path), "%s/frame_%04llu.bmp",
            output_directory,
            (unsigned long long)fixture->frames[frame_index].tick);
        if (count <= 0 || (size_t)count >= sizeof(path) ||
            !render_sample(fixture, binding, &mesh, &projection, frame_index,
                i, path, &report.samples[i])) {
            core_mesh_asset_runtime_document_free(&mesh);
            return false;
        }
    }
    core_mesh_asset_runtime_document_free(&mesh);
    for (size_t i = 0; i < report.sample_count; ++i)
        for (size_t j = i + 1; j < report.sample_count; ++j) {
            report.maximum_world_displacement_m = fmax(
                report.maximum_world_displacement_m,
                world_distance(report.samples[i].position_m,
                    report.samples[j].position_m));
            report.maximum_screen_displacement_px = fmax(
                report.maximum_screen_displacement_px,
                screen_distance(&report.samples[i], &report.samples[j]));
            report.maximum_orientation_delta_rad = fmax(
                report.maximum_orientation_delta_rad,
                orientation_delta(report.samples[i].orientation,
                    report.samples[j].orientation));
        }
    report.report_digest = report_digest(&report);
    if (!ball_bounce_sim_render3d_source_mesh_canary_report_validate(&report))
        return false;
    *output = report;
    return true;
}

bool ball_bounce_sim_render3d_source_mesh_canary_report_validate(
    const BallRender3DSourceMeshCanaryReport* report) {
    if (!report || strcmp(report->schema,
            BALL_RENDER3D_SOURCE_MESH_CANARY_SCHEMA) ||
        !report->fixture_digest || !report->binding_digest ||
        !report->source_asset_id[0] || strlen(report->source_sha256) != 64u ||
        report->body_index >=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D ||
        !report->body_id || report->vertex_count < 4u ||
        report->triangle_count < 4u || report->sample_count !=
            BALL_RENDER3D_SOURCE_MESH_CANARY_FRAME_COUNT ||
        !isfinite(report->maximum_world_displacement_m) ||
        !isfinite(report->maximum_screen_displacement_px) ||
        !isfinite(report->maximum_orientation_delta_rad) ||
        report->maximum_world_displacement_m <= 0.0 ||
        report->maximum_screen_displacement_px < 20.0 ||
        report->maximum_orientation_delta_rad < 0.1)
        return false;
    for (size_t i = 0; i < report->sample_count; ++i) {
        const BallRender3DSourceMeshCanarySample* sample = &report->samples[i];
        if (!sample->image_path[0] || !sample->pixel_digest ||
            !sample->covered_pixel_count || !isfinite(sample->time_s) ||
            sample->mesh_min_x_px < 30 || sample->mesh_min_y_px < 30 ||
            sample->mesh_max_x_px >=
                BALL_RENDER3D_SOURCE_MESH_CANARY_WIDTH_PX - 30 ||
            sample->mesh_max_y_px >=
                BALL_RENDER3D_SOURCE_MESH_CANARY_HEIGHT_PX - 70 ||
            sample->mesh_max_x_px <= sample->mesh_min_x_px ||
            sample->mesh_max_y_px <= sample->mesh_min_y_px ||
            (i && sample->tick <= report->samples[i - 1].tick))
            return false;
        for (size_t j = 0; j < i; ++j)
            if (sample->pixel_digest == report->samples[j].pixel_digest)
                return false;
    }
    return report->report_digest == report_digest(report);
}

bool ball_bounce_sim_render3d_source_mesh_canary_report_write(
    const BallRender3DSourceMeshCanaryReport* report, const char* path) {
    if (!ball_bounce_sim_render3d_source_mesh_canary_report_validate(report) ||
        !path || !path[0])
        return false;
    FILE* file = fopen(path, "wb");
    if (!file)
        return false;
    bool ok = fprintf(file,
        "%s\nfixture_digest=%016llx\nbinding_digest=%016llx\n"
        "source_asset_id=%s\nsource_sha256=%s\nbody_index=%zu\nbody_id=%d\n"
        "vertex_count=%zu\ntriangle_count=%zu\nsample_count=%zu\n"
        "maximum_world_displacement_m=%.12f\n"
        "maximum_screen_displacement_px=%.6f\n"
        "maximum_orientation_delta_rad=%.12f\nreport_digest=%016llx\n",
        report->schema, (unsigned long long)report->fixture_digest,
        (unsigned long long)report->binding_digest, report->source_asset_id,
        report->source_sha256, report->body_index, report->body_id,
        report->vertex_count, report->triangle_count, report->sample_count,
        report->maximum_world_displacement_m,
        report->maximum_screen_displacement_px,
        report->maximum_orientation_delta_rad,
        (unsigned long long)report->report_digest) > 0;
    for (size_t i = 0; ok && i < report->sample_count; ++i) {
        const BallRender3DSourceMeshCanarySample* sample = &report->samples[i];
        ok = fprintf(file,
            "sample=%zu tick=%llu time_s=%.6f "
            "position_m=(%.12f,%.12f,%.12f) "
            "orientation=(%.12f,%.12f,%.12f,%.12f) center_px=(%d,%d) "
            "mesh_bounds_px=(%d,%d)-(%d,%d) covered_pixels=%zu "
            "pixel_digest=%016llx image=%s\n",
            i, (unsigned long long)sample->tick, sample->time_s,
            sample->position_m.x, sample->position_m.y, sample->position_m.z,
            sample->orientation.w, sample->orientation.x,
            sample->orientation.y, sample->orientation.z,
            sample->center_x_px, sample->center_y_px,
            sample->mesh_min_x_px, sample->mesh_min_y_px,
            sample->mesh_max_x_px, sample->mesh_max_y_px,
            sample->covered_pixel_count,
            (unsigned long long)sample->pixel_digest, sample->image_path) > 0;
    }
    return fclose(file) == 0 && ok;
}
