#include "render/ball_bounce_sim_renderer_backend.h"

#include "render/ball_bounce_sim_renderer_canvas.h"
#include "render/ball_ui_painter.h"
#if BALL_BOUNCE_SIM_USE_VULKAN
#include "kit_render_external_text.h"
#endif

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
#include <SDL2/SDL_vulkan.h>
#include <unistd.h>

#include "vk_renderer.h"
#include "vk_runtime.h"
#endif

struct BallBounceSimRendererBackend {
    SDL_Window *window;
    SDL_Renderer *sdl_renderer;
    BallBounceSimRendererCanvas *canvas;
    BallUiPainter *ui;
    BallBounceSimRendererBackendKind kind;
    int drawable_width;
    int drawable_height;
    unsigned long present_count;
    unsigned long canvas_upload_count;
    unsigned long resize_count;
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    VkRenderer vk_renderer;
    VkRendererTexture canvas_texture;
    int vk_initialized;
    int canvas_texture_initialized;
#endif
};

typedef enum BallBounceSimRendererRequest {
    BALL_BOUNCE_SIM_RENDERER_REQUEST_SDL = 0,
    BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN = 1,
    BALL_BOUNCE_SIM_RENDERER_REQUEST_INVALID = 2
} BallBounceSimRendererRequest;

static int ball_bounce_sim_renderer_env_enabled(const char *name) {
    const char *value = getenv(name);
    return value && (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
                     strcmp(value, "yes") == 0);
}

static BallBounceSimRendererRequest ball_bounce_sim_renderer_request(
    BallBounceSimRendererBackendPreference preference) {
    const char *value = getenv("BALL_BOUNCE_SIM_RENDER_BACKEND");
    if (ball_bounce_sim_renderer_env_enabled("BALL_BOUNCE_SIM_REQUIRE_VULKAN"))
        return BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN;
    if (!value || !value[0] || strcmp(value, "auto") == 0)
        return preference == BALL_BOUNCE_SIM_RENDERER_PREFER_VULKAN
                   ? BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN
                   : BALL_BOUNCE_SIM_RENDERER_REQUEST_SDL;
    if (strcmp(value, "sdl") == 0)
        return BALL_BOUNCE_SIM_RENDERER_REQUEST_SDL;
    if (strcmp(value, "vulkan") == 0)
        return BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN;
    return BALL_BOUNCE_SIM_RENDERER_REQUEST_INVALID;
}

static int ball_bounce_sim_renderer_init_sdl(
    BallBounceSimRendererBackend *backend) {
    backend->sdl_renderer = SDL_CreateRenderer(
        backend->window, -1,
        SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!backend->sdl_renderer)
        backend->sdl_renderer = SDL_CreateRenderer(
            backend->window, -1, SDL_RENDERER_SOFTWARE);
    if (!backend->sdl_renderer) return 0;
    backend->kind = BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL;
    if (SDL_GetRendererOutputSize(backend->sdl_renderer,
                                  &backend->drawable_width,
                                  &backend->drawable_height) != 0)
        return 0;
    printf("BALL_BOUNCE_SIM_RENDERER_BACKEND schema=1 backend=sdl status=ready\n");
    return 1;
}

#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
static int ball_bounce_sim_renderer_drawable_size(
    SDL_Window *window,
    int *out_width,
    int *out_height) {
    int width = 0;
    int height = 0;
    if (!window || !out_width || !out_height) return 0;
    SDL_Vulkan_GetDrawableSize(window, &width, &height);
    if (width < 1 || height < 1) return 0;
    *out_width = width;
    *out_height = height;
    return 1;
}

static const char *ball_bounce_sim_renderer_shader_root(void) {
    static char resource_root[4096];
    const char *override = getenv("BALL_BOUNCE_SIM_VULKAN_SHADER_ROOT");
    const char *generic = getenv("VK_RENDERER_SHADER_ROOT");
    const char *resources = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    char probe[4096];
    const char *candidates[4];
    size_t count = 0u;
    size_t index;
    if (override && override[0]) candidates[count++] = override;
    if (generic && generic[0]) candidates[count++] = generic;
    if (resources && resources[0] &&
        snprintf(resource_root, sizeof(resource_root), "%s/vk_renderer", resources) > 0)
        candidates[count++] = resource_root;
#ifdef BALL_BOUNCE_SIM_VK_RENDERER_ROOT
    candidates[count++] = BALL_BOUNCE_SIM_VK_RENDERER_ROOT;
#endif
    for (index = 0u; index < count; ++index) {
        if (snprintf(probe, sizeof(probe), "%s/shaders/textured.vert.spv",
                     candidates[index]) > 0 &&
            access(probe, R_OK) == 0)
            return candidates[index];
    }
    return NULL;
}

static int ball_bounce_sim_renderer_init_vulkan(
    BallBounceSimRendererBackend *backend) {
    VkRendererConfig config;
    const char *shader_root = ball_bounce_sim_renderer_shader_root();
    int width;
    int height;
    VkResult result;
    if (!shader_root ||
        setenv("VK_RENDERER_SHADER_ROOT", shader_root, 1) != 0 ||
        !ball_bounce_sim_renderer_drawable_size(
            backend->window, &width, &height))
        return 0;
    vk_renderer_config_set_defaults(&config);
    config.enable_depth_geometry = VK_TRUE;
    config.enable_validation = ball_bounce_sim_renderer_env_enabled(
                                   "BALL_BOUNCE_SIM_REQUIRE_VK_VALIDATION")
                                   ? VK_TRUE
                                   : VK_FALSE;
    result = vk_renderer_init(&backend->vk_renderer, backend->window, &config);
    if (result != VK_SUCCESS) return 0;
    backend->vk_initialized = 1;
    backend->canvas = ball_bounce_sim_renderer_canvas_create(width, height);
    if (!backend->canvas) {
        vk_renderer_shutdown(&backend->vk_renderer);
        backend->vk_initialized = 0;
        return 0;
    }
    backend->ui = ball_ui_painter_create(ball_bounce_sim_renderer_canvas_renderer(backend->canvas));
    if (!backend->ui) {
        ball_bounce_sim_renderer_canvas_destroy(backend->canvas);backend->canvas=NULL;
        vk_renderer_shutdown(&backend->vk_renderer);backend->vk_initialized=0;return 0;
    }
    backend->kind = BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN;
    backend->drawable_width = width;
    backend->drawable_height = height;
    printf("BALL_BOUNCE_SIM_RENDERER_BACKEND schema=1 backend=vulkan status=ready "
           "drawable=%dx%d shader_root=%s\n",
           width, height, shader_root);
    return 1;
}

static int ball_bounce_sim_renderer_upload_canvas(
    BallBounceSimRendererBackend *backend) {
    SDL_Surface *surface = ball_bounce_sim_renderer_canvas_surface(backend->canvas);
    VkResult result;
    int locked = 0;
    if (!surface) return 0;
    if (SDL_MUSTLOCK(surface)) {
        if (SDL_LockSurface(surface) != 0) return 0;
        locked = 1;
    }
    if (!backend->canvas_texture_initialized) {
        result = vk_renderer_upload_sdl_surface_with_filter(
            &backend->vk_renderer, surface, &backend->canvas_texture,
            VK_FILTER_NEAREST);
        if (result == VK_SUCCESS) backend->canvas_texture_initialized = 1;
    } else {
        result = vk_renderer_texture_update_rgba_subrect(
            &backend->vk_renderer, &backend->canvas_texture, surface->pixels,
            (size_t)surface->pitch, 0u, 0u, (uint32_t)surface->w,
            (uint32_t)surface->h);
    }
    if (locked) SDL_UnlockSurface(surface);
    if (result == VK_SUCCESS) backend->canvas_upload_count++;
    return result == VK_SUCCESS;
}
#endif

uint32_t ball_bounce_sim_renderer_backend_window_flags(void) {
    return ball_bounce_sim_renderer_backend_window_flags_for_preference(
        BALL_BOUNCE_SIM_RENDERER_PREFER_SDL);
}

uint32_t ball_bounce_sim_renderer_backend_window_flags_for_preference(
    BallBounceSimRendererBackendPreference preference) {
    uint32_t flags = SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    if (ball_bounce_sim_renderer_request(preference) ==
        BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN)
        flags |= SDL_WINDOW_VULKAN;
#else
    (void)preference;
#endif
    return flags;
}

BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create(
    SDL_Window *window) {
    return ball_bounce_sim_renderer_backend_create_with_preference(
        window, BALL_BOUNCE_SIM_RENDERER_PREFER_SDL);
}

BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create_with_preference(
    SDL_Window *window,
    BallBounceSimRendererBackendPreference preference) {
    BallBounceSimRendererBackend *backend;
    const BallBounceSimRendererRequest request =
        ball_bounce_sim_renderer_request(preference);
    if (!window || request == BALL_BOUNCE_SIM_RENDERER_REQUEST_INVALID) {
        fprintf(stderr,
                "BALL_BOUNCE_SIM_RENDERER_BACKEND schema=1 status=fail "
                "reason=invalid_backend_policy\n");
        return NULL;
    }
    backend = calloc(1u, sizeof(*backend));
    if (!backend) return NULL;
    backend->window = window;
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    if (request == BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN &&
        ball_bounce_sim_renderer_init_vulkan(backend))
        return backend;
#endif
    if (request == BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN &&
        ball_bounce_sim_renderer_env_enabled("BALL_BOUNCE_SIM_REQUIRE_VULKAN")) {
        free(backend);
        return NULL;
    }
    if (!ball_bounce_sim_renderer_init_sdl(backend)) {
        if (backend->sdl_renderer) SDL_DestroyRenderer(backend->sdl_renderer);
        free(backend);
        return NULL;
    }
    if (request == BALL_BOUNCE_SIM_RENDERER_REQUEST_VULKAN)
        fprintf(stderr,
                "BALL_BOUNCE_SIM_RENDERER_BACKEND schema=1 backend=vulkan "
                "status=fallback backend_next=sdl\n");
    return backend;
}

BallBounceSimRendererBackend *ball_bounce_sim_renderer_backend_create_sdl_fallback(
    SDL_Window *window) {
    BallBounceSimRendererBackend *backend;
    if (!window) return NULL;
    backend = calloc(1u, sizeof(*backend));
    if (!backend) return NULL;
    backend->window = window;
    if (!ball_bounce_sim_renderer_init_sdl(backend)) {
        if (backend->sdl_renderer) SDL_DestroyRenderer(backend->sdl_renderer);
        free(backend);
        return NULL;
    }
    return backend;
}

void ball_bounce_sim_renderer_backend_destroy(
    BallBounceSimRendererBackend *backend) {
    if (!backend) return;
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    if (backend->vk_initialized) {
        vk_renderer_wait_idle(&backend->vk_renderer);
        kit_render_external_text_reset_renderer((SDL_Renderer *)&backend->vk_renderer);
        if (backend->canvas_texture_initialized)
            vk_renderer_texture_destroy(
                &backend->vk_renderer, &backend->canvas_texture);
    }
#endif
    ball_ui_painter_destroy(backend->ui);
    ball_bounce_sim_renderer_canvas_destroy(backend->canvas);
    if (backend->sdl_renderer) SDL_DestroyRenderer(backend->sdl_renderer);
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    if (backend->vk_initialized) vk_renderer_shutdown(&backend->vk_renderer);
#endif
    printf("BALL_BOUNCE_SIM_RENDERER_SHUTDOWN schema=1 backend=%s "
           "presents=%lu resizes=%lu status=pass\n",
           backend->kind == BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN
               ? "vulkan"
               : "sdl",
           backend->present_count, backend->resize_count);
    free(backend);
}

BallBounceSimRendererBackendKind ball_bounce_sim_renderer_backend_kind(
    const BallBounceSimRendererBackend *backend) {
    return backend ? backend->kind : BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL;
}

SDL_Renderer *ball_bounce_sim_renderer_backend_canvas(
    BallBounceSimRendererBackend *backend) {
    if (!backend) return NULL;
    if (backend->kind == BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL)
        return backend->sdl_renderer;
    return ball_bounce_sim_renderer_canvas_renderer(backend->canvas);
}

int ball_bounce_sim_renderer_backend_canvas_resize_needed(
    const BallBounceSimRendererBackend *backend) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    int width;
    int height;
    if (!backend || backend->kind != BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN)
        return 0;
    if (!ball_bounce_sim_renderer_drawable_size(
            backend->window, &width, &height))
        return 0;
    return width != backend->drawable_width || height != backend->drawable_height;
#else
    (void)backend;
    return 0;
#endif
}

int ball_bounce_sim_renderer_backend_resize_canvas(
    BallBounceSimRendererBackend *backend) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    int width;
    int height;
    if (!backend) return 0;
    if (backend->kind != BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN) return 1;
    if (!ball_bounce_sim_renderer_drawable_size(
            backend->window, &width, &height))
        return 0;
    if (width == backend->drawable_width && height == backend->drawable_height)
        return 1;
    vk_renderer_wait_idle(&backend->vk_renderer);
    if (backend->canvas_texture_initialized) {
        vk_renderer_texture_destroy(
            &backend->vk_renderer, &backend->canvas_texture);
        memset(&backend->canvas_texture, 0, sizeof(backend->canvas_texture));
        backend->canvas_texture_initialized = 0;
    }
    if (vk_renderer_recreate_swapchain(&backend->vk_renderer,
                                       backend->window) != VK_SUCCESS ||
        !ball_bounce_sim_renderer_canvas_resize(
            backend->canvas, width, height))
        return 0;
    ball_ui_painter_destroy(backend->ui);
    backend->ui = ball_ui_painter_create(ball_bounce_sim_renderer_canvas_renderer(backend->canvas));
    if (!backend->ui) return 0;
    backend->drawable_width = width;
    backend->drawable_height = height;
    backend->resize_count += 1u;
    printf("BALL_BOUNCE_SIM_RENDERER_RESIZE schema=1 status=pass "
           "drawable=%dx%d count=%lu\n",
           width, height, backend->resize_count);
    return 1;
#else
    return backend != NULL;
#endif
}

int ball_bounce_sim_renderer_backend_present(
    BallBounceSimRendererBackend *backend) {
    if (!backend) return 0;
    if (backend->kind == BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL) {
        SDL_RenderPresent(backend->sdl_renderer);
        backend->present_count += 1u;
        return 1;
    }
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    {
        VkCommandBuffer command_buffer = VK_NULL_HANDLE;
        VkFramebuffer framebuffer = VK_NULL_HANDLE;
        VkExtent2D extent = {0u, 0u};
        SDL_Rect destination;
        VkResult result;
        if (ball_bounce_sim_renderer_backend_canvas_resize_needed(backend) &&
            !ball_bounce_sim_renderer_backend_resize_canvas(backend))
            return 0;
        int ui_only=ball_ui_painter_covers_frame(backend->ui);
        if (!ui_only && !ball_bounce_sim_renderer_upload_canvas(backend)) return 0;
        result = vk_renderer_begin_frame(&backend->vk_renderer, &command_buffer,
                                         &framebuffer, &extent);
        if (result != VK_SUCCESS || !command_buffer || !framebuffer ||
            !extent.width || !extent.height)
            return 0;
        destination = (SDL_Rect){0, 0, (int)extent.width, (int)extent.height};
        vk_renderer_set_logical_size(
            &backend->vk_renderer, (float)extent.width, (float)extent.height);
        vk_renderer_set_draw_color(
            &backend->vk_renderer, 1.0f, 1.0f, 1.0f, 1.0f);
        if(!ui_only) vk_renderer_draw_texture(
            &backend->vk_renderer, &backend->canvas_texture, NULL, &destination);
        int ui_ok = ball_ui_painter_replay(backend->ui, &backend->vk_renderer);
        result = vk_renderer_end_frame(&backend->vk_renderer, command_buffer);
        if (!ui_ok) return 0;
        if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR) {
            if (vk_renderer_recover_surface(
                    &backend->vk_renderer, backend->window, result) != VK_SUCCESS)
                return 0;
            backend->resize_count += 1u;
        } else if (result != VK_SUCCESS) {
            return 0;
        }
        backend->present_count += 1u;
        return 1;
    }
#else
    return 0;
#endif
}

int ball_bounce_sim_renderer_backend_request_capture(
    BallBounceSimRendererBackend *backend,
    const char *output_path) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    if (!backend || backend->kind != BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN ||
        !output_path || !output_path[0])
        return 0;
    return vk_renderer_request_capture(
               &backend->vk_renderer, output_path) == VK_SUCCESS;
#else
    (void)backend;
    (void)output_path;
    return 0;
#endif
}

int ball_bounce_sim_renderer_backend_drawable_metrics(
    const BallBounceSimRendererBackend *backend,
    int *out_logical_width,
    int *out_logical_height,
    int *out_drawable_width,
    int *out_drawable_height,
    double *out_scale) {
    int logical_width;
    int logical_height;
    int drawable_width;
    int drawable_height;
    double scale_x;
    double scale_y;
    if (!backend || !out_logical_width || !out_logical_height ||
        !out_drawable_width || !out_drawable_height || !out_scale)
        return 0;
    SDL_GetWindowSize(backend->window, &logical_width, &logical_height);
    if (backend->kind == BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
        if (!ball_bounce_sim_renderer_drawable_size(
                backend->window, &drawable_width, &drawable_height))
            return 0;
#else
        return 0;
#endif
    } else if (SDL_GetRendererOutputSize(
                   backend->sdl_renderer, &drawable_width, &drawable_height) != 0) {
        return 0;
    }
    if (logical_width < 1 || logical_height < 1) return 0;
    scale_x = (double)drawable_width / (double)logical_width;
    scale_y = (double)drawable_height / (double)logical_height;
    if (!isfinite(scale_x) || !isfinite(scale_y) ||
        fabs(scale_x - scale_y) > 0.02)
        return 0;
    *out_logical_width = logical_width;
    *out_logical_height = logical_height;
    *out_drawable_width = drawable_width;
    *out_drawable_height = drawable_height;
    *out_scale = scale_x;
    return 1;
}

int ball_bounce_sim_renderer_backend_verify_runtime(
    const BallBounceSimRendererBackend *backend,
    const char *stage,
    int require_validation) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN) && BALL_BOUNCE_SIM_USE_VULKAN
    const VkRendererDevice *device;
    const VkRuntimeCapabilityReport *report;
    if (!backend || backend->kind != BALL_BOUNCE_SIM_RENDERER_BACKEND_VULKAN ||
        !backend->vk_initialized || !backend->vk_renderer.context.device)
        return 0;
    device = backend->vk_renderer.context.device;
    report = vk_runtime_get_capability_report(&device->runtime);
    if (!report || report->status != VK_RUNTIME_STATUS_OK ||
        !report->device_count || report->selected_device_index >= report->device_count ||
        device->instance != device->runtime.instance ||
        device->device != device->runtime.device ||
        device->graphics_queue != device->runtime.graphics_queue ||
        device->present_queue != device->runtime.present_queue ||
        (require_validation &&
         (!report->validation_requested || !report->validation_available ||
          !report->validation_enabled || report->validation_load_failed)) ||
        report->validation_warning_count || report->validation_error_count)
        return 0;
    printf("BALL_BOUNCE_SIM_VULKAN_RUNTIME schema=1 stage=%s status=pass "
           "runtime=%s device=%s validation_requested=%u validation_enabled=%u "
           "warnings=%u errors=%u handles=shared\n",
           stage ? stage : "unknown", vk_runtime_version_string(),
           report->devices[report->selected_device_index].device_name,
           report->validation_requested ? 1u : 0u,
           report->validation_enabled ? 1u : 0u,
           (unsigned int)report->validation_warning_count,
           (unsigned int)report->validation_error_count);
    return 1;
#else
    (void)backend;
    (void)stage;
    (void)require_validation;
    return 0;
#endif
}

unsigned long ball_bounce_sim_renderer_backend_canvas_upload_count(
    const BallBounceSimRendererBackend *backend) {
    return backend ? backend->canvas_upload_count : 0;
}
