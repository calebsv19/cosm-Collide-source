#ifndef VK_RENDERER_DEPTH_INTERNAL_H
#define VK_RENDERER_DEPTH_INTERNAL_H
#include "vk_renderer.h"
VkResult vk_renderer_depth_create_render_pass(VkRenderer *r);
VkResult vk_renderer_depth_create_framebuffers(VkRenderer *r);
void vk_renderer_depth_destroy_images(VkRenderer *r);
#endif
