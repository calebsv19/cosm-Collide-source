#include "vk_renderer_depth_internal.h"
#include "vk_renderer_draw_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

VkResult vk_renderer_depth_create_render_pass(VkRenderer *r) {
    if (!r || !r->context.device || r->config.msaa_samples != VK_SAMPLE_COUNT_1_BIT)
        return VK_ERROR_FEATURE_NOT_PRESENT;
    const VkFormat candidates[] = {VK_FORMAT_D32_SFLOAT, VK_FORMAT_D16_UNORM};
    r->depth_format = VK_FORMAT_UNDEFINED;
    for (size_t i = 0; i < sizeof(candidates)/sizeof(candidates[0]); ++i) {
        VkFormatProperties p;
        vkGetPhysicalDeviceFormatProperties(r->context.device->physical_device, candidates[i], &p);
        if (p.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) {
            r->depth_format = candidates[i];
            break;
        }
    }
    if (r->depth_format == VK_FORMAT_UNDEFINED) return VK_ERROR_FORMAT_NOT_SUPPORTED;
    VkAttachmentDescription attachments[2] = {
        {.format=r->context.swapchain.image_format, .samples=VK_SAMPLE_COUNT_1_BIT,
         .loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp=VK_ATTACHMENT_STORE_OP_STORE,
         .stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE, .stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE,
         .initialLayout=VK_IMAGE_LAYOUT_UNDEFINED, .finalLayout=VK_IMAGE_LAYOUT_PRESENT_SRC_KHR},
        {.format=r->depth_format, .samples=VK_SAMPLE_COUNT_1_BIT,
         .loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp=VK_ATTACHMENT_STORE_OP_DONT_CARE,
         .stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE, .stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE,
         .initialLayout=VK_IMAGE_LAYOUT_UNDEFINED, .finalLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL}
    };
    VkAttachmentReference color={0,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference depth={1,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass={.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS,
        .colorAttachmentCount=1,.pColorAttachments=&color,.pDepthStencilAttachment=&depth};
    VkSubpassDependency dependency={.srcSubpass=VK_SUBPASS_EXTERNAL,.dstSubpass=0,
        .srcStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
        .dstStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
        .srcAccessMask=VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
        .dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT};
    VkRenderPassCreateInfo info={.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount=2,.pAttachments=attachments,.subpassCount=1,.pSubpasses=&subpass,
        .dependencyCount=1,.pDependencies=&dependency};
    return vkCreateRenderPass(r->context.device->device,&info,NULL,&r->render_pass);
}
void vk_renderer_depth_destroy_images(VkRenderer *r) {
    for (uint32_t i=0;i<r->depth_image_count;++i)
        vk_renderer_memory_destroy_image(&r->context,&r->depth_images[i]);
    free(r->depth_images);
    r->depth_images=NULL;
    r->depth_image_count=0;
}
VkResult vk_renderer_depth_create_framebuffers(VkRenderer *r) {
    uint32_t n=r->context.swapchain.image_count;
    r->swapchain_framebuffers=calloc(n,sizeof(*r->swapchain_framebuffers));
    r->depth_images=calloc(n,sizeof(*r->depth_images));
    if (!r->swapchain_framebuffers||!r->depth_images) return VK_ERROR_OUT_OF_HOST_MEMORY;
    /* Counts include partial initialization so shutdown also cleans failed init. */
    r->depth_image_count=r->swapchain_framebuffer_count=n;
    VkExtent2D size=r->context.swapchain.extent;
    for (uint32_t i=0;i<n;++i) {
        VkResult result=vk_renderer_memory_create_image(&r->context,(VkExtent3D){size.width,size.height,1},
            r->depth_format,VK_IMAGE_TILING_OPTIMAL,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,&r->depth_images[i]);
        if (result!=VK_SUCCESS) return result;
        VkImageView views[]={r->context.swapchain.image_views[i],r->depth_images[i].view};
        VkFramebufferCreateInfo info={.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass=r->render_pass,.attachmentCount=2,.pAttachments=views,
            .width=size.width,.height=size.height,.layers=1};
        result=vkCreateFramebuffer(r->context.device->device,&info,NULL,&r->swapchain_framebuffers[i]);
        if (result!=VK_SUCCESS) return result;
    }
    return VK_SUCCESS;
}
void vk_renderer_clear_depth(VkRenderer *r) {
    if (!r||!r->config.enable_depth_geometry||r->current_frame_index>=r->frame_count) return;
    VkClearAttachment clear={.aspectMask=VK_IMAGE_ASPECT_DEPTH_BIT,.clearValue.depthStencil={1,0}};
    VkClearRect rect={.rect={{0,0},r->context.swapchain.extent},.baseArrayLayer=0,.layerCount=1};
    vkCmdClearAttachments(r->frames[r->current_frame_index].command_buffer,1,&clear,1,&rect);
}
VkResult vk_renderer_draw_depth_triangles(VkRenderer *r,const float (*vertices)[7],uint32_t count) {
    if (!r||!r->config.enable_depth_geometry||r->current_frame_index>=r->frame_count||
        !vertices||!count||count%3||!r->pipelines[VK_RENDERER_PIPELINE_DEPTH].pipeline)
        return VK_ERROR_INITIALIZATION_FAILED;
    for (uint32_t i=0;i<count;++i) {
        for (unsigned j=0;j<7;++j) if (!isfinite(vertices[i][j])) return VK_ERROR_INITIALIZATION_FAILED;
        if (vertices[i][2]<0||vertices[i][2]>1) return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkRendererFrameState *frame=&r->frames[r->current_frame_index];
    VkAllocatedBuffer buffer={0};
    VkDeviceSize bytes=(VkDeviceSize)count*sizeof(*vertices);
    VkResult result=vk_renderer_memory_create_buffer(&r->context,bytes,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,&buffer);
    if (result!=VK_SUCCESS) return result;
    memcpy(buffer.mapped,vertices,(size_t)bytes);
    VkBuffer handle=buffer.buffer;
    /* Register ownership before recording: OOM cannot free an in-flight buffer. */
    result=vk_renderer_retire_frame_buffer(frame,&buffer);
    if (result!=VK_SUCCESS) {vk_renderer_memory_destroy_buffer(&r->context,&buffer);return result;}
    VkCommandBuffer cmd=frame->command_buffer;
    VkDeviceSize offset=0;
    VkRendererPipeline *pipeline=&r->pipelines[VK_RENDERER_PIPELINE_DEPTH];
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline->pipeline);
    vkCmdBindVertexBuffers(cmd,0,1,&handle,&offset);
    vkCmdPushConstants(cmd,pipeline->layout,VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,
        0,sizeof(float)*2,r->draw_state.logical_size);
    vkCmdDraw(cmd,count,1,0,0);
    ++r->draw_state.draw_call_count;
    return VK_SUCCESS;
}
