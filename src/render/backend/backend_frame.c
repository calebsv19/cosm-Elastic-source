#include "connected_mechanics_sim/render/backend.h"

#include <SDL2/SDL_vulkan.h>

#include <stdio.h>

static bool record_vk_failure(
    ConnectedMechanicsBackendState *backend,
    ConnectedMechanicsBackendFailure failure,
    VkResult result,
    const char *stage) {
    backend->diagnostics.failure = failure;
    backend->diagnostics.last_vk_result = result;
    (void)snprintf(backend->diagnostics.stage, sizeof(backend->diagnostics.stage), "%s", stage);
    (void)snprintf(
        backend->diagnostics.message,
        sizeof(backend->diagnostics.message),
        "Vulkan result %d",
        (int)result);
    return false;
}

bool connected_mechanics_sim_backend_recreate(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsBackendState *backend;
    VkResult result;
    if (context == NULL || !context->backend.renderer_initialized) {
        return false;
    }
    backend = &context->backend;
    result = vk_renderer_recreate_swapchain(&backend->renderer, backend->window);
    if (result != VK_SUCCESS) {
        return record_vk_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_SWAPCHAIN_RECREATE_FAILED,
            result,
            "swapchain_recreate");
    }
    backend->diagnostics.swapchain_recreates += 1u;
    backend->diagnostics.last_vk_result = VK_SUCCESS;
    return true;
}

bool connected_mechanics_sim_backend_present_clear(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsBackendState *backend;
    VkCommandBuffer command = VK_NULL_HANDLE;
    VkFramebuffer framebuffer = VK_NULL_HANDLE;
    VkExtent2D extent = {0u, 0u};
    VkResult result;
    int width = 0;
    int height = 0;

    if (context == NULL || !context->backend.renderer_initialized) {
        return false;
    }
    backend = &context->backend;
    SDL_GetWindowSize(backend->window, &width, &height);
    vk_renderer_set_logical_size(&backend->renderer, (float)width, (float)height);
    result = vk_renderer_begin_frame(
        &backend->renderer,
        &command,
        &framebuffer,
        &extent);
    if (connected_mechanics_sim_backend_result_requires_recreate(result)) {
        return connected_mechanics_sim_backend_recreate(context);
    }
    if (result != VK_SUCCESS) {
        return record_vk_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_FRAME_BEGIN_FAILED,
            result,
            "frame_begin");
    }
    vk_renderer_set_draw_color(&backend->renderer, 0.055f, 0.065f, 0.085f, 1.0f);
    {
        SDL_Rect background = {0, 0, width, height};
        vk_renderer_fill_rect(&backend->renderer, &background);
    }
    result = vk_renderer_end_frame(&backend->renderer, command);
    if (connected_mechanics_sim_backend_result_requires_recreate(result)) {
        return connected_mechanics_sim_backend_recreate(context);
    }
    if (result != VK_SUCCESS) {
        return record_vk_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_FRAME_END_FAILED,
            result,
            "frame_end");
    }
    /*
     * The adopted vk_renderer snapshot can reuse a frame semaphore before
     * every presented swapchain image has released it. Keep this foundation
     * host conservative and validation-clean until the shared synchronization
     * contract is upgraded at its source.
     */
    vk_renderer_wait_idle(&backend->renderer);
    backend->diagnostics.presented_frames += 1u;
    backend->diagnostics.last_vk_result = VK_SUCCESS;
    return true;
}
