#include "connected_mechanics_sim/render/backend_rollout.h"

#include "connected_mechanics_sim/render/backend.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include "vk_runtime.h"

#include <SDL2/SDL_vulkan.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *capture_path(const char *name, const char *fallback) {
    const char *value = getenv(name);
    return value != NULL && value[0] != '\0' ? value : fallback;
}

static bool verify_runtime(
    const ConnectedMechanicsBackendState *backend,
    const char *stage) {
    const VkRendererDevice *device;
    const VkRuntimeCapabilityReport *report;
    const char *runtime_version;

    if (backend == NULL || !backend->renderer_initialized ||
        backend->renderer.context.device == NULL) {
        (void)fprintf(stderr, "CMS Vulkan rollout: runtime device unavailable\n");
        return false;
    }
    device = backend->renderer.context.device;
    if (device->instance != device->runtime.instance ||
        device->device != device->runtime.device ||
        device->graphics_queue != device->runtime.graphics_queue ||
        device->present_queue != device->runtime.present_queue) {
        (void)fprintf(stderr, "CMS Vulkan rollout: compatibility mirrors diverged\n");
        return false;
    }

    runtime_version = vk_runtime_version_string();
    report = vk_runtime_get_capability_report(&device->runtime);
    if (runtime_version == NULL || runtime_version[0] == '\0' || report == NULL ||
        report->status != VK_RUNTIME_STATUS_OK || report->device_count == 0u ||
        report->selected_device_index >= report->device_count ||
        !report->validation_requested || !report->validation_available ||
        !report->validation_enabled || report->validation_load_failed ||
        report->validation_warning_count != 0u ||
        report->validation_error_count != 0u) {
        (void)fprintf(stderr, "CMS Vulkan rollout: runtime report incomplete\n");
        return false;
    }

    (void)printf(
        "CMS_VULKAN_RUNTIME schema=1 stage=%s runtime=%s device=%s "
        "validation_requested=1 validation_enabled=1 warnings=%u errors=%u\n",
        stage,
        runtime_version,
        report->devices[report->selected_device_index].device_name,
        (unsigned int)report->validation_warning_count,
        (unsigned int)report->validation_error_count);
    return true;
}

static bool update_device_scale(ConnectedMechanicsAppContext *context) {
    int logical_width = 0;
    int logical_height = 0;
    int drawable_width = 0;
    int drawable_height = 0;
    double scale_x;
    double scale_y;
    double scale;

    SDL_GetWindowSize(context->backend.window, &logical_width, &logical_height);
    SDL_Vulkan_GetDrawableSize(
        context->backend.window, &drawable_width, &drawable_height);
    if (logical_width <= 0 || logical_height <= 0 || drawable_width <= 0 ||
        drawable_height <= 0) {
        return false;
    }
    scale_x = (double)drawable_width / (double)logical_width;
    scale_y = (double)drawable_height / (double)logical_height;
    scale = scale_x > scale_y ? scale_x : scale_y;
    if (!isfinite(scale) || scale < 1.0 || scale > 4.0 ||
        fabs(scale_x - scale_y) > 0.01) {
        return false;
    }
    return connected_mechanics_sim_viewport_set_device_scale(context, scale);
}

static bool render_frame(
    ConnectedMechanicsAppContext *context,
    const char *requested_capture) {
    if (requested_capture != NULL &&
        vk_renderer_request_capture(
            &context->backend.renderer, requested_capture) != VK_SUCCESS) {
        return false;
    }
    return connected_mechanics_sim_render_update(
               context, context->viewport_width, context->viewport_height) &&
           connected_mechanics_sim_render_derive(context) &&
           connected_mechanics_sim_render_submit(
               context, CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN);
}

bool connected_mechanics_sim_vulkan_rollout_run(
    ConnectedMechanicsAppContext *context) {
    const char *initial_capture = capture_path(
        "CONNECTED_MECHANICS_VULKAN_ROLLOUT_INITIAL_CAPTURE",
        "vulkan-rollout-initial.bmp");
    const char *resized_capture = capture_path(
        "CONNECTED_MECHANICS_VULKAN_ROLLOUT_RESIZED_CAPTURE",
        "vulkan-rollout-resized.bmp");
    VkExtent2D initial_extent;
    VkExtent2D resized_extent;
    double initial_scale;
    double resized_scale;
    unsigned int warm_index;

    if (context == NULL || !verify_runtime(&context->backend, "startup") ||
        !update_device_scale(context)) {
        return false;
    }
    const char *title = SDL_GetWindowTitle(context->backend.window);
    if (title == NULL || strcmp(title, "Elastic") != 0) {
        return false;
    }
    (void)printf("CMS_VULKAN_WINDOW schema=1 title=%s\n", title);
    initial_scale = context->viewport.device_scale;
    initial_extent = context->backend.renderer.context.swapchain.extent;
    for (warm_index = 0u; warm_index < 2u; ++warm_index) {
        if (!render_frame(context, NULL)) {
            return false;
        }
    }
    if (!render_frame(context, initial_capture)) {
        return false;
    }

    context->viewport_width = 1440u;
    context->viewport_height = 900u;
    SDL_SetWindowSize(
        context->backend.window,
        (int)context->viewport_width,
        (int)context->viewport_height);
    SDL_Delay(100u);
    SDL_PumpEvents();
    if (!update_device_scale(context) ||
        !connected_mechanics_sim_backend_recreate(context)) {
        return false;
    }
    resized_scale = context->viewport.device_scale;
    resized_extent = context->backend.renderer.context.swapchain.extent;
    if (resized_extent.width == 0u || resized_extent.height == 0u ||
        (resized_extent.width == initial_extent.width &&
         resized_extent.height == initial_extent.height) ||
        !render_frame(context, resized_capture) ||
        !verify_runtime(&context->backend, "resized")) {
        return false;
    }

    connected_mechanics_sim_render_pipeline_detach_vulkan(context);
    connected_mechanics_sim_backend_shutdown(context);
    if (!connected_mechanics_sim_backend_initialize(
            context,
            context->viewport_width,
            context->viewport_height,
            true,
            true) ||
        !connected_mechanics_sim_render_pipeline_attach_vulkan(context) ||
        !update_device_scale(context) || !render_frame(context, NULL) ||
        !verify_runtime(&context->backend, "restart")) {
        return false;
    }

    (void)printf(
        "CMS_VULKAN_ROLLOUT schema=1 status=pass initial=%ux%u resized=%ux%u "
        "initial_scale=%.3f resized_scale=%.3f recreates=%llu inits=%llu "
        "shutdowns=%llu initial_capture=%s resized_capture=%s wait_idle=retained\n",
        initial_extent.width,
        initial_extent.height,
        resized_extent.width,
        resized_extent.height,
        initial_scale,
        resized_scale,
        (unsigned long long)context->backend.diagnostics.swapchain_recreates,
        (unsigned long long)context->backend.diagnostics.init_count,
        (unsigned long long)context->backend.diagnostics.shutdown_count,
        initial_capture,
        resized_capture);
    return true;
}
