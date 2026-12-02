#include "connected_mechanics_sim/render/render_pipeline.h"

#include <stdio.h>

static bool record_vulkan_submit_failure(
    ConnectedMechanicsAppContext *context,
    const char *stage,
    CoreResult result) {
    if (context != NULL) {
        context->backend.diagnostics.failure =
            CONNECTED_MECHANICS_BACKEND_FRAME_END_FAILED;
        (void)snprintf(
            context->backend.diagnostics.stage,
            sizeof(context->backend.diagnostics.stage),
            "%s",
            stage);
        (void)snprintf(
            context->backend.diagnostics.message,
            sizeof(context->backend.diagnostics.message),
            "%s",
            result.message == NULL ? "kit_render submission failed" : result.message);
    }
    return false;
}

bool connected_mechanics_sim_render_submit(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsRenderSubmitTarget target) {
    ConnectedMechanicsRenderPipelineState *pipeline;
    KitRenderFrame frame;
    CoreResult result;
    size_t derived_count;
    if (context == NULL || !context->render_pipeline.initialized ||
        !context->render_pipeline.diagnostics.frame_derived) {
        return false;
    }
    pipeline = &context->render_pipeline;
    if (target == CONNECTED_MECHANICS_RENDER_SUBMIT_NULL) {
        pipeline->diagnostics.null_submits += 1u;
        pipeline->diagnostics.frame_derived = false;
        return true;
    }
    if (target != CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN ||
        !pipeline->vulkan_attached || !context->backend.renderer_initialized) {
        return false;
    }
    derived_count = pipeline->command_buffer.count;
    result = kit_render_begin_frame(
        &pipeline->vulkan_context,
        pipeline->snapshot.width_px,
        pipeline->snapshot.height_px,
        &pipeline->command_buffer,
        &frame);
    if (result.code != CORE_OK) {
        return record_vulkan_submit_failure(context, "kit_render_begin", result);
    }
    pipeline->command_buffer.count = derived_count;
    result = kit_render_end_frame(&pipeline->vulkan_context, &frame);
    if (result.code != CORE_OK) {
        return record_vulkan_submit_failure(context, "kit_render_end", result);
    }
    vk_renderer_wait_idle(&context->backend.renderer);
    context->backend.diagnostics.presented_frames += 1u;
    pipeline->diagnostics.vulkan_submits += 1u;
    pipeline->diagnostics.frame_derived = false;
    return true;
}
