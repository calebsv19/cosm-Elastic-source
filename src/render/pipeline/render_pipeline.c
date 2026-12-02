#include "connected_mechanics_sim/render/render_pipeline.h"

#include <string.h>

bool connected_mechanics_sim_render_pipeline_initialize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsRenderPipelineState *pipeline;
    CoreResult result;
    if (context == NULL) {
        return false;
    }
    pipeline = &context->render_pipeline;
    memset(pipeline, 0, sizeof(*pipeline));
    result = kit_render_context_init(
        &pipeline->derive_context,
        KIT_RENDER_BACKEND_NULL,
        CORE_THEME_PRESET_DARK_DEFAULT,
        CORE_FONT_PRESET_IDE);
    if (result.code != CORE_OK) {
        return false;
    }
    result = kit_ui_context_init(&pipeline->derive_ui, &pipeline->derive_context);
    if (result.code != CORE_OK) {
        kit_render_context_shutdown(&pipeline->derive_context);
        return false;
    }
    pipeline->command_buffer.commands = pipeline->commands;
    pipeline->command_buffer.capacity = CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY;
    pipeline->initialized = true;
    return true;
}

bool connected_mechanics_sim_render_pipeline_attach_vulkan(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsRenderPipelineState *pipeline;
    CoreResult result;
    if (context == NULL || !context->render_pipeline.initialized ||
        !context->backend.renderer_initialized) {
        return false;
    }
    pipeline = &context->render_pipeline;
    if (pipeline->vulkan_attached) {
        return false;
    }
    result = kit_render_context_init(
        &pipeline->vulkan_context,
        KIT_RENDER_BACKEND_VULKAN,
        CORE_THEME_PRESET_DARK_DEFAULT,
        CORE_FONT_PRESET_IDE);
    if (result.code != CORE_OK) {
        return false;
    }
    result = kit_render_attach_external_backend(
        &pipeline->vulkan_context,
        &context->backend.renderer);
    if (result.code != CORE_OK) {
        kit_render_context_shutdown(&pipeline->vulkan_context);
        return false;
    }
    pipeline->vulkan_attached = true;
    return true;
}

void connected_mechanics_sim_render_pipeline_detach_vulkan(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->render_pipeline.vulkan_attached) {
        return;
    }
    kit_render_context_shutdown(&context->render_pipeline.vulkan_context);
    memset(
        &context->render_pipeline.vulkan_context,
        0,
        sizeof(context->render_pipeline.vulkan_context));
    context->render_pipeline.vulkan_attached = false;
}

void connected_mechanics_sim_render_pipeline_shutdown(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->render_pipeline.initialized) {
        return;
    }
    connected_mechanics_sim_render_pipeline_detach_vulkan(context);
    kit_render_context_shutdown(&context->render_pipeline.derive_context);
    memset(&context->render_pipeline, 0, sizeof(context->render_pipeline));
}
