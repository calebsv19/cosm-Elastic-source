#include "connected_mechanics_sim/render/backend.h"
#include "connected_mechanics_sim/app/app_resources.h"
#include "connected_mechanics_sim/render/mechanics_visual_assets.h"

#include <SDL2/SDL_vulkan.h>

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void backend_failure(
    ConnectedMechanicsBackendState *backend,
    ConnectedMechanicsBackendFailure failure,
    VkResult result,
    const char *stage,
    const char *message) {
    backend->diagnostics.failure = failure;
    backend->diagnostics.last_vk_result = result;
    (void)snprintf(
        backend->diagnostics.stage,
        sizeof(backend->diagnostics.stage),
        "%s",
        stage != NULL ? stage : "unknown");
    (void)snprintf(
        backend->diagnostics.message,
        sizeof(backend->diagnostics.message),
        "%s",
        message != NULL ? message : "backend failure");
}

bool connected_mechanics_sim_backend_initialize(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height,
    bool validation_required,
    bool hidden_window) {
    ConnectedMechanicsBackendState *backend;
    VkRendererConfig config;
    Uint32 flags = SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE |
                   SDL_WINDOW_ALLOW_HIGHDPI;
    VkResult result;
    uint64_t prior_init_count;
    uint64_t prior_shutdown_count;
    uint64_t prior_presented_frames;
    uint64_t prior_swapchain_recreates;

    if (context == NULL || width == 0u || height == 0u) {
        return false;
    }
    backend = &context->backend;
    if (backend->renderer_initialized) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_INVALID_ARGUMENT,
            VK_ERROR_INITIALIZATION_FAILED,
            "initialize",
            "backend is already initialized");
        return false;
    }
    prior_init_count = backend->diagnostics.init_count;
    prior_shutdown_count = backend->diagnostics.shutdown_count;
    prior_presented_frames = backend->diagnostics.presented_frames;
    prior_swapchain_recreates = backend->diagnostics.swapchain_recreates;
    memset(backend, 0, sizeof(*backend));
    backend->diagnostics.init_count = prior_init_count;
    backend->diagnostics.shutdown_count = prior_shutdown_count;
    backend->diagnostics.presented_frames = prior_presented_frames;
    backend->diagnostics.swapchain_recreates = prior_swapchain_recreates;
    backend->diagnostics.validation_required = validation_required;
    (void)snprintf(
        backend->shader_root,
        sizeof(backend->shader_root),
        "%s",
        context->roots.resource_root);
    if (realpath(
            connected_mechanics_sim_mechanics_visual_resource_root(),
            backend->mechanics_visual_root) == NULL) {
        backend->mechanics_visual_root[0] = '\0';
    }
    if (!connected_mechanics_sim_backend_resource_root_valid(
            backend->shader_root)) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_RESOURCE_ROOT_INVALID,
            VK_ERROR_INITIALIZATION_FAILED,
            "resource_root",
            "required SPIR-V shader resources are missing");
        return false;
    }
    /*
     * vk_renderer resolves its fixed shader names relative to the process
     * working directory before consulting its development-only compile path.
     * Make the validated runtime root authoritative so packaged execution
     * never probes the source workspace.
     */
    if (chdir(backend->shader_root) != 0) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_RESOURCE_ROOT_INVALID,
            VK_ERROR_INITIALIZATION_FAILED,
            "resource_root",
            "validated shader resource root could not be activated");
        return false;
    }
    {
        const char *font_root = getenv("CONNECTED_MECHANICS_FONT_ROOT");
        if (font_root == NULL || font_root[0] == '\0') {
            font_root = "shared/assets/fonts";
        }
        if (!connected_mechanics_sim_backend_font_root_valid(font_root)) {
            backend_failure(
                backend,
                CONNECTED_MECHANICS_BACKEND_FONT_RESOURCE_INVALID,
                VK_ERROR_INITIALIZATION_FAILED,
                "font_resources",
                "required core_font assets are missing; bitmap fallback is forbidden");
            return false;
        }
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_SDL_INIT_FAILED,
            VK_ERROR_INITIALIZATION_FAILED,
            "sdl_init",
            SDL_GetError());
        return false;
    }
    backend->sdl_initialized = true;
    if (hidden_window) {
        flags |= SDL_WINDOW_HIDDEN;
    } else {
        flags |= SDL_WINDOW_SHOWN;
    }
    backend->window = SDL_CreateWindow(
        "Elastic",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        (int)width,
        (int)height,
        flags);
    if (backend->window == NULL) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_WINDOW_CREATE_FAILED,
            VK_ERROR_INITIALIZATION_FAILED,
            "window_create",
            SDL_GetError());
        connected_mechanics_sim_backend_shutdown(context);
        return false;
    }
    backend->window_initialized = true;
    vk_renderer_config_set_defaults(&config);
    config.enable_validation = validation_required ? VK_TRUE : VK_FALSE;
    result = vk_renderer_init(&backend->renderer, backend->window, &config);
    if (result != VK_SUCCESS) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_RENDERER_INIT_FAILED,
            result,
            "renderer_init",
            "vk_renderer_init failed");
        connected_mechanics_sim_backend_shutdown(context);
        return false;
    }
    backend->renderer_initialized = true;
    /* The material is an optional render resource: a missing/corrupt asset
     * deliberately keeps the procedural mass face rather than failing startup. */
    (void)connected_mechanics_sim_mechanics_visual_assets_load(
        backend, backend->mechanics_visual_root);
    backend->diagnostics.validation_active =
        backend->renderer.context.device != NULL &&
        backend->renderer.context.device->validation_enabled == VK_TRUE;
    if (validation_required && !backend->diagnostics.validation_active) {
        backend_failure(
            backend,
            CONNECTED_MECHANICS_BACKEND_VALIDATION_UNAVAILABLE,
            VK_ERROR_LAYER_NOT_PRESENT,
            "validation",
            "validation was required but VK_LAYER_KHRONOS_validation was not active");
        connected_mechanics_sim_backend_shutdown(context);
        return false;
    }
    backend->diagnostics.failure = CONNECTED_MECHANICS_BACKEND_OK;
    backend->diagnostics.last_vk_result = VK_SUCCESS;
    backend->diagnostics.init_count += 1u;
    (void)snprintf(backend->diagnostics.stage, sizeof(backend->diagnostics.stage), "ready");
    (void)snprintf(backend->diagnostics.message, sizeof(backend->diagnostics.message), "ok");
    return true;
}

void connected_mechanics_sim_backend_shutdown(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsBackendState *backend;
    uint64_t init_count;
    uint64_t shutdown_count;
    if (context == NULL) {
        return;
    }
    backend = &context->backend;
    init_count = backend->diagnostics.init_count;
    shutdown_count = backend->diagnostics.shutdown_count;
    if (backend->renderer_initialized) {
        vk_renderer_wait_idle(&backend->renderer);
        connected_mechanics_sim_mechanics_visual_assets_unload(backend);
        vk_renderer_shutdown(&backend->renderer);
        backend->renderer_initialized = false;
        shutdown_count += 1u;
    }
    if (backend->window_initialized) {
        SDL_DestroyWindow(backend->window);
        backend->window = NULL;
        backend->window_initialized = false;
    }
    if (backend->sdl_initialized) {
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        SDL_Quit();
        backend->sdl_initialized = false;
    }
    backend->diagnostics.init_count = init_count;
    backend->diagnostics.shutdown_count = shutdown_count;
}
