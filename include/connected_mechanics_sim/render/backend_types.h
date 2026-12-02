#ifndef CONNECTED_MECHANICS_SIM_RENDER_BACKEND_TYPES_H
#define CONNECTED_MECHANICS_SIM_RENDER_BACKEND_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "vk_renderer.h"

#define CONNECTED_MECHANICS_BACKEND_MESSAGE_CAPACITY 160u
#define CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY 512u

typedef enum ConnectedMechanicsBackendFailure {
    CONNECTED_MECHANICS_BACKEND_OK = 0,
    CONNECTED_MECHANICS_BACKEND_INVALID_ARGUMENT = 1,
    CONNECTED_MECHANICS_BACKEND_RESOURCE_ROOT_INVALID = 2,
    CONNECTED_MECHANICS_BACKEND_FONT_RESOURCE_INVALID = 3,
    CONNECTED_MECHANICS_BACKEND_SDL_INIT_FAILED = 4,
    CONNECTED_MECHANICS_BACKEND_WINDOW_CREATE_FAILED = 5,
    CONNECTED_MECHANICS_BACKEND_RENDERER_INIT_FAILED = 6,
    CONNECTED_MECHANICS_BACKEND_VALIDATION_UNAVAILABLE = 7,
    CONNECTED_MECHANICS_BACKEND_FRAME_BEGIN_FAILED = 8,
    CONNECTED_MECHANICS_BACKEND_FRAME_END_FAILED = 9,
    CONNECTED_MECHANICS_BACKEND_SWAPCHAIN_RECREATE_FAILED = 10
} ConnectedMechanicsBackendFailure;

typedef struct ConnectedMechanicsBackendDiagnostics {
    ConnectedMechanicsBackendFailure failure;
    VkResult last_vk_result;
    char stage[32];
    char message[CONNECTED_MECHANICS_BACKEND_MESSAGE_CAPACITY];
    uint64_t init_count;
    uint64_t shutdown_count;
    uint64_t presented_frames;
    uint64_t swapchain_recreates;
    bool validation_required;
    bool validation_active;
} ConnectedMechanicsBackendDiagnostics;

typedef struct ConnectedMechanicsBackendState {
    SDL_Window *window;
    VkRenderer renderer;
    VkRendererTexture mass_material_texture;
    char shader_root[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY];
    char mechanics_visual_root[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY];
    ConnectedMechanicsBackendDiagnostics diagnostics;
    bool sdl_initialized;
    bool window_initialized;
    bool renderer_initialized;
    bool mass_material_loaded;
} ConnectedMechanicsBackendState;

#endif
