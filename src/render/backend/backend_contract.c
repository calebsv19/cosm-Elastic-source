#include "connected_mechanics_sim/render/backend.h"

#include <stdio.h>
#include <string.h>

static bool readable_file(const char *root, const char *name) {
    char path[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY + 64u];
    FILE *file;
    int count;
    count = snprintf(path, sizeof(path), "%s/shaders/%s", root, name);
    if (count < 0 || (size_t)count >= sizeof(path)) {
        return false;
    }
    file = fopen(path, "rb");
    if (file == NULL) {
        return false;
    }
    return fclose(file) == 0;
}

static bool readable_root_file(const char *root, const char *name) {
    char path[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY + 64u];
    FILE *file;
    int count = snprintf(path, sizeof(path), "%s/%s", root, name);
    if (count < 0 || (size_t)count >= sizeof(path)) {
        return false;
    }
    file = fopen(path, "rb");
    if (file == NULL) {
        return false;
    }
    return fclose(file) == 0;
}

bool connected_mechanics_sim_backend_resource_root_valid(const char *root) {
    static const char *const required[] = {
        "line.vert.spv",
        "line.frag.spv",
        "fill.vert.spv",
        "fill.frag.spv",
        "textured.vert.spv",
        "textured.frag.spv"
    };
    size_t index;
    if (root == NULL || root[0] == '\0') {
        return false;
    }
    for (index = 0u; index < sizeof(required) / sizeof(required[0]); ++index) {
        if (!readable_file(root, required[index])) {
            return false;
        }
    }
    return true;
}

bool connected_mechanics_sim_backend_font_root_valid(const char *root) {
    static const char *const required[] = {
        "Lato-Regular.ttf",
        "Lato-Bold.ttf",
        "Montserrat-Regular.ttf",
        "Montserrat-Medium.ttf",
        "Montserrat-Bold.ttf"
    };
    size_t index;
    if (root == NULL || root[0] == '\0') {
        return false;
    }
    for (index = 0u; index < sizeof(required) / sizeof(required[0]); ++index) {
        if (!readable_root_file(root, required[index])) {
            return false;
        }
    }
    return true;
}

bool connected_mechanics_sim_backend_result_requires_recreate(VkResult result) {
    return result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR;
}

const char *connected_mechanics_sim_backend_failure_name(
    ConnectedMechanicsBackendFailure failure) {
    static const char *const names[] = {
        "ok",
        "invalid_argument",
        "resource_root_invalid",
        "font_resource_invalid",
        "sdl_init_failed",
        "window_create_failed",
        "renderer_init_failed",
        "validation_unavailable",
        "frame_begin_failed",
        "frame_end_failed",
        "swapchain_recreate_failed"
    };
    if ((unsigned int)failure >= sizeof(names) / sizeof(names[0])) {
        return "unknown";
    }
    return names[failure];
}
