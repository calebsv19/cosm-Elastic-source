#include "connected_mechanics_sim/app/app_resources.h"
#include "connected_mechanics_sim/render/backend_types.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if defined(__APPLE__)
#include <limits.h>
#include <mach-o/dyld.h>
#endif

#ifndef CONNECTED_MECHANICS_VK_RESOURCE_ROOT
#define CONNECTED_MECHANICS_VK_RESOURCE_ROOT "third_party/codework_shared/vk_renderer"
#endif

#ifndef CONNECTED_MECHANICS_MECHANICS_VISUAL_RESOURCE_ROOT
#define CONNECTED_MECHANICS_MECHANICS_VISUAL_RESOURCE_ROOT "assets/mechanics"
#endif

static bool safe_absolute_override(const char *path) {
    return path != NULL && path[0] == '/' &&
           strchr(path, '\n') == NULL && strchr(path, '\r') == NULL;
}

#if defined(__APPLE__)
static bool bundle_resource_path(
    const char *suffix,
    char *output,
    size_t output_capacity,
    const char *required_file) {
    char executable[PATH_MAX];
    char resolved[PATH_MAX];
    char *slash;
    uint32_t size = (uint32_t)sizeof(executable);
    int written;

    if (suffix == NULL || output == NULL || output_capacity == 0u ||
        _NSGetExecutablePath(executable, &size) != 0 ||
        realpath(executable, resolved) == NULL) {
        return false;
    }
    slash = strrchr(resolved, '/');
    if (slash == NULL) {
        return false;
    }
    *slash = '\0';
    written = snprintf(output, output_capacity, "%s/../Resources/%s", resolved, suffix);
    if (written < 0 || (size_t)written >= output_capacity) {
        return false;
    }
    if (required_file != NULL) {
        char probe[PATH_MAX];
        written = snprintf(probe, sizeof(probe), "%s/%s", output, required_file);
        if (written < 0 || (size_t)written >= sizeof(probe) ||
            access(probe, R_OK) != 0) {
            return false;
        }
    }
    return true;
}
#endif

const char *connected_mechanics_sim_resource_root(void) {
    static char bundled_root[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY];
    const char *override = getenv("CONNECTED_MECHANICS_RESOURCE_ROOT");
    if (safe_absolute_override(override)) {
        return override;
    }
#if defined(__APPLE__)
    if (bundle_resource_path(
            "vk_renderer",
            bundled_root,
            sizeof(bundled_root),
            "shaders/textured.vert.spv")) {
        return bundled_root;
    }
#endif
    return CONNECTED_MECHANICS_VK_RESOURCE_ROOT;
}

const char *connected_mechanics_sim_mechanics_visual_resource_root(void) {
    static char bundled_root[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY];
    const char *override = getenv("CONNECTED_MECHANICS_MECHANICS_VISUAL_ROOT");
    if (safe_absolute_override(override)) return override;
#if defined(__APPLE__)
    if (bundle_resource_path(
            "mechanics", bundled_root, sizeof(bundled_root), "mass_enamel.bmp")) {
        return bundled_root;
    }
#endif
    return CONNECTED_MECHANICS_MECHANICS_VISUAL_RESOURCE_ROOT;
}

void connected_mechanics_sim_prepare_font_resources(void) {
    const char *override = getenv("CONNECTED_MECHANICS_FONT_ROOT");
    static char bundled_fonts[CONNECTED_MECHANICS_BACKEND_ROOT_CAPACITY];
    if (safe_absolute_override(override)) {
        return;
    }
#if defined(__APPLE__)
    if (bundle_resource_path(
            "vk_renderer/shared/assets/fonts",
            bundled_fonts,
            sizeof(bundled_fonts),
            "Lato-Regular.ttf")) {
        (void)setenv("CONNECTED_MECHANICS_FONT_ROOT", bundled_fonts, 1);
    }
#endif
}
