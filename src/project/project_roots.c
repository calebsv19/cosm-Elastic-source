#include "connected_mechanics_sim/project/project.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static ConnectedMechanicsProjectResult root_result(
    ConnectedMechanicsProjectResultCode code,
    const char *message) {
    ConnectedMechanicsProjectResult result = {code, message};
    return result;
}

static bool copy_path(char *destination, size_t capacity, const char *source) {
    int written;
    if (destination == NULL || capacity == 0u || source == NULL) {
        return false;
    }
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

static bool is_absolute_path(const char *path) {
    return path != NULL && path[0] == '/';
}

static bool path_is_within(const char *path, const char *root) {
    size_t path_length;
    size_t root_length;
    if (!is_absolute_path(path) || !is_absolute_path(root)) {
        return false;
    }
    path_length = strlen(path);
    root_length = strlen(root);
    while (root_length > 1u && root[root_length - 1u] == '/') {
        root_length -= 1u;
    }
    if (path_length < root_length) {
        return false;
    }
    return strncmp(path, root, root_length) == 0 &&
           (path_length == root_length || path[root_length] == '/');
}

bool connected_mechanics_sim_roots_initialize(
    ConnectedMechanicsRootState *roots,
    const char *resource_root) {
    if (roots == NULL || resource_root == NULL) {
        return false;
    }
    memset(roots, 0, sizeof(*roots));
    if (!copy_path(
            roots->resource_root,
            sizeof(roots->resource_root),
            resource_root)) {
        return false;
    }
    return connected_mechanics_sim_roots_reset_defaults(roots);
}

bool connected_mechanics_sim_roots_reset_defaults(
    ConnectedMechanicsRootState *roots) {
    static const char *const suffixes[CONNECTED_MECHANICS_ROOT_COUNT] = {
        "/Library/Application Support/CodeWork/ConnectedMechanicsSim",
        "/Library/Application Support/CodeWork/ConnectedMechanicsSim/Imports",
        "/Library/Application Support/CodeWork/ConnectedMechanicsSim/Exports",
        "/Library/Application Support/CodeWork/ConnectedMechanicsSim/Projects"
    };
    const char *home;
    size_t index;
    if (roots == NULL) {
        return false;
    }
    home = getenv("HOME");
    for (index = 0u; index < CONNECTED_MECHANICS_ROOT_COUNT; ++index) {
        roots->values[index][0] = '\0';
    }
    roots->defaults_resolved = false;
    roots->validated = false;
    if (home == NULL || home[0] != '/') {
        return false;
    }
    for (index = 0u; index < CONNECTED_MECHANICS_ROOT_COUNT; ++index) {
        int written = snprintf(
            roots->values[index],
            sizeof(roots->values[index]),
            "%s%s",
            home,
            suffixes[index]);
        if (written < 0 ||
            (size_t)written >= sizeof(roots->values[index])) {
            return false;
        }
    }
    roots->defaults_resolved = true;
    return true;
}

bool connected_mechanics_sim_root_set(
    ConnectedMechanicsRootState *roots,
    ConnectedMechanicsRootKind kind,
    const char *path) {
    if (roots == NULL || kind < CONNECTED_MECHANICS_ROOT_RUNTIME ||
        kind >= CONNECTED_MECHANICS_ROOT_COUNT || path == NULL) {
        return false;
    }
    roots->validated = false;
    return copy_path(
        roots->values[(size_t)kind],
        sizeof(roots->values[(size_t)kind]),
        path);
}

const char *connected_mechanics_sim_root_get(
    const ConnectedMechanicsRootState *roots,
    ConnectedMechanicsRootKind kind) {
    if (roots == NULL || kind < CONNECTED_MECHANICS_ROOT_RUNTIME ||
        kind >= CONNECTED_MECHANICS_ROOT_COUNT) {
        return NULL;
    }
    return roots->values[(size_t)kind];
}

ConnectedMechanicsProjectResult connected_mechanics_sim_roots_validate(
    ConnectedMechanicsRootState *roots,
    bool require_existing) {
    size_t index;
    if (roots == NULL) {
        return root_result(
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "null root state");
    }
    roots->validated = false;
    for (index = 0u; index < CONNECTED_MECHANICS_ROOT_COUNT; ++index) {
        const char *path = roots->values[index];
        if (path[0] == '\0') {
            return root_result(
                CONNECTED_MECHANICS_PROJECT_ROOT_EMPTY,
                "root path is empty");
        }
        if (!is_absolute_path(path)) {
            return root_result(
                CONNECTED_MECHANICS_PROJECT_ROOT_NOT_ABSOLUTE,
                "root path must be absolute");
        }
        if (path_is_within(path, roots->resource_root)) {
            return root_result(
                CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES,
                "mutable root may not be inside immutable resources");
        }
        if (require_existing) {
            struct stat status;
            if (stat(path, &status) != 0 || !S_ISDIR(status.st_mode)) {
                return root_result(
                    CONNECTED_MECHANICS_PROJECT_ROOT_NOT_DIRECTORY,
                    "root path is not an existing directory");
            }
            if (access(path, W_OK) != 0) {
                return root_result(
                    CONNECTED_MECHANICS_PROJECT_ROOT_NOT_WRITABLE,
                    "root path is not writable");
            }
        }
    }
    roots->validated = true;
    return root_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}
