#include "connected_mechanics_sim/render/mechanics_visual_assets.h"

#include <SDL2/SDL.h>

#include <CommonCrypto/CommonDigest.h>

#include <stdio.h>
#include <string.h>
#include <unistd.h>

static const ConnectedMechanicsMechanicsVisualAssetManifest mass_material = {
    "mass.default.material",
    "mass_enamel.bmp",
    "87a5f8fdc6424f51da3bbd49c1d334c18cffe8499be555c3b173c014b5f353b8"
};

const ConnectedMechanicsMechanicsVisualAssetManifest *
connected_mechanics_sim_mechanics_visual_mass_material_manifest(void) {
    return &mass_material;
}

static bool asset_path(const char *root, char *output, size_t capacity) {
    int written;
    if (root == NULL || root[0] == '\0' || output == NULL || capacity == 0u) return false;
    written = snprintf(output, capacity, "%s/%s", root, mass_material.relative_path);
    return written >= 0 && (size_t)written < capacity;
}

static bool asset_hash_matches(const char *path) {
    static const char hex[] = "0123456789abcdef";
    unsigned char digest[CC_SHA256_DIGEST_LENGTH];
    unsigned char buffer[4096];
    char encoded[CC_SHA256_DIGEST_LENGTH * 2u + 1u];
    CC_SHA256_CTX context;
    FILE *file;
    size_t count;
    size_t index;
    file = fopen(path, "rb");
    if (file == NULL) return false;
    CC_SHA256_Init(&context);
    while ((count = fread(buffer, 1u, sizeof(buffer), file)) != 0u) {
        CC_SHA256_Update(&context, buffer, (CC_LONG)count);
    }
    if (ferror(file) != 0) {
        (void)fclose(file);
        return false;
    }
    (void)fclose(file);
    CC_SHA256_Final(digest, &context);
    for (index = 0u; index < CC_SHA256_DIGEST_LENGTH; ++index) {
        encoded[index * 2u] = hex[digest[index] >> 4u];
        encoded[index * 2u + 1u] = hex[digest[index] & 0x0fu];
    }
    encoded[CC_SHA256_DIGEST_LENGTH * 2u] = '\0';
    return strcmp(encoded, mass_material.sha256) == 0;
}

bool connected_mechanics_sim_mechanics_visual_assets_root_valid(const char *root) {
    char path[CONNECTED_MECHANICS_MECHANICS_ASSET_PATH_CAPACITY];
    SDL_Surface *surface;
    bool valid;
    if (!asset_path(root, path, sizeof(path)) || access(path, R_OK) != 0 ||
        !asset_hash_matches(path)) return false;
    surface = SDL_LoadBMP(path);
    if (surface == NULL) return false;
    valid = surface->w == 256 && surface->h == 256;
    SDL_FreeSurface(surface);
    return valid;
}

bool connected_mechanics_sim_mechanics_visual_assets_load(
    ConnectedMechanicsBackendState *backend,
    const char *root) {
    char path[CONNECTED_MECHANICS_MECHANICS_ASSET_PATH_CAPACITY];
    SDL_Surface *surface;
    VkResult result;
    if (backend == NULL || !backend->renderer_initialized ||
        !asset_path(root, path, sizeof(path)) ||
        !connected_mechanics_sim_mechanics_visual_assets_root_valid(root)) return false;
    surface = SDL_LoadBMP(path);
    if (surface == NULL || surface->w != 256 || surface->h != 256) {
        if (surface != NULL) SDL_FreeSurface(surface);
        return false;
    }
    result = vk_renderer_upload_sdl_surface_with_filter(
        &backend->renderer, surface, &backend->mass_material_texture, VK_FILTER_LINEAR);
    SDL_FreeSurface(surface);
    if (result != VK_SUCCESS) return false;
    backend->mass_material_loaded = true;
    return true;
}

void connected_mechanics_sim_mechanics_visual_assets_unload(
    ConnectedMechanicsBackendState *backend) {
    if (backend == NULL || !backend->mass_material_loaded) return;
    vk_renderer_texture_destroy(&backend->renderer, &backend->mass_material_texture);
    memset(&backend->mass_material_texture, 0, sizeof(backend->mass_material_texture));
    backend->mass_material_loaded = false;
}
