#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_ASSETS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_ASSETS_H

#include <stdbool.h>
#include <stddef.h>

#include "connected_mechanics_sim/render/backend_types.h"

#define CONNECTED_MECHANICS_MECHANICS_ASSET_PATH_CAPACITY 512u

typedef struct ConnectedMechanicsMechanicsVisualAssetManifest {
    const char *name;
    const char *relative_path;
    const char *sha256;
} ConnectedMechanicsMechanicsVisualAssetManifest;

const ConnectedMechanicsMechanicsVisualAssetManifest *
connected_mechanics_sim_mechanics_visual_mass_material_manifest(void);
bool connected_mechanics_sim_mechanics_visual_assets_root_valid(const char *root);
bool connected_mechanics_sim_mechanics_visual_assets_load(
    ConnectedMechanicsBackendState *backend,
    const char *root);
void connected_mechanics_sim_mechanics_visual_assets_unload(
    ConnectedMechanicsBackendState *backend);

#endif
