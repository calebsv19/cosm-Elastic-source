#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_CLOTH_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_CLOTH_H

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"

#define CONNECTED_MECHANICS_CLOTH_GRID_ANCHOR_CAPACITY 4u
#define CONNECTED_MECHANICS_COMPOSABLE_PRESET_REQUEST_CAPACITY 2048u
typedef struct ConnectedMechanicsClothGridAnchor {
    uint32_t row, column;
    double target_x_m, target_y_m;
} ConnectedMechanicsClothGridAnchor;
typedef struct ConnectedMechanicsClothGridPreset {
    char scene_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char label[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    uint32_t rows, columns;
    double spacing_m, top_y_m, point_mass_kg;
    size_t anchor_count;
    ConnectedMechanicsClothGridAnchor anchors[CONNECTED_MECHANICS_CLOTH_GRID_ANCHOR_CAPACITY];
} ConnectedMechanicsClothGridPreset;

typedef enum ConnectedMechanicsComposablePresetCode {
    CONNECTED_MECHANICS_COMPOSABLE_PRESET_OK = 0,
    CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST = 1,
    CONNECTED_MECHANICS_COMPOSABLE_PRESET_VALIDATION_FAILED = 2,
    CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED = 3
} ConnectedMechanicsComposablePresetCode;

typedef struct ConnectedMechanicsComposablePresetResult {
    ConnectedMechanicsComposablePresetCode code;
    size_t anchor_count;
    uint64_t candidate_digest;
    char message[96];
} ConnectedMechanicsComposablePresetResult;

/* K16-S2 typed declarative cloth family. It compiles a complete K14 source
 * and rejects oversized grids before any caller-visible output mutation. */
bool connected_mechanics_sim_cloth_grid_compile_preset(
    const ConnectedMechanicsClothGridPreset *preset, ConnectedMechanicsMixedScene2D *scene);
/* K16-S2-B accepts one complete physical-family candidate. It is a strict
 * declarative request, never a sequence of live-world mutations. */
bool connected_mechanics_sim_cloth_grid_apply_composable_request(
    const char *request, ConnectedMechanicsMixedScene2D *scene,
    ConnectedMechanicsComposablePresetResult *result);
const char *connected_mechanics_sim_composable_preset_code_name(
    ConnectedMechanicsComposablePresetCode code);

/* K4's bounded, non-contact 3x3 hanging patch topology compiler. */
bool connected_mechanics_sim_cloth_seed_hanging_patch(ConnectedMechanicsDynamicAssembly *assembly);
/* K5 contact fixture: the K4 patch settles onto a bounded static floor. */
bool connected_mechanics_sim_cloth_seed_hanging_patch_on_floor(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_impact(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_anchor_block(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_cloth_seed_hanging_patch_floor_box(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_cloth_seed_folded_strip_self_contact(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_strand_seed_hanging_pair_kinematic_push(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_cloth_seed_dense_stretch_grid(ConnectedMechanicsDynamicAssembly *assembly);

#endif
