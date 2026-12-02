#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_PRESET_ROWS_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_PRESET_ROWS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define CMS_PRESET_MATERIAL_GROUP_BIT (1u << 10)
#define CMS_PRESET_LIVE3D_GROUP_BIT (1u << 9)
#define CMS_PRESET_WORLD_GROUP_BIT (1u << 8)

typedef enum ConnectedMechanicsFixtureListRowKind {
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER = 0,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET = 1,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER = 2,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET = 3,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER = 4,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER = 5,
    CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET = 6,
    CMS_PRESET_LIVE3D_HEADER = 7, CMS_PRESET_LIVE3D = 8, CMS_PRESET_MATERIAL_HEADER = 9
} ConnectedMechanicsFixtureListRowKind;

size_t connected_mechanics_sim_preset_row_count(bool original_collapsed, bool advanced_collapsed, uint32_t collapsed_groups);
bool connected_mechanics_sim_preset_row_at(bool original_collapsed, bool advanced_collapsed, uint32_t collapsed_groups,
    size_t row, ConnectedMechanicsFixtureListRowKind *out_kind, size_t *out_index);
const char *connected_mechanics_sim_preset_group_label(size_t index);
size_t connected_mechanics_sim_preset_group_count(size_t index);
#endif
