#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include <string.h>

static const char *const GROUPS[] = {
    "Foundations", "Strands", "Cloth", "Rigid 2D", "Deformables", "Coupled 2D",
    "Mixed contact", "Boundary contact"
};
#define GROUP_COUNT (sizeof(GROUPS) / sizeof(GROUPS[0]))

const char *connected_mechanics_sim_preset_group_label(size_t index) {
    /* Short presentation label keeps disclosure and count visible in a narrow pane. */
    return index == 7u ? "Edge contact" : index < GROUP_COUNT ? GROUPS[index] : NULL;
}

size_t connected_mechanics_sim_preset_group_count(size_t group) {
    size_t count = 0u;
    if (group >= GROUP_COUNT) return 0u;
    for (size_t i = 0u; i < connected_mechanics_sim_mechanics_preset_count(); ++i) {
        const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_at(i);
        if (preset && strcmp(preset->group, GROUPS[group]) == 0) ++count;
    }
    return count;
}

size_t connected_mechanics_sim_preset_row_count(bool original_collapsed, bool advanced_collapsed, uint32_t collapsed_groups) {
    size_t count = 5u + ((collapsed_groups & CMS_PRESET_MATERIAL_GROUP_BIT) ? 0u : CMS_LIVE3D_MATERIAL_PRESETS) + ((collapsed_groups & CMS_PRESET_LIVE3D_GROUP_BIT) ? 0u : CMS_LIVE3D_BASE_PRESETS) + ((collapsed_groups & CMS_PRESET_WORLD_GROUP_BIT) ? 0u : cms_world2d_preset_count());
    if (!original_collapsed) {
        count += GROUP_COUNT;
        for (size_t group = 0u; group < GROUP_COUNT; ++group)
            if (!(collapsed_groups & (1u << group))) count += connected_mechanics_sim_preset_group_count(group);
    }
    return count + (advanced_collapsed ? 0u : connected_mechanics_sim_scalable_cloth_preset_count());
}

bool connected_mechanics_sim_preset_row_at(bool original_collapsed, bool advanced_collapsed, uint32_t collapsed_groups,
    size_t row, ConnectedMechanicsFixtureListRowKind *out_kind, size_t *out_index) {
    if (out_kind == NULL || out_index == NULL) return false;
    *out_index = 0u;
    if(row==0u){*out_kind=CMS_PRESET_MATERIAL_HEADER;return true;}
    --row;
    if(!(collapsed_groups & CMS_PRESET_MATERIAL_GROUP_BIT)){if(row<CMS_LIVE3D_MATERIAL_PRESETS){*out_kind=CMS_PRESET_LIVE3D;*out_index=CMS_LIVE3D_BASE_PRESETS+row;return true;}row-=CMS_LIVE3D_MATERIAL_PRESETS;}
    if(row==0u){*out_kind=CMS_PRESET_LIVE3D_HEADER;return true;}
    --row;
    if(!(collapsed_groups & CMS_PRESET_LIVE3D_GROUP_BIT)){
        if(row<CMS_LIVE3D_BASE_PRESETS){*out_kind=CMS_PRESET_LIVE3D;*out_index=cms_live3d_library_index(row);return true;}
        row-=CMS_LIVE3D_BASE_PRESETS;
    }
    if(row==0u){*out_kind=CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER;return true;}
    --row;
    if (!(collapsed_groups & CMS_PRESET_WORLD_GROUP_BIT)) {
        if(row<cms_world2d_preset_count()){*out_kind=CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET;*out_index=row;return true;}
        row-=cms_world2d_preset_count();
    }
    if (row == 0u) { *out_kind = CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER; return true; }
    --row;
    if (!original_collapsed) {
        for (size_t group = 0u; group < GROUP_COUNT; ++group) {
            if (row == 0u) {
                *out_kind = CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER;
                *out_index = group; return true;
            }
            --row;
            if (collapsed_groups & (1u << group)) continue;
            for (size_t index = 0u; index < connected_mechanics_sim_mechanics_preset_count(); ++index) {
                const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_at(index);
                if (preset == NULL || strcmp(preset->group, GROUPS[group]) != 0) continue;
                if (row == 0u) {
                    *out_kind = CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET;
                    *out_index = index; return true;
                }
                --row;
            }
        }
    }
    if (row == 0u) { *out_kind = CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER; return true; }
    --row;
    if (!advanced_collapsed && row < connected_mechanics_sim_scalable_cloth_preset_count()) {
        *out_kind = CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET;
        *out_index = row; return true;
    }
    return false;
}
