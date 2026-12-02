#ifndef CMS_WORLD2D_PRESETS_H
#define CMS_WORLD2D_PRESETS_H
#include "connected_mechanics_sim/world2d/world2d.h"
typedef struct CmsWorld2DPreset {
    const char *id, *label, *description;
    CmsWorld2DDefinition source;
    CmsWorld2DStepControls controls;
    const char *observation, *edit_hint;
} CmsWorld2DPreset;
size_t cms_world2d_preset_count(void);
const CmsWorld2DPreset *cms_world2d_preset_at(size_t);
const CmsWorld2DPreset *cms_world2d_preset_find(const char *id);
#endif
