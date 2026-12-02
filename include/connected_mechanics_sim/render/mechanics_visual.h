#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_H

#include "connected_mechanics_sim/render/render_types.h"
#include "connected_mechanics_sim/render/mechanics_visual_types.h"

CoreResult connected_mechanics_sim_mechanics_visual_build(
    ConnectedMechanicsMechanicsVisualFrame *visual_frame,
    const ConnectedMechanicsFrameSnapshot *snapshot);
CoreResult connected_mechanics_sim_mechanics_visual_lower_dynamic(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsMechanicsVisualFrame *visual_frame);

#endif
