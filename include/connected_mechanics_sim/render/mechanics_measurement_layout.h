#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENT_LAYOUT_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENT_LAYOUT_H

#include <stdbool.h>

#include "connected_mechanics_sim/render/mechanics_annotation_layout.h"
#include "connected_mechanics_sim/render/mechanics_measurements.h"
#include "core_pane.h"
#include "kit_render.h"

typedef struct ConnectedMechanicsSpringMeasurementLayout {
    bool visible;
    KitRenderVec2 endpoint_a;
    KitRenderVec2 endpoint_b;
    KitRenderVec2 dimension_a;
    KitRenderVec2 dimension_b;
    KitRenderVec2 initial_a;
    KitRenderVec2 initial_b;
    KitRenderVec2 rail_anchor;
    KitRenderVec2 rail_rows[4];
    KitRenderVec2 force_origin;
    KitRenderVec2 spring_force_end;
    KitRenderVec2 damping_force_end;
    KitRenderVec2 gravity_force_end;
    bool damping_force_visible;
    bool gravity_force_visible;
} ConnectedMechanicsSpringMeasurementLayout;

typedef struct ConnectedMechanicsMassMeasurementLayout {
    bool visible;
    KitRenderVec2 force_origin;
    KitRenderVec2 connector_force_end;
    KitRenderVec2 gravity_force_end;
    KitRenderVec2 net_force_end;
} ConnectedMechanicsMassMeasurementLayout;

typedef struct ConnectedMechanicsMeasurementLayout {
    bool visible;
    KitRenderVec2 summary_anchor;
    KitRenderVec2 force_key_rows[3];
    KitRenderRect equation_strip;
    KitRenderVec2 equation_rows[4];
    bool equation_visible;
    bool mass_detail_visible;
    size_t summary_spring_count;
    ConnectedMechanicsSpringMeasurementLayout
        summary_springs[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsSpringMeasurementLayout selected_spring;
    ConnectedMechanicsMassMeasurementLayout selected_mass;
} ConnectedMechanicsMeasurementLayout;

CoreResult connected_mechanics_sim_mechanics_measurement_layout_build(
    ConnectedMechanicsMeasurementLayout *layout,
    const ConnectedMechanicsMeasurementFrame *measurement_frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane);

#endif
