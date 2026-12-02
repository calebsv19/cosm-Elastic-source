#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_STYLE_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_STYLE_H

#include <stdint.h>

#include "kit_render.h"

typedef enum ConnectedMechanicsMechanicsVisualStyleId {
    CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT = 0,
    CONNECTED_MECHANICS_MECHANICS_STYLE_SUPPORT_FIXED = 1,
    CONNECTED_MECHANICS_MECHANICS_STYLE_MASS_DEFAULT = 2,
    CONNECTED_MECHANICS_MECHANICS_STYLE_LOAD_FORCE = 3,
    CONNECTED_MECHANICS_MECHANICS_STYLE_RIGID_BODY = 4,
    CONNECTED_MECHANICS_MECHANICS_STYLE_PULLEY = 5,
    CONNECTED_MECHANICS_MECHANICS_STYLE_COUNT = 6
} ConnectedMechanicsMechanicsVisualStyleId;

typedef struct ConnectedMechanicsMechanicsVisualStyle {
    ConnectedMechanicsMechanicsVisualStyleId id;
    KitRenderColor primary;
    KitRenderColor outline;
    KitRenderColor accent;
    float line_thickness;
    float outline_extra;
    uint32_t spring_turn_count;
    uint32_t spring_samples_per_turn;
    double spring_compact_length;
    double spring_lead_max_length;
    double spring_amplitude;
} ConnectedMechanicsMechanicsVisualStyle;

const ConnectedMechanicsMechanicsVisualStyle *
connected_mechanics_sim_mechanics_visual_style(
    ConnectedMechanicsMechanicsVisualStyleId id);

#endif
