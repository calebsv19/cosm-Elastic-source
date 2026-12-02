#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENT_FOCUS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENT_FOCUS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct ConnectedMechanicsFrameSnapshot ConnectedMechanicsFrameSnapshot;

typedef struct ConnectedMechanicsMeasurementFocus {
    bool has_connector;
    bool explicit_selection;
    uint32_t connector_index;
} ConnectedMechanicsMeasurementFocus;

/* Chooses a presentation focus without changing workspace selection. */
void connected_mechanics_sim_mechanics_measurement_focus_build(
    ConnectedMechanicsMeasurementFocus *focus,
    const ConnectedMechanicsFrameSnapshot *snapshot);

#endif
