#include "connected_mechanics_sim/render/mechanics_measurement_focus.h"

#include "connected_mechanics_sim/render/render_types.h"

#include <string.h>

void connected_mechanics_sim_mechanics_measurement_focus_build(
    ConnectedMechanicsMeasurementFocus *focus,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    if (focus == NULL) return;
    memset(focus, 0, sizeof(*focus));
    if (snapshot == NULL || !snapshot->dynamic_published || snapshot->dynamic_edit_mode) return;
    if (snapshot->dynamic_selected_connector_index < snapshot->dynamic_assembly.connector_count) {
        focus->has_connector = true;
        focus->explicit_selection = true;
        focus->connector_index = snapshot->dynamic_selected_connector_index;
    } else if (snapshot->dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR &&
               snapshot->dynamic_hover.index < snapshot->dynamic_assembly.connector_count) {
        focus->has_connector = true;
        focus->connector_index = snapshot->dynamic_hover.index;
    } else if (snapshot->dynamic_assembly.connector_count == 1u) {
        focus->has_connector = true;
        focus->connector_index = 0u;
    }
}
