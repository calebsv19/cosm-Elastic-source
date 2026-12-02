#include "connected_mechanics_sim/render/mechanics_annotation_facts.h"

#include "connected_mechanics_sim/render/render_types.h"

#include <string.h>

CoreResult connected_mechanics_sim_mechanics_annotation_facts_build(
    ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    size_t index;
    if (facts == NULL || snapshot == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "annotation fact arguments"};
    }
    memset(facts, 0, sizeof(*facts));
    if (!snapshot->dynamic_published || snapshot->dynamic_edit_mode) return core_result_ok();
    if (snapshot->dynamic_assembly.connector_count >
            CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY ||
        snapshot->dynamic_assembly.node_count > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "annotation fact capacity"};
    }
    facts->dynamic_visible = true;
    for (index = 0u; index < snapshot->dynamic_assembly.connector_count; ++index) {
        facts->connector_indices[facts->connector_count++] = (uint32_t)index;
    }
    for (index = 0u; index < snapshot->dynamic_assembly.node_count; ++index) {
        if (!snapshot->dynamic_assembly.nodes[index].fixed) {
            facts->movable_mass_indices[facts->movable_mass_count++] = (uint32_t)index;
        }
    }
    return core_result_ok();
}
