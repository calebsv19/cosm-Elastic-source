#include "connected_mechanics_sim/render/mechanics_annotation_records.h"

#include "connected_mechanics_sim/render/render_types.h"

#include <string.h>

static size_t incident_relation_count(
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    uint32_t node_index) {
    size_t fact_index;
    size_t count = 0u;
    for (fact_index = 0u; fact_index < facts->connector_count; ++fact_index) {
        const ConnectedMechanicsSpringDamper *connector =
            &snapshot->dynamic_assembly.connectors[facts->connector_indices[fact_index]];
        if (connector->node_a_index == node_index || connector->node_b_index == node_index) {
            count += 1u;
        }
    }
    return count;
}

CoreResult connected_mechanics_sim_mechanics_annotation_records_build(
    ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    size_t index;
    if (records == NULL || facts == NULL || snapshot == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "annotation record arguments"};
    }
    memset(records, 0, sizeof(*records));
    if (!facts->dynamic_visible) return core_result_ok();
    for (index = 0u; index < facts->movable_mass_count; ++index) {
        const uint32_t node_index = facts->movable_mass_indices[index];
        const ConnectedMechanicsRuntimeNodeState *runtime =
            &snapshot->dynamic_runtime.nodes[node_index];
        records->bodies[records->body_count++] = (ConnectedMechanicsBodyAnnotationRecord){
            node_index, {runtime->position_x_m, runtime->position_y_m, 0.0},
            incident_relation_count(facts, snapshot, node_index)};
    }
    for (index = 0u; index < facts->connector_count; ++index) {
        const uint32_t connector_index = facts->connector_indices[index];
        const ConnectedMechanicsSpringDamper *connector =
            &snapshot->dynamic_assembly.connectors[connector_index];
        records->relations[records->relation_count++] =
            (ConnectedMechanicsRelationAnnotationRecord){connector_index,
                connector->node_a_index, connector->node_b_index};
    }
    return core_result_ok();
}
