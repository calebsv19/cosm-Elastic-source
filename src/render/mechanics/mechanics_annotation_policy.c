#include "connected_mechanics_sim/render/mechanics_annotation_policy.h"

#include "connected_mechanics_sim/render/render_types.h"

#include <string.h>

void connected_mechanics_sim_mechanics_annotation_policy_build(
    ConnectedMechanicsAnnotationPolicy *policy,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    const size_t summary_limit = 4u;
    size_t index;
    if (policy == NULL) return;
    memset(policy, 0, sizeof(*policy));
    if (facts == NULL || records == NULL || snapshot == NULL || !facts->dynamic_visible) return;
    if (snapshot->dynamic_selected_connector_index < facts->connector_count) {
        policy->has_selected_connector = true;
        policy->selected_connector_index = snapshot->dynamic_selected_connector_index;
    }
    if (snapshot->dynamic_selected_node_index < snapshot->dynamic_assembly.node_count &&
        !snapshot->dynamic_assembly.nodes[snapshot->dynamic_selected_node_index].fixed) {
        policy->has_selected_mass = true;
        policy->selected_mass_index = snapshot->dynamic_selected_node_index;
    }
    for (index = 0u; index < records->relation_count &&
         policy->visible_summary_relation_count < summary_limit; ++index) {
        const ConnectedMechanicsRelationAnnotationRecord *relation = &records->relations[index];
        if (policy->has_selected_mass &&
            (relation->node_a_index == policy->selected_mass_index ||
             relation->node_b_index == policy->selected_mass_index)) {
            continue;
        }
        policy->summary_relation_visible[relation->connector_index] = true;
        policy->visible_summary_relation_count += 1u;
    }
}
