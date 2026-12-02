#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_POLICY_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#include "connected_mechanics_sim/render/mechanics_annotation_facts.h"
#include "connected_mechanics_sim/render/mechanics_annotation_records.h"

typedef struct ConnectedMechanicsFrameSnapshot ConnectedMechanicsFrameSnapshot;

/* Presentation policy is intentionally separate from the fact inventory:
   summary annotations are always present, selection only promotes one subject
   into detailed inspection. */
typedef struct ConnectedMechanicsAnnotationPolicy {
    bool has_selected_connector;
    uint32_t selected_connector_index;
    bool has_selected_mass;
    uint32_t selected_mass_index;
    /* Calm relation summaries are capped in dense scenes. Explicit selection
       remains inspectable even when its normal summary is culled. */
    bool summary_relation_visible[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    size_t visible_summary_relation_count;
} ConnectedMechanicsAnnotationPolicy;

void connected_mechanics_sim_mechanics_annotation_policy_build(
    ConnectedMechanicsAnnotationPolicy *policy,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsFrameSnapshot *snapshot);

#endif
