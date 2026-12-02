#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_FACTS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_FACTS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "core_base.h"

typedef struct ConnectedMechanicsFrameSnapshot ConnectedMechanicsFrameSnapshot;

/* Immutable render-frame inventory. It states what exists in the scene, not
   how it should be displayed or what the mechanics solver should compute. */
typedef struct ConnectedMechanicsAnnotationFacts {
    bool dynamic_visible;
    size_t connector_count;
    uint32_t connector_indices[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    size_t movable_mass_count;
    uint32_t movable_mass_indices[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
} ConnectedMechanicsAnnotationFacts;

CoreResult connected_mechanics_sim_mechanics_annotation_facts_build(
    ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot);

#endif
