#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_RECORDS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_RECORDS_H

#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/render/mechanics_annotation_facts.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"

typedef struct ConnectedMechanicsFrameSnapshot ConnectedMechanicsFrameSnapshot;

/* Typed, immutable annotation subjects. These records express graph identity
   only; measured forces and screen placement remain downstream concerns. */
typedef struct ConnectedMechanicsBodyAnnotationRecord {
    uint32_t node_index;
    CoreViewport3DVec3d point;
    size_t incident_relation_count;
} ConnectedMechanicsBodyAnnotationRecord;

typedef struct ConnectedMechanicsRelationAnnotationRecord {
    uint32_t connector_index;
    uint32_t node_a_index;
    uint32_t node_b_index;
} ConnectedMechanicsRelationAnnotationRecord;

typedef struct ConnectedMechanicsAnnotationRecords {
    size_t body_count;
    ConnectedMechanicsBodyAnnotationRecord
        bodies[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    size_t relation_count;
    ConnectedMechanicsRelationAnnotationRecord
        relations[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
} ConnectedMechanicsAnnotationRecords;

CoreResult connected_mechanics_sim_mechanics_annotation_records_build(
    ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot);

#endif
