#ifndef CONNECTED_MECHANICS_SIM_VIEWPORT_TYPES_H
#define CONNECTED_MECHANICS_SIM_VIEWPORT_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core_screen_pick.h"
#include "core_viewport2d.h"
#include "core_viewport3d.h"
#include "kit_viewport3d.h"

#define CONNECTED_MECHANICS_REFERENCE_NODE_COUNT 5u
#define CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT 7u
#define CONNECTED_MECHANICS_PICK_CANDIDATE_CAPACITY \
    (CONNECTED_MECHANICS_REFERENCE_NODE_COUNT + CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT)

typedef struct ConnectedMechanicsReferenceMember {
    uint32_t node_a;
    uint32_t node_b;
} ConnectedMechanicsReferenceMember;

typedef struct ConnectedMechanicsViewportSnapshot {
    CoreViewport3DState camera;
    CoreViewport3DVec3d nodes[CONNECTED_MECHANICS_REFERENCE_NODE_COUNT];
    ConnectedMechanicsReferenceMember members[CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT];
    uint64_t hovered_key;
    uint64_t selected_key;
    double device_scale;
    bool inspection_3d_active;
} ConnectedMechanicsViewportSnapshot;

typedef struct ConnectedMechanicsViewportState {
    /* The 2D mechanics plane owns its pan/zoom state through core_viewport2d.
     * `camera` remains the resolved front-plane compatibility projection used
     * by the existing RS1/pick adapters. */
    CoreViewport2D mechanics_2d;
    CoreViewport2D mechanics_2d_reset;
    CoreViewport3DState camera;
    CoreViewport3DState inspection_camera;
    CoreViewport3DState reset_camera;
    CoreViewport3DVec3d nodes[CONNECTED_MECHANICS_REFERENCE_NODE_COUNT];
    ConnectedMechanicsReferenceMember members[CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT];
    CoreScreenPickCandidate pick_candidates[CONNECTED_MECHANICS_PICK_CANDIDATE_CAPACITY];
    CoreScreenPickIndex pick_index;
    KitViewport3dOutlinePalette outline_palette;
    uint64_t hovered_key;
    uint64_t selected_key;
    uint64_t projection_revision;
    double device_scale;
    double drag_x;
    double drag_y;
    bool drag_active;
    bool drag_orbit;
    bool inspection_3d_active;
    bool initialized;
} ConnectedMechanicsViewportState;

#endif
