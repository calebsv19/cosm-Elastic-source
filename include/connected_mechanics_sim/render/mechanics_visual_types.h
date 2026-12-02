#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_TYPES_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_VISUAL_TYPES_H

#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"
#include "kit_render.h"

#define CONNECTED_MECHANICS_MECHANICS_VISUAL_CAPACITY \
    (CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY + CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY + \
     CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY + CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY + \
     CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY + CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY + \
     CONNECTED_MECHANICS_RIGID_BODY_CAPACITY + CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY * 3u + 24u)

typedef enum ConnectedMechanicsVisualKind {
    CONNECTED_MECHANICS_VISUAL_TRAIL_SEGMENT = 0,
    CONNECTED_MECHANICS_VISUAL_SPRING_DAMPER = 1,
    CONNECTED_MECHANICS_VISUAL_NODE = 2,
    CONNECTED_MECHANICS_VISUAL_LOAD = 3,
    CONNECTED_MECHANICS_VISUAL_STRAND_SEGMENT = 4,
    CONNECTED_MECHANICS_VISUAL_CLOTH_EDGE = 5,
    CONNECTED_MECHANICS_VISUAL_STATIC_BOX = 6,
    CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE = 7,
    CONNECTED_MECHANICS_VISUAL_RIGID_CIRCLE = 8,
    CONNECTED_MECHANICS_VISUAL_RIGID_BOX = 9,
    CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT = 10,
    CONNECTED_MECHANICS_VISUAL_PULLEY_WHEEL = 11,
    CONNECTED_MECHANICS_VISUAL_PULLEY_SPAN = 12,
    CONNECTED_MECHANICS_VISUAL_BOUNDARY_CAPSULE = 13
} ConnectedMechanicsVisualKind;

typedef struct ConnectedMechanicsVisualDescriptor {
    ConnectedMechanicsVisualKind kind;
    uint32_t source_index;
    CoreViewport3DVec3d point_a;
    CoreViewport3DVec3d point_b;
    float thickness;
    float radius;
    KitRenderColor color;
    double angle_rad;
} ConnectedMechanicsVisualDescriptor;

typedef struct ConnectedMechanicsMechanicsVisualFrame {
    ConnectedMechanicsVisualDescriptor descriptors[
        CONNECTED_MECHANICS_MECHANICS_VISUAL_CAPACITY];
    size_t descriptor_count;
    /* Render-backend-owned texture identity; zero selects procedural fallback. */
    uint64_t mass_material_texture_id;
} ConnectedMechanicsMechanicsVisualFrame;

#endif
