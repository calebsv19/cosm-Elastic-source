#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SPRING_GEOMETRY_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SPRING_GEOMETRY_H

#include <stdbool.h>
#include <stddef.h>

#include "connected_mechanics_sim/render/mechanics_visual_style.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"

#define CONNECTED_MECHANICS_SPRING_SEGMENT_CAPACITY 64u

typedef struct ConnectedMechanicsSpringSegment {
    CoreViewport3DVec3d point_a;
    CoreViewport3DVec3d point_b;
} ConnectedMechanicsSpringSegment;

typedef struct ConnectedMechanicsSpringGeometry {
    ConnectedMechanicsSpringSegment segments[CONNECTED_MECHANICS_SPRING_SEGMENT_CAPACITY];
    size_t segment_count;
    bool compact;
} ConnectedMechanicsSpringGeometry;

CoreResult connected_mechanics_sim_spring_geometry_build(
    ConnectedMechanicsSpringGeometry *geometry,
    CoreViewport3DVec3d point_a,
    CoreViewport3DVec3d point_b,
    const ConnectedMechanicsMechanicsVisualStyle *style);

#endif
