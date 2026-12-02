#include "connected_mechanics_sim/render/mechanics_spring_geometry.h"

#include <math.h>
#include <string.h>

static CoreResult push_segment(
    ConnectedMechanicsSpringGeometry *geometry,
    CoreViewport3DVec3d point_a,
    CoreViewport3DVec3d point_b) {
    if (geometry->segment_count >= CONNECTED_MECHANICS_SPRING_SEGMENT_CAPACITY) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "spring geometry capacity"};
    }
    geometry->segments[geometry->segment_count++] =
        (ConnectedMechanicsSpringSegment){point_a, point_b};
    return core_result_ok();
}

CoreResult connected_mechanics_sim_spring_geometry_build(
    ConnectedMechanicsSpringGeometry *geometry,
    CoreViewport3DVec3d point_a,
    CoreViewport3DVec3d point_b,
    const ConnectedMechanicsMechanicsVisualStyle *style) {
    CoreViewport3DVec3d last;
    double dx;
    double dy;
    double length;
    double amplitude;
    double nx;
    double ny;
    uint32_t index;
    uint32_t segment_count;
    CoreResult result;

    if (geometry == NULL || style == NULL || style->spring_turn_count == 0u ||
        style->spring_samples_per_turn < 2u) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "spring geometry arguments"};
    }
    memset(geometry, 0, sizeof(*geometry));
    dx = point_b.x - point_a.x;
    dy = point_b.y - point_a.y;
    length = sqrt(dx * dx + dy * dy);
    if (length <= 1e-9) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "dynamic spring has zero length"};
    }
    if (length <= style->spring_compact_length) {
        geometry->compact = true;
        return push_segment(geometry, point_a, point_b);
    }
    nx = dx / length;
    ny = dy / length;
    /*
     * A rendered spring changes pitch along its own axis only. Once the span
     * is readable enough to draw coils, its lateral radius is a style property
     * rather than a function of endpoint separation.
     */
    amplitude = style->spring_amplitude;
    /* Curved springs need enough local segments for the existing Vulkan
       thick-stroke backend to read as one wire rather than a faceted zig-zag.
       Five fixed turns at twelve samples consume 60 of the 64 bounded slots. */
    segment_count = style->spring_turn_count *
        (style->spring_samples_per_turn < 12u ? 12u : style->spring_samples_per_turn);
    if (segment_count + 2u > CONNECTED_MECHANICS_SPRING_SEGMENT_CAPACITY) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "spring geometry sampling capacity"};
    }
    /* The first curve segment must start at the physical support endpoint.
       Leaving `last` uninitialized emits a stray line from arbitrary memory
       coordinates and makes the spring appear to miss its attachments. */
    last = point_a;
    for (index = 1u; index <= segment_count; ++index) {
        double t = (double)index / (double)segment_count;
        /* The coil occupies the complete physical span. Both endpoints remain
           on the spring axis, while the first and last segments immediately
           enter the visible coil instead of introducing straight lead wires. */
        double offset = sin(t * (double)style->spring_turn_count * 6.283185307179586) *
            amplitude;
        CoreViewport3DVec3d next = {
            point_a.x + dx * t - ny * offset,
            point_a.y + dy * t + nx * offset, 0.0};
        result = push_segment(geometry, last, next);
        if (result.code != CORE_OK) return result;
        last = next;
    }
    return core_result_ok();
}
