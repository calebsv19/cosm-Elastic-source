#include "connected_mechanics_sim/render/mechanics_measurement_layout.h"

#include "connected_mechanics_sim/render/render_types.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>
#include <string.h>

static bool project_point(
    KitRenderVec2 *out,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    CoreViewport3DVec3d point) {
    double x;
    double y;
    double depth;
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, point,
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
        return false;
    }
    (void)depth;
    *out = (KitRenderVec2){(float)x, (float)y};
    return true;
}

static KitRenderVec2 scaled_vector_end(
    KitRenderVec2 origin,
    float x,
    float y,
    float pixels_per_newton) {
    const float magnitude = sqrtf(x * x + y * y);
    float display_length;
    if (magnitude < 0.001f) return origin;
    display_length = magnitude * pixels_per_newton;
    if (display_length < 18.0f) display_length = 18.0f;
    if (display_length > 56.0f) display_length = 56.0f;
    return (KitRenderVec2){origin.x + x / magnitude * display_length,
                           origin.y + y / magnitude * display_length};
}

static CoreResult build_spring_layout(
    ConnectedMechanicsSpringMeasurementLayout *spring,
    const ConnectedMechanicsSpringMeasurement *measurement,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    float detail_bottom,
    bool detail_visible) {
    const float rail_gap = 30.0f;
    const float row_step = 20.0f;
    float dx;
    float dy;
    float length;
    float nx;
    float ny;
    float mid_x;
    float rail_x;
    float rail_top;
    size_t row;
    if (!project_point(&spring->endpoint_a, snapshot, pane, measurement->point_a) ||
        !project_point(&spring->endpoint_b, snapshot, pane, measurement->point_b) ||
        !project_point(&spring->force_origin, snapshot, pane, measurement->force_point)) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement projection"};
    }
    dx = spring->endpoint_b.x - spring->endpoint_a.x;
    dy = spring->endpoint_b.y - spring->endpoint_a.y;
    length = sqrtf(dx * dx + dy * dy);
    if (length < 8.0f) return core_result_ok();
    nx = -dy / length;
    ny = dx / length;
    mid_x = (spring->endpoint_a.x + spring->endpoint_b.x) * 0.5f;
    if (mid_x < pane->rect.x + pane->rect.width * 0.5f) {
        if (nx < 0.0f) { nx = -nx; ny = -ny; }
    } else if (nx > 0.0f) {
        nx = -nx;
        ny = -ny;
    }
    rail_x = mid_x + nx * rail_gap;
    if (rail_x > pane->rect.x + pane->rect.width - 190.0f || rail_x < pane->rect.x + 16.0f) {
        nx = -nx;
        ny = -ny;
    }
    spring->dimension_a = (KitRenderVec2){spring->endpoint_a.x + nx * rail_gap,
                                           spring->endpoint_a.y + ny * rail_gap};
    spring->dimension_b = (KitRenderVec2){spring->endpoint_b.x + nx * rail_gap,
                                           spring->endpoint_b.y + ny * rail_gap};
    spring->initial_a = spring->dimension_a;
    spring->initial_b = measurement->length_m > 1e-9
        ? (KitRenderVec2){
            spring->dimension_a.x + dx / length *
                (float)(measurement->authored_length_m / measurement->length_m) * length,
            spring->dimension_a.y + dy / length *
                (float)(measurement->authored_length_m / measurement->length_m) * length}
        : spring->dimension_a;
    rail_top = detail_visible
        ? fminf(spring->dimension_a.y, spring->dimension_b.y) + 4.0f
        : (spring->dimension_a.y + spring->dimension_b.y) * 0.5f - row_step * 0.5f;
    if (rail_top < pane->rect.y + snapshot->pane_style.header_height + 42.0f) {
        rail_top = pane->rect.y + snapshot->pane_style.header_height + 42.0f;
    }
    if (rail_top + row_step * 4.0f > detail_bottom - 8.0f) {
        rail_top = detail_bottom - 8.0f - row_step * 4.0f;
    }
    /* The renderer owns final text-width measurement. Keep this layout anchor
       beside the rail; render lowering right-aligns left-side text from the
       measured width so its final glyph remains a fixed gap from the rail. */
    spring->rail_anchor = (KitRenderVec2){spring->dimension_a.x + nx * 10.0f, rail_top};
    for (row = 0u; row < 4u; ++row) {
        spring->rail_rows[row] = (KitRenderVec2){spring->rail_anchor.x,
            spring->rail_anchor.y + (float)row * row_step};
    }
    spring->spring_force_end = scaled_vector_end(
        spring->force_origin, (float)measurement->spring_force_x_n,
        (float)-measurement->spring_force_y_n, 4.0f);
    spring->damping_force_visible = fabs(measurement->damping_force_n) > 0.01;
    spring->damping_force_end = scaled_vector_end(
        spring->force_origin, (float)measurement->damping_force_x_n,
        (float)-measurement->damping_force_y_n, 4.0f);
    spring->gravity_force_visible = fabs(measurement->gravity_force_y_n) > 0.01;
    spring->gravity_force_end = scaled_vector_end(
        spring->force_origin, 0.0f, (float)-measurement->gravity_force_y_n, 4.0f);
    spring->visible = true;
    return core_result_ok();
}

static void reserve_spring_clearance(
    ConnectedMechanicsAnnotationLayout *annotation_layout,
    const ConnectedMechanicsSpringMeasurementLayout *spring) {
    const float radius = 20.0f;
    if (!spring->visible) return;
    (void)connected_mechanics_sim_mechanics_annotation_layout_reserve(
        annotation_layout, (KitRenderRect){spring->endpoint_a.x - radius,
            spring->endpoint_a.y - radius, radius * 2.0f, radius * 2.0f},
        CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION);
    (void)connected_mechanics_sim_mechanics_annotation_layout_reserve(
        annotation_layout, (KitRenderRect){spring->endpoint_b.x - radius,
            spring->endpoint_b.y - radius, radius * 2.0f, radius * 2.0f},
        CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION);
}

static CoreResult build_mass_layout(
    ConnectedMechanicsMassMeasurementLayout *mass,
    const ConnectedMechanicsMassMeasurement *measurement,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    if (!project_point(&mass->force_origin, snapshot, pane, measurement->point)) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement mass projection"};
    }
    mass->connector_force_end = scaled_vector_end(mass->force_origin,
        (float)measurement->connector_force_x_n,
        (float)-measurement->connector_force_y_n, 4.0f);
    mass->gravity_force_end = scaled_vector_end(mass->force_origin, 0.0f,
        (float)-measurement->gravity_force_y_n, 4.0f);
    mass->net_force_end = scaled_vector_end(mass->force_origin,
        (float)measurement->net_force_x_n, (float)-measurement->net_force_y_n, 4.0f);
    mass->visible = true;
    return core_result_ok();
}

static void place_rail_labels(
    ConnectedMechanicsAnnotationLayout *annotation_layout,
    ConnectedMechanicsSpringMeasurementLayout *spring,
    const CorePaneLeafRect *pane,
    bool detail_visible,
    ConnectedMechanicsAnnotationPriority priority) {
    const size_t row_count = detail_visible ? 4u : 1u;
    const KitRenderRect preferred = {spring->rail_anchor.x, spring->rail_anchor.y,
        detail_visible ? 176.0f : 150.0f, (float)row_count * 20.0f};
    const KitRenderRect viewport = {pane->rect.x + 8.0f,
        pane->rect.y + 34.0f, pane->rect.width - 16.0f, pane->rect.height - 166.0f};
    KitRenderRect placed;
    size_t row;
    if (!spring->visible || !connected_mechanics_sim_mechanics_annotation_layout_place(
            annotation_layout, preferred, viewport, priority, &placed)) {
        return;
    }
    /* Keep the X anchor tied to the physical dimension rail. The generic
       allocator may move this annotation vertically, but must not create a
       horizontal gap between a dimension label and its rail. */
    spring->rail_anchor.y = placed.y;
    for (row = 0u; row < 4u; ++row) {
        spring->rail_rows[row] = (KitRenderVec2){spring->rail_anchor.x,
            placed.y + (float)row * 20.0f};
    }
}

CoreResult connected_mechanics_sim_mechanics_measurement_layout_build(
    ConnectedMechanicsMeasurementLayout *layout,
    const ConnectedMechanicsMeasurementFrame *measurement_frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    const float inset = 16.0f;
    ConnectedMechanicsAnnotationLayout annotation_layout;
    size_t index;
    if (layout == NULL || measurement_frame == NULL || snapshot == NULL || pane == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement layout arguments"};
    }
    memset(layout, 0, sizeof(*layout));
    if (!measurement_frame->dynamic_visible) return core_result_ok();
    layout->visible = true;
    layout->summary_anchor = (KitRenderVec2){
        pane->rect.x + inset, pane->rect.y + pane->rect.height - 20.0f};
    layout->force_key_rows[0] = (KitRenderVec2){
        pane->rect.x + inset, pane->rect.y + pane->rect.height - 42.0f};
    layout->force_key_rows[1] = (KitRenderVec2){
        pane->rect.x + inset + 92.0f, pane->rect.y + pane->rect.height - 42.0f};
    layout->force_key_rows[2] = (KitRenderVec2){
        pane->rect.x + inset + 190.0f, pane->rect.y + pane->rect.height - 42.0f};
    bool compact_hud = pane->rect.width < 320.0f;
    if (compact_hud) {
        for (index = 0u; index < 3u; ++index)
            layout->force_key_rows[index] = (KitRenderVec2){pane->rect.x + inset,
                pane->rect.y + pane->rect.height - 86.0f + (float)index * 22.0f};
    }
    layout->equation_strip = (KitRenderRect){
        pane->rect.x + inset, pane->rect.y + pane->rect.height - 118.0f,
        pane->rect.width - inset * 2.0f, 64.0f};
    layout->equation_rows[0] = (KitRenderVec2){layout->equation_strip.x + 8.0f,
                                                 layout->equation_strip.y + 10.0f};
    layout->equation_rows[1] = (KitRenderVec2){layout->equation_strip.x + 8.0f,
                                                 layout->equation_strip.y + 30.0f};
    layout->equation_rows[2] = (KitRenderVec2){layout->equation_strip.x + 8.0f,
                                                 layout->equation_strip.y + 50.0f};
    layout->equation_rows[3] = (KitRenderVec2){layout->equation_strip.x + 8.0f,
                                                 layout->equation_strip.y + 70.0f};
    layout->equation_strip.height = 84.0f;
    layout->equation_strip.y = pane->rect.y + pane->rect.height - (compact_hud ? 182.0f : 138.0f);
    for (index = 0u; index < 4u; ++index) {
        layout->equation_rows[index].y = layout->equation_strip.y + 10.0f + (float)index * 20.0f;
    }
    connected_mechanics_sim_mechanics_annotation_layout_init(&annotation_layout);
    (void)connected_mechanics_sim_mechanics_annotation_layout_reserve(
        &annotation_layout, layout->equation_strip, CONNECTED_MECHANICS_ANNOTATION_PRIORITY_HUD);
    (void)connected_mechanics_sim_mechanics_annotation_layout_reserve(
        &annotation_layout,
        (KitRenderRect){pane->rect.x, pane->rect.y + pane->rect.height - (compact_hud ? 98.0f : 54.0f),
                        pane->rect.width, compact_hud ? 98.0f : 54.0f},
        CONNECTED_MECHANICS_ANNOTATION_PRIORITY_HUD);
    layout->mass_detail_visible = measurement_frame->mass_detail_visible;
    layout->summary_spring_count = measurement_frame->summary_spring_count;
    for (index = 0u; index < layout->summary_spring_count; ++index) {
        if (!measurement_frame->summary_springs[index].summary_visible) continue;
        CoreResult result = build_spring_layout(&layout->summary_springs[index],
            &measurement_frame->summary_springs[index], snapshot, pane,
            layout->equation_strip.y, false);
        if (result.code != CORE_OK) return result;
    }
    if (measurement_frame->has_selected_spring) {
        CoreResult result = build_spring_layout(&layout->selected_spring,
            &measurement_frame->selected_spring, snapshot, pane, layout->equation_strip.y, true);
        if (result.code != CORE_OK) return result;
        layout->equation_visible = measurement_frame->spring_detail_visible &&
            measurement_frame->selected_spring.supports_complete_net_force;
        place_rail_labels(&annotation_layout, &layout->selected_spring, pane, true,
            CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION);
    }
    if (measurement_frame->has_selected_mass) {
        CoreResult result = build_mass_layout(&layout->selected_mass,
            &measurement_frame->selected_mass, snapshot, pane);
        if (result.code != CORE_OK) return result;
    }
    for (index = 0u; index < layout->summary_spring_count; ++index) {
        reserve_spring_clearance(&annotation_layout, &layout->summary_springs[index]);
    }
    reserve_spring_clearance(&annotation_layout, &layout->selected_spring);
    if (layout->selected_mass.visible) {
        const float radius = 22.0f;
        (void)connected_mechanics_sim_mechanics_annotation_layout_reserve(
            &annotation_layout, (KitRenderRect){layout->selected_mass.force_origin.x - radius,
                layout->selected_mass.force_origin.y - radius, radius * 2.0f, radius * 2.0f},
            CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION);
    }
    for (index = 0u; index < layout->summary_spring_count; ++index) {
        place_rail_labels(&annotation_layout, &layout->summary_springs[index], pane, false,
            CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SUMMARY);
    }
    return core_result_ok();
}
