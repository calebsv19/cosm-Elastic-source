#include "connected_mechanics_sim/render/render_pipeline.h"

#include "connected_mechanics_sim/render/mechanics_measurement_layout.h"
#include "connected_mechanics_sim/render/mechanics_measurements.h"

#include <math.h>
#include <stdio.h>

static const KitRenderColor k_construction = {112u, 124u, 136u, 145u};
static const KitRenderColor k_reference = {142u, 150u, 158u, 90u};
static const KitRenderColor k_spring_force = {66u, 105u, 138u, 210u};
static const KitRenderColor k_gravity_force = {174u, 81u, 72u, 210u};

static CoreResult draw_line_color(
    KitRenderFrame *frame, KitRenderVec2 a, KitRenderVec2 b,
    float thickness, KitRenderColor color) {
    KitRenderLineCommand line = {a, b, thickness, color, kit_render_identity_transform()};
    return kit_render_push_line(frame, &line);
}

static CoreResult draw_text(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    KitRenderVec2 position, const char *value) {
    char *text = connected_mechanics_sim_render_store_frame_text(pipeline, value);
    KitRenderTextCommand command;
    if (text == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "measurement text capacity"};
    command = (KitRenderTextCommand){position, text, CORE_FONT_ROLE_UI_MEDIUM,
        /* The mechanics viewport is intentionally light; use the dark surface
           token so engineering annotations remain readable independently of the
           shell's dark-theme text tokens. */
        CORE_FONT_TEXT_SIZE_PARAGRAPH, CORE_THEME_COLOR_SURFACE_0,
        kit_render_identity_transform()};
    return kit_render_push_text(frame, &command);
}

static CoreResult draw_bounded_text(ConnectedMechanicsRenderPipelineState *p, KitRenderFrame *frame,
    KitRenderVec2 origin, float width, const char *value) {
    KitUiContext measured = p->derive_ui;
    if (p->vulkan_attached) measured.render_ctx = &p->vulkan_context;
    const CoreFontTextSizeTier tiers[] = {CORE_FONT_TEXT_SIZE_PARAGRAPH, CORE_FONT_TEXT_SIZE_CAPTION};
    char fitted[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH]; KitUiTextFitResult fit;
    CoreResult result = kit_ui_fit_text_to_rect(&measured, value, CORE_FONT_ROLE_UI_MEDIUM,
        tiers, 2u, width, 24.0f, fitted, sizeof(fitted), &fit);
    if (result.code != CORE_OK) return result;
    char *text = connected_mechanics_sim_render_store_frame_text(p, fitted);
    if (!text) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"HUD fit text"};
    KitRenderTextCommand command = {origin,text,CORE_FONT_ROLE_UI_MEDIUM,fit.text_tier,
        CORE_THEME_COLOR_SURFACE_0,kit_render_identity_transform()};
    return kit_render_push_text(frame,&command);
}

static KitRenderVec2 dimension_label_origin(
    const ConnectedMechanicsRenderPipelineState *pipeline,
    const ConnectedMechanicsSpringMeasurementLayout *layout,
    KitRenderVec2 origin,
    const char *text) {
    const float label_gap = 10.0f;
    const float rail_x = (layout->dimension_a.x + layout->dimension_b.x) * 0.5f;
    const float spring_x = (layout->endpoint_a.x + layout->endpoint_b.x) * 0.5f;
    KitRenderTextMetrics metrics;

    if (pipeline == NULL || layout == NULL || text == NULL) return origin;
    KitRenderContext *measured = pipeline->vulkan_attached ?
        (KitRenderContext *)&pipeline->vulkan_context : (KitRenderContext *)&pipeline->derive_context;
    if (kit_render_measure_text(measured, CORE_FONT_ROLE_UI_MEDIUM,
            CORE_FONT_TEXT_SIZE_PARAGRAPH, text, &metrics).code == CORE_OK &&
        isfinite(metrics.width_px) && metrics.width_px >= 0.0f) {
        if (rail_x < spring_x) origin.x = rail_x - label_gap - metrics.width_px;
        for (uint32_t i = 0u; i < pipeline->snapshot.pane_count; ++i) {
            const CorePaneLeafRect *pane = &pipeline->snapshot.panes[i];
            if (pane->id == CONNECTED_MECHANICS_PANE_CENTER && pane->rect.width < 320.0f)
                origin.x = fmaxf(pane->rect.x + 12.0f,
                    fminf(origin.x, pane->rect.x + pane->rect.width - metrics.width_px - 12.0f));
        }
    }
    return origin;
}

static CoreResult draw_arrow(
    KitRenderFrame *frame, KitRenderVec2 origin, KitRenderVec2 end, KitRenderColor color) {
    float dx = end.x - origin.x;
    float dy = end.y - origin.y;
    float length = sqrtf(dx * dx + dy * dy);
    float nx;
    float ny;
    CoreResult result;
    if (length < 2.0f) return core_result_ok();
    dx /= length;
    dy /= length;
    nx = -dy;
    ny = dx;
    result = draw_line_color(frame, origin, end, 1.5f, color);
    if (result.code == CORE_OK) result = draw_line_color(
        frame, end, (KitRenderVec2){end.x - dx * 7.0f + nx * 4.0f,
                                     end.y - dy * 7.0f + ny * 4.0f}, 1.5f, color);
    if (result.code == CORE_OK) result = draw_line_color(
        frame, end, (KitRenderVec2){end.x - dx * 7.0f - nx * 4.0f,
                                     end.y - dy * 7.0f - ny * 4.0f}, 1.5f, color);
    return result;
}

static CoreResult draw_spring_dimension(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const ConnectedMechanicsSpringMeasurement *measurement,
    const ConnectedMechanicsSpringMeasurementLayout *layout,
    bool detail_visible) {
    const float tick_half_length = 4.0f;
    float dx;
    float dy;
    float length;
    float tx;
    float ty;
    char rows[4][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    CoreResult result;
    if (!layout->visible) return core_result_ok();
    dx = layout->dimension_b.x - layout->dimension_a.x;
    dy = layout->dimension_b.y - layout->dimension_a.y;
    length = sqrtf(dx * dx + dy * dy);
    if (length <= 1e-4f) return core_result_ok();
    tx = dx / length;
    ty = dy / length;
    result = draw_line_color(frame, layout->endpoint_a, layout->dimension_a, 1.0f, k_construction);
    if (result.code == CORE_OK) result = draw_line_color(frame, layout->endpoint_b, layout->dimension_b, 1.0f, k_construction);
    if (result.code == CORE_OK) result = draw_line_color(frame, layout->dimension_a, layout->dimension_b, 1.0f, k_construction);
    if (result.code == CORE_OK) result = draw_line_color(frame, layout->initial_a, layout->initial_b, 1.0f, k_reference);
    if (result.code == CORE_OK) result = draw_line_color(frame,
        (KitRenderVec2){layout->dimension_a.x - tx * tick_half_length, layout->dimension_a.y - ty * tick_half_length},
        (KitRenderVec2){layout->dimension_a.x + tx * tick_half_length, layout->dimension_a.y + ty * tick_half_length}, 1.0f, k_construction);
    if (result.code == CORE_OK) result = draw_line_color(frame,
        (KitRenderVec2){layout->dimension_b.x - tx * tick_half_length, layout->dimension_b.y - ty * tick_half_length},
        (KitRenderVec2){layout->dimension_b.x + tx * tick_half_length, layout->dimension_b.y + ty * tick_half_length}, 1.0f, k_construction);
    if (detail_visible) {
        (void)snprintf(rows[0], sizeof(rows[0]), "L0     %.3f m", measurement->rest_length_m);
        (void)snprintf(rows[1], sizeof(rows[1]), "L_init %.3f m", measurement->authored_length_m);
        (void)snprintf(rows[2], sizeof(rows[2]), "L_now  %.3f m", measurement->length_m);
        (void)snprintf(rows[3], sizeof(rows[3]), "dL     %+.1f mm", measurement->extension_m * 1000.0);
    } else {
        (void)snprintf(rows[0], sizeof(rows[0]), "dL  %+.1f mm", measurement->extension_m * 1000.0);
    }
    for (size_t index = 0u; result.code == CORE_OK && index < (detail_visible ? 4u : 1u); ++index) {
        const KitRenderVec2 label_origin = dimension_label_origin(
            pipeline, layout, layout->rail_rows[index], rows[index]);
        result = draw_text(pipeline, frame, label_origin, rows[index]);
    }
    return result;
}

static CoreResult draw_force_diagram(
    KitRenderFrame *frame, const ConnectedMechanicsSpringMeasurementLayout *layout) {
    CoreResult result = draw_arrow(frame, layout->force_origin, layout->spring_force_end, k_spring_force);
    if (result.code == CORE_OK && layout->gravity_force_visible) {
        result = draw_arrow(frame, layout->force_origin, layout->gravity_force_end, k_gravity_force);
    }
    return result;
}

static CoreResult draw_mass_force_diagram(
    KitRenderFrame *frame, const ConnectedMechanicsMassMeasurementLayout *layout) {
    CoreResult result;
    if (!layout->visible) return core_result_ok();
    result = draw_arrow(frame, layout->force_origin, layout->connector_force_end, k_spring_force);
    if (result.code == CORE_OK) {
        result = draw_arrow(frame, layout->force_origin, layout->gravity_force_end, k_gravity_force);
    }
    if (result.code == CORE_OK) {
        result = draw_arrow(frame, layout->force_origin, layout->net_force_end, k_construction);
    }
    return result;
}

static bool spring_touches_mass(
    const ConnectedMechanicsSpringMeasurement *measurement, uint32_t node_index) {
    return measurement->force_node_index == node_index ||
        measurement->connector_index == UINT32_MAX;
}

static CoreResult draw_force_key(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const ConnectedMechanicsMeasurementLayout *layout) {
    static const char *const labels[] = {"Spring", "Gravity", "Net"};
    CoreResult result = core_result_ok();
    for (size_t index = 0u; result.code == CORE_OK && index < 3u; ++index) {
        const KitRenderColor color = index == 0u ? k_spring_force :
            index == 1u ? k_gravity_force : k_construction;
        KitRenderVec2 row = layout->force_key_rows[index];
        result = draw_line_color(frame, (KitRenderVec2){row.x, row.y + 7.0f},
            (KitRenderVec2){row.x + 10.0f, row.y + 7.0f}, 1.5f, color);
        if (result.code == CORE_OK) {
            result = draw_text(pipeline, frame,
                (KitRenderVec2){row.x + 16.0f, row.y}, labels[index]);
        }
    }
    return result;
}

static CoreResult draw_equation_strip(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const ConnectedMechanicsSpringMeasurement *measurement,
    const ConnectedMechanicsMeasurementLayout *layout,
    const ConnectedMechanicsMassMeasurement *mass_measurement) {
    KitRenderRectCommand background = {layout->equation_strip, 0.0f, {224u, 229u, 233u, 205u},
        kit_render_identity_transform()};
    char lines[4][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    CoreResult result;
    if (!layout->equation_visible && !layout->mass_detail_visible) return core_result_ok();
    result = kit_render_push_rect(frame, &background);
    if (result.code != CORE_OK) return result;
    if (layout->mass_detail_visible && mass_measurement != NULL) {
        (void)snprintf(lines[0], sizeof(lines[0]), "m = %.3f kg", mass_measurement->mass_kg);
        (void)snprintf(lines[1], sizeof(lines[1]), "Fconn (%zu) = (%+.2f, %+.2f) N",
                       mass_measurement->incident_connector_count,
                       mass_measurement->connector_force_x_n, mass_measurement->connector_force_y_n);
        (void)snprintf(lines[2], sizeof(lines[2]), "Fg + Fext = (%+.2f, %+.2f) N",
                       mass_measurement->external_force_x_n,
                       mass_measurement->gravity_force_y_n + mass_measurement->external_force_y_n);
        (void)snprintf(lines[3], sizeof(lines[3]), "Fnet = (%+.2f, %+.2f) N",
                       mass_measurement->net_force_x_n, mass_measurement->net_force_y_n);
    } else {
        (void)snprintf(lines[0], sizeof(lines[0]), "L_now - L0 = %+.3f m", measurement->extension_m);
        (void)snprintf(lines[1], sizeof(lines[1]), "Fs = %.2f N/m * %+.3f m = %+.2f N",
                       measurement->stiffness_n_per_m, measurement->extension_m, measurement->spring_force_n);
        (void)snprintf(lines[2], sizeof(lines[2]), "F_net,y = Fs + Fd + Fg = %+.2f N",
                       measurement->displayed_net_force_y_n);
    }
    for (size_t index = 0u; result.code == CORE_OK &&
         index < (layout->mass_detail_visible ? 4u : 3u); ++index) {
        result = draw_bounded_text(pipeline, frame, layout->equation_rows[index], layout->equation_strip.width - 16.0f, lines[index]);
    }
    return result;
}

CoreResult connected_mechanics_sim_render_measurement_overlay(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    ConnectedMechanicsMeasurementFrame *measurements;
    ConnectedMechanicsMeasurementLayout *layout;
    const ConnectedMechanicsFrameSnapshot *snapshot;
    char summary[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    CoreResult result;
    if (pipeline == NULL || frame == NULL || pane == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement overlay arguments"};
    }
    snapshot = &pipeline->snapshot;
    measurements = &pipeline->measurements;
    layout = &pipeline->measurement_layout;
    result = connected_mechanics_sim_mechanics_annotation_facts_build(
        &pipeline->annotation_facts, snapshot);
    if (result.code != CORE_OK) return result;
    result = connected_mechanics_sim_mechanics_annotation_records_build(
        &pipeline->annotation_records, &pipeline->annotation_facts, snapshot);
    if (result.code != CORE_OK) return result;
    connected_mechanics_sim_mechanics_annotation_policy_build(
        &pipeline->annotation_policy, &pipeline->annotation_facts,
        &pipeline->annotation_records, snapshot);
    result = connected_mechanics_sim_mechanics_measurements_build(measurements,
        &pipeline->annotation_facts, &pipeline->annotation_records,
        &pipeline->annotation_policy, snapshot);
    if (result.code != CORE_OK) return result;
    result = connected_mechanics_sim_mechanics_measurement_layout_build(layout, measurements, snapshot, pane);
    if (result.code != CORE_OK || !layout->visible) return result;
    const ConnectedMechanicsEnergyReadback *energy=&snapshot->particle_energy;
    if(energy->valid && energy->complete)
        (void)snprintf(summary,sizeof(summary),"t %.3f s   Total %.4g J",measurements->time_s,energy->total_j);
    else (void)snprintf(summary,sizeof(summary),"t %.3f s   Total unavailable",measurements->time_s);
    result = draw_bounded_text(pipeline, frame, layout->summary_anchor, pane->rect.width - 24.0f, summary);
    if (result.code == CORE_OK) result = draw_force_key(pipeline, frame, layout);
    for (size_t index = 0u;
         result.code == CORE_OK && index < measurements->summary_spring_count;
         ++index) {
        const ConnectedMechanicsSpringMeasurement *measurement =
            &measurements->summary_springs[index];
        if (!measurement->summary_visible) continue;
        if (measurements->has_selected_spring &&
            measurement->connector_index == measurements->selected_spring.connector_index) {
            continue;
        }
        result = draw_spring_dimension(pipeline, frame, measurement,
                                       &layout->summary_springs[index], false);
        if (result.code == CORE_OK &&
            !(measurements->has_selected_mass &&
              spring_touches_mass(measurement, measurements->selected_mass.node_index))) {
            result = draw_force_diagram(frame, &layout->summary_springs[index]);
        }
    }
    if (result.code == CORE_OK && measurements->has_selected_spring) {
        result = draw_spring_dimension(pipeline, frame, &measurements->selected_spring,
                                       &layout->selected_spring, measurements->spring_detail_visible);
    }
    if (result.code == CORE_OK && measurements->has_selected_spring) {
        result = draw_force_diagram(frame, &layout->selected_spring);
    }
    if (result.code == CORE_OK && measurements->has_selected_mass) {
        result = draw_mass_force_diagram(frame, &layout->selected_mass);
    }
    if (result.code == CORE_OK &&
        (measurements->has_selected_spring || measurements->has_selected_mass)) {
        result = draw_equation_strip(pipeline, frame,
                                     measurements->has_selected_spring
                                         ? &measurements->selected_spring : NULL, layout,
                                     measurements->has_selected_mass ? &measurements->selected_mass : NULL);
    }
    return result;
}
