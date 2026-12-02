#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/runtime/sim_transaction.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* Store every wrapped piece in frame-owned storage; never queue stack text. */
CoreResult connected_mechanics_sim_render_inspector_row(ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, KitRenderRect *rect, float bottom, const char *value) {
    size_t length = strlen(value), at = 0;
    KitRenderContext *metrics_context = pipeline->vulkan_attached ?
        &pipeline->vulkan_context : &pipeline->derive_context;
    char part[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    while (at < length) {
        size_t n = length - at;
        if (n >= sizeof(part)) n = sizeof(part) - 1u;
        while (n && at + n < length && (((unsigned char)value[at+n] & 0xc0u) == 0x80u)) --n;
        KitRenderTextMetrics metrics = {0};
        while (n) {
            memcpy(part, value + at, n); part[n] = '\0';
            CoreResult measured = kit_render_measure_text(metrics_context, CORE_FONT_ROLE_UI_REGULAR,
                CORE_FONT_TEXT_SIZE_CAPTION, part, &metrics);
            if (measured.code != CORE_OK) return measured;
            if (metrics.width_px <= rect->width) break;
            --n;
            while (n && (((unsigned char)value[at+n] & 0xc0u) == 0x80u)) --n;
        }
        if (!n) break;
        if (at+n < length) {
            size_t split = n;
            while (split && value[at+split] != ' ') --split;
            if (split) n = split;
        }
        memcpy(part, value + at, n); part[n] = '\0';
        float height = fmaxf(14.0f, ceilf(metrics.height_px));
        if (rect->y + height > bottom) break;
        char *stored = connected_mechanics_sim_render_store_frame_text(pipeline, part);
        if (!stored) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "inspector frame text"};
        KitRenderRect row = *rect; row.height = height;
        CoreResult drawn = kit_ui_draw_label_custom(&pipeline->derive_ui, frame, row, stored,
            CORE_THEME_COLOR_TEXT_MUTED, CORE_FONT_ROLE_UI_REGULAR, CORE_FONT_TEXT_SIZE_CAPTION);
        if (drawn.code != CORE_OK) return drawn;
        rect->y += height + 1.0f; at += n;
        while (at < length && value[at] == ' ') ++at;
    }
    rect->y += 3.0f;
    return core_result_ok();
}

CoreResult connected_mechanics_sim_render_cloth_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot, KitRenderRect content, float bottom) {
    char dynamic[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    if (snapshot->run_state == CONNECTED_MECHANICS_RUN_FAULTED) {
        const ConnectedMechanicsAdvanceDiagnostics *advance = &snapshot->advance_diagnostics;
        if (advance->failed_stage != CONNECTED_MECHANICS_ADVANCE_NONE) {
            (void)snprintf(dynamic, sizeof(dynamic), "Faulted at %s: %s. Reset to recover.",
                connected_mechanics_sim_advance_stage_name(advance->failed_stage), advance->message);
        } else {
            (void)snprintf(dynamic, sizeof(dynamic), "Faulted: %s. Reset to recover.", snapshot->command_message);
        }
        CoreResult fault = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content, bottom, dynamic);
        if (fault.code != CORE_OK) return fault;
        if (advance->failed_stage == CONNECTED_MECHANICS_ADVANCE_RECORD ||
            advance->failed_stage == CONNECTED_MECHANICS_ADVANCE_TRACE) {
            (void)snprintf(dynamic, sizeof(dynamic), "Physics accepted: tick %llu, t %.6g s. Attempt completed %u ticks / %llu substeps.",
                (unsigned long long)advance->accepted_tick, advance->accepted_time_seconds,
                advance->attempted_ticks_completed, (unsigned long long)advance->attempted_substeps_completed);
        } else if (advance->failed_stage == CONNECTED_MECHANICS_ADVANCE_NONE) {
            (void)snprintf(dynamic, sizeof(dynamic), "Accepted time: %.6g s. Presentation failure retains physics.",
                snapshot->simulation_time_seconds);
        } else {
            (void)snprintf(dynamic, sizeof(dynamic), "Rejected attempt: %u completed ticks / %llu substeps. Accepted: tick %llu, t %.6g s.",
                advance->attempted_ticks_completed, (unsigned long long)advance->attempted_substeps_completed,
                (unsigned long long)advance->accepted_tick, advance->accepted_time_seconds);
        }
        fault = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content, bottom, dynamic);
        if (fault.code != CORE_OK) return fault;
    }
        const ConnectedMechanicsScalableClothRenderView *view = &snapshot->scalable_cloth_view;
        static const char *const labels[] = {"Source", "Tier", "Grid", "Anchors", "Profile", "Work", "State", "Time", "Offline", "Quality", "Area", "Contact", "Material", "Compliance", "Rest", "Damping"};
        char values[16][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        uint32_t index;
        (void)snprintf(values[0], sizeof(values[0]), "%016llx", (unsigned long long)view->source_digest);
        (void)snprintf(values[1], sizeof(values[1]), "%s · %s · %s",
            connected_mechanics_sim_scalable_cloth_tier_name(view->source_tier),
            connected_mechanics_sim_scalable_cloth_quality_name(view->source_quality),
            connected_mechanics_sim_scalable_cloth_render_lod_name(view->lod));
        (void)snprintf(values[2], sizeof(values[2]), "%zu points · %zu links", view->source_point_count, view->source_link_count);
        (void)snprintf(values[3], sizeof(values[3]), "%zu fixed anchors", view->source_anchor_count);
        (void)snprintf(values[4], sizeof(values[4]), "%s", view->solve_profile.profile_id);
        (void)snprintf(values[5], sizeof(values[5]), "%u substeps / %u iterations",
            view->solve_profile.substeps_per_core_tick,
            view->solve_profile.projection_iterations_per_substep);
        (void)snprintf(values[6], sizeof(values[6]), "t %.3f s · step %llu · digest %016llx",
            view->quality_diagnostics.physical_time_seconds,
            (unsigned long long)view->step_count, (unsigned long long)view->state_digest);
        (void)snprintf(values[7], sizeof(values[7]), "backlog %.4g s · max %.4g s · %llu ticks · retained · clamps %llu",
            snapshot->time_diagnostics.backlog_seconds,
            snapshot->time_diagnostics.maximum_backlog_seconds,
            (unsigned long long)snapshot->time_diagnostics.backlog_whole_ticks,
            (unsigned long long)snapshot->time_diagnostics.clamp_count);
        if (snapshot->time_diagnostics.offline_run_count > 0u) {
            (void)snprintf(values[8], sizeof(values[8]), "%llu/%llu ticks · %.4g s · %s",
                (unsigned long long)snapshot->time_diagnostics.last_offline_executed_ticks,
                (unsigned long long)snapshot->time_diagnostics.last_offline_requested_ticks,
                snapshot->time_diagnostics.last_offline_horizon_seconds,
                snapshot->time_diagnostics.last_offline_exact ? "exact" : "incomplete");
        } else {
            (void)snprintf(values[8], sizeof(values[8]), "not run");
        }
        (void)snprintf(values[9], sizeof(values[9]), "max %.5g m · rms %.5g m · anchors %.3g m",
            view->quality_diagnostics.overall.maximum_m,
            view->quality_diagnostics.overall.rms_m,
            view->quality_diagnostics.maximum_anchor_position_error_m);
        (void)snprintf(values[10], sizeof(values[10]), "ratio %.5g · min %.5g · inversions %zu",
            view->quality_diagnostics.total_signed_area_ratio,
            view->quality_diagnostics.minimum_signed_area_ratio,
            view->quality_diagnostics.inverted_triangle_count);
        (void)snprintf(values[11], sizeof(values[11]), "%s · %zu active · %zu candidates",
            connected_mechanics_sim_scalable_cloth_contact_quality_name(view->contact_quality),
            view->contact_diagnostics.contact_count, view->contact_diagnostics.candidate_count);
        (void)snprintf(values[12], sizeof(values[12]), "%s", view->material_explicit ? "explicit v1 / bilateral" : "legacy defaults");
        (void)snprintf(values[13], sizeof(values[13]), "S %.4g / H %.4g / B %.4g m/N", view->material.stretch_compliance_m_per_n, view->material.shear_compliance_m_per_n, view->material.bend_compliance_m_per_n);
        (void)snprintf(values[14], sizeof(values[14]), "%s", view->rest.kind == CONNECTED_MECHANICS_REST_RELAXED_CURTAIN ? "relaxed curtain" : "flat grid");
        (void)snprintf(values[15], sizeof(values[15]), "retention %.4g / correction %.4g", view->material.velocity_retention_per_480, view->material.correction_damping);
        if (view->material.version == 0u) {
            (void)snprintf(values[12], sizeof(values[12]), "legacy hard projection");
            (void)snprintf(values[13], sizeof(values[13]), "not used by this profile");
            (void)snprintf(values[14], sizeof(values[14]), "legacy initialization");
            (void)snprintf(values[15], sizeof(values[15]), "legacy solver constants");
        }
        const unsigned order[] = {1,2,3,4,5,7,8,12,13,14,15,6,9,10,11,0};
        for (index = 0u; index < 16u; ++index) {
            unsigned row = order[index];
            (void)snprintf(dynamic, sizeof(dynamic), "%s: %s", labels[row], values[row]);
            CoreResult result = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content, bottom, dynamic);
            if (result.code != CORE_OK) return result;
        }
        return core_result_ok();
}
