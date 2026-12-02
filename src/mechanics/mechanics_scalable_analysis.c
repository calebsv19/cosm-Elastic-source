#include "connected_mechanics_sim/mechanics/mechanics_scalable_analysis.h"

#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define SCALABLE_DIAGNOSTIC_DT_SECONDS (1.0 / 480.0)
#define SCALABLE_DIAGNOSTIC_STEP_COUNT 1440u
#define SCALABLE_DIAGNOSTIC_EARLY_STEP_COUNT 240u
#define SCALABLE_DIAGNOSTIC_LATE_STEP_COUNT 480u

static double center_y(const ConnectedMechanicsScalableClothWorld *world) {
    uint32_t left = world->source.columns / 2u - 1u;
    uint32_t right = world->source.columns / 2u;
    return 0.5 * (world->points[left].y_m + world->points[right].y_m);
}

static double maximum_constraint_residual(
    const ConnectedMechanicsScalableClothWorld *world) {
    double maximum = 0.0;
    size_t index;
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsScalableClothDistanceConstraint *constraint =
            &world->constraints[index];
        const ConnectedMechanicsScalableClothPoint *a =
            &world->points[constraint->point_a_index];
        const ConnectedMechanicsScalableClothPoint *b =
            &world->points[constraint->point_b_index];
        double residual = fabs(hypot(b->x_m - a->x_m, b->y_m - a->y_m) -
            constraint->rest_length_m);
        if (residual > maximum) maximum = residual;
    }
    return maximum;
}

static double maximum_symmetry_error(
    const ConnectedMechanicsScalableClothWorld *world) {
    double maximum = 0.0;
    double mirror_sum = world->source.anchors[0].target_x_m +
        world->source.anchors[1].target_x_m;
    uint32_t row, column;
    for (row = 0u; row < world->source.rows; ++row) {
        for (column = 0u; column < world->source.columns; ++column) {
            size_t index = (size_t)row * world->source.columns + column;
            size_t mirror = (size_t)row * world->source.columns +
                (world->source.columns - 1u - column);
            double x_error = fabs((world->points[index].x_m +
                world->points[mirror].x_m) - mirror_sum);
            double y_error = fabs(world->points[index].y_m -
                world->points[mirror].y_m);
            if (x_error > maximum) maximum = x_error;
            if (y_error > maximum) maximum = y_error;
        }
    }
    return maximum;
}

bool connected_mechanics_sim_scalable_cloth_analyze_preset(
    size_t preset_index,
    ConnectedMechanicsScalableClothDiagnosticResult *result) {
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsScalableClothWorld left, right;
    double initial_center_y, previous_center_y, initial_min_x = INFINITY;
    double initial_max_x = -INFINITY, late_min_y = INFINITY, late_max_y = -INFINITY;
    double late_sag_sum = 0.0, late_velocity_squared_sum = 0.0;
    size_t step, point, late_count = 0u;
    bool ok = result != NULL &&
        connected_mechanics_sim_scalable_cloth_preset_at(preset_index, &source);
    if (result == NULL) return false;
    memset(result, 0, sizeof(*result));
    connected_mechanics_sim_scalable_cloth_world_init(&left);
    connected_mechanics_sim_scalable_cloth_world_init(&right);
    if (!ok || !connected_mechanics_sim_scalable_cloth_world_compile(&source, &left) ||
        !connected_mechanics_sim_scalable_cloth_world_compile(&source, &right)) {
        connected_mechanics_sim_scalable_cloth_world_destroy(&right);
        connected_mechanics_sim_scalable_cloth_world_destroy(&left);
        return false;
    }
    (void)snprintf(result->scene_id, sizeof(result->scene_id), "%s", source.scene_id);
    (void)snprintf(result->label, sizeof(result->label), "%s", source.label);
    result->point_mass_kg = source.point_mass_kg;
    result->anchor_span_ratio = fabs(source.anchors[1].target_x_m -
        source.anchors[0].target_x_m) /
        ((double)(source.columns - 1u) * source.spacing_m);
    initial_center_y = center_y(&left);
    previous_center_y = initial_center_y;
    result->initial_sag_m = source.top_y_m - initial_center_y;
    result->initial_maximum_residual_m = maximum_constraint_residual(&left);
    for (point = 0u; point < left.point_count; ++point) {
        if (left.points[point].x_m < initial_min_x) initial_min_x = left.points[point].x_m;
        if (left.points[point].x_m > initial_max_x) initial_max_x = left.points[point].x_m;
    }
    result->finite = true;
    for (step = 0u; step < SCALABLE_DIAGNOSTIC_STEP_COUNT && result->finite; ++step) {
        double current_center_y;
        if (!connected_mechanics_sim_scalable_cloth_world_step(
                &left, SCALABLE_DIAGNOSTIC_DT_SECONDS) ||
            !connected_mechanics_sim_scalable_cloth_world_step(
                &right, SCALABLE_DIAGNOSTIC_DT_SECONDS)) {
            result->finite = false;
            break;
        }
        current_center_y = center_y(&left);
        if (step < SCALABLE_DIAGNOSTIC_EARLY_STEP_COUNT) {
            double rise = current_center_y - initial_center_y;
            if (rise > result->early_center_rise_m) result->early_center_rise_m = rise;
            for (point = 0u; point < left.point_count; ++point) {
                double outward = 0.0;
                if (left.points[point].x_m < initial_min_x) {
                    outward = initial_min_x - left.points[point].x_m;
                } else if (left.points[point].x_m > initial_max_x) {
                    outward = left.points[point].x_m - initial_max_x;
                }
                if (outward > result->early_outward_expansion_m) {
                    result->early_outward_expansion_m = outward;
                }
            }
        }
        if (step + SCALABLE_DIAGNOSTIC_LATE_STEP_COUNT >=
            SCALABLE_DIAGNOSTIC_STEP_COUNT) {
            double velocity = (current_center_y - previous_center_y) /
                SCALABLE_DIAGNOSTIC_DT_SECONDS;
            if (current_center_y < late_min_y) late_min_y = current_center_y;
            if (current_center_y > late_max_y) late_max_y = current_center_y;
            late_sag_sum += source.top_y_m - current_center_y;
            late_velocity_squared_sum += velocity * velocity;
            ++late_count;
        }
        previous_center_y = current_center_y;
    }
    if (result->finite) {
        for (point = 0u; point < left.point_count; ++point) {
            result->finite = result->finite &&
                isfinite(left.points[point].x_m) && isfinite(left.points[point].y_m);
        }
    }
    result->replay_digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&left);
    result->exact_replay = result->replay_digest != 0u && result->replay_digest ==
        connected_mechanics_sim_scalable_cloth_world_state_digest(&right);
    result->mean_late_sag_m = late_count == 0u ? 0.0 :
        late_sag_sum / (double)late_count;
    result->late_center_envelope_m = late_count == 0u ? INFINITY :
        late_max_y - late_min_y;
    result->late_center_velocity_rms_m_per_s = late_count == 0u ? INFINITY :
        sqrt(late_velocity_squared_sum / (double)late_count);
    result->maximum_symmetry_error_m = maximum_symmetry_error(&left);
    result->structural_maximum_residual_m =
        left.solver_diagnostics.structural_maximum_residual_m;
    result->shear_maximum_residual_m = left.solver_diagnostics.shear_maximum_residual_m;
    result->bend_maximum_residual_m = left.solver_diagnostics.bend_maximum_residual_m;
    result->physical_time_seconds = left.solver_diagnostics.physical_time_seconds;
    result->iterations_last_step = left.solver_diagnostics.iterations_last_step;
    result->projections_last_step = left.solver_diagnostics.projections_last_step;
    result->accepted = result->finite && result->exact_replay && late_count > 0u &&
        result->initial_maximum_residual_m <= 1e-12 &&
        result->early_center_rise_m <= 0.002 &&
        result->early_outward_expansion_m <= 0.02 &&
        result->mean_late_sag_m >= result->initial_sag_m + 0.005 &&
        result->late_center_envelope_m <= 0.05 &&
        result->late_center_velocity_rms_m_per_s <= 0.15 &&
        result->maximum_symmetry_error_m <= 1e-10 &&
        result->structural_maximum_residual_m <= 0.03 &&
        result->shear_maximum_residual_m <= 0.05 &&
        result->bend_maximum_residual_m <= 0.08 &&
        fabs(result->physical_time_seconds - 3.0) <= 1e-12 &&
        result->iterations_last_step ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_SOLVER_ITERATIONS &&
        result->projections_last_step == left.constraint_count *
            CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_SOLVER_ITERATIONS;
    connected_mechanics_sim_scalable_cloth_world_destroy(&right);
    connected_mechanics_sim_scalable_cloth_world_destroy(&left);
    return result->accepted;
}

bool connected_mechanics_sim_scalable_cloth_format_diagnostic(
    const ConnectedMechanicsScalableClothDiagnosticResult *result,
    char *output,
    size_t output_capacity) {
    int written;
    if (result == NULL || output == NULL || output_capacity == 0u) return false;
    written = snprintf(output, output_capacity,
        "CMS_K17_CLOTH_DIAGNOSTIC 1.0 preset=%s mass_kg=%.6f span_ratio=%.6f "
        "initial_sag_m=%.9f initial_residual_m=%.9g early_rise_m=%.9g "
        "early_outward_m=%.9g mean_late_sag_m=%.9f late_envelope_m=%.9f "
        "late_velocity_rms_m_per_s=%.9f symmetry_m=%.9g structural_m=%.9f "
        "shear_m=%.9f bend_m=%.9f physical_time_s=%.6f iterations=%zu "
        "projections=%zu finite=%u replay=%s digest=%016llx status=%s",
        result->scene_id, result->point_mass_kg, result->anchor_span_ratio,
        result->initial_sag_m, result->initial_maximum_residual_m,
        result->early_center_rise_m, result->early_outward_expansion_m,
        result->mean_late_sag_m, result->late_center_envelope_m,
        result->late_center_velocity_rms_m_per_s, result->maximum_symmetry_error_m,
        result->structural_maximum_residual_m, result->shear_maximum_residual_m,
        result->bend_maximum_residual_m, result->physical_time_seconds,
        result->iterations_last_step, result->projections_last_step,
        result->finite ? 1u : 0u, result->exact_replay ? "exact" : "failed",
        (unsigned long long)result->replay_digest, result->accepted ? "ok" : "failed");
    return written >= 0 && (size_t)written < output_capacity;
}
