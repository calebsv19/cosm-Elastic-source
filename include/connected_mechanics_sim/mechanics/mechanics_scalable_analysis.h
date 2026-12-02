#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_ANALYSIS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_ANALYSIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CONNECTED_MECHANICS_SCALABLE_CLOTH_DIAGNOSTIC_VERSION 1u

typedef struct ConnectedMechanicsScalableClothDiagnosticResult {
    char scene_id[32];
    char label[32];
    double point_mass_kg;
    double anchor_span_ratio;
    double initial_sag_m;
    double initial_maximum_residual_m;
    double early_center_rise_m;
    double early_outward_expansion_m;
    double mean_late_sag_m;
    double late_center_envelope_m;
    double late_center_velocity_rms_m_per_s;
    double maximum_symmetry_error_m;
    double structural_maximum_residual_m;
    double shear_maximum_residual_m;
    double bend_maximum_residual_m;
    double physical_time_seconds;
    size_t iterations_last_step;
    size_t projections_last_step;
    uint64_t replay_digest;
    bool finite;
    bool exact_replay;
    bool accepted;
} ConnectedMechanicsScalableClothDiagnosticResult;

bool connected_mechanics_sim_scalable_cloth_analyze_preset(
    size_t preset_index,
    ConnectedMechanicsScalableClothDiagnosticResult *result);
bool connected_mechanics_sim_scalable_cloth_format_diagnostic(
    const ConnectedMechanicsScalableClothDiagnosticResult *result,
    char *output,
    size_t output_capacity);

#endif
