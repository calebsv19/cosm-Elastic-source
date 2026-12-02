#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_WORLD_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_WORLD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"

#define CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_SOLVER_ITERATIONS 10u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_DIAGNOSTICS_VERSION 1u

typedef enum ConnectedMechanicsScalableClothConstraintFamily {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR = 2,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND = 3
} ConnectedMechanicsScalableClothConstraintFamily;

typedef struct ConnectedMechanicsScalableClothPoint {
    double x_m;
    double y_m;
    double previous_x_m;
    double previous_y_m;
    double rest_x_m;
    double rest_y_m;
} ConnectedMechanicsScalableClothPoint;

typedef struct ConnectedMechanicsScalableClothDistanceConstraint {
    uint32_t point_a_index;
    uint32_t point_b_index;
    double rest_length_m;
    double compliance_m_per_n;
    double lambda_kg_m;
    ConnectedMechanicsScalableClothConstraintFamily family;
} ConnectedMechanicsScalableClothDistanceConstraint;

typedef struct ConnectedMechanicsScalableClothSolverDiagnostics {
    double structural_maximum_residual_m;
    double shear_maximum_residual_m;
    double bend_maximum_residual_m;
    double physical_time_seconds;
    size_t iterations_last_step;
    size_t projections_last_step;
} ConnectedMechanicsScalableClothSolverDiagnostics;

typedef struct ConnectedMechanicsScalableClothCellEntry {
    int64_t cell_x;
    int64_t cell_y;
    uint32_t point_index;
} ConnectedMechanicsScalableClothCellEntry;

typedef struct ConnectedMechanicsScalableClothCellRun {
    int64_t cell_x;
    int64_t cell_y;
    size_t begin_index;
    size_t end_index;
} ConnectedMechanicsScalableClothCellRun;

typedef enum ConnectedMechanicsScalableClothContactQuality {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_DISABLED = 0,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_PREVIEW = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD = 2,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_HIGH = 3,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STRESS = 4
} ConnectedMechanicsScalableClothContactQuality;

typedef struct ConnectedMechanicsScalableClothContactDiagnostics {
    size_t cell_count;
    size_t candidate_count;
    size_t excluded_pair_count;
    size_t contact_count;
    double maximum_penetration_m;
} ConnectedMechanicsScalableClothContactDiagnostics;

typedef struct ConnectedMechanicsScalableClothResidualDiagnostics {
    double maximum_m;
    double rms_m;
} ConnectedMechanicsScalableClothResidualDiagnostics;

typedef struct ConnectedMechanicsScalableClothQualityDiagnostics {
    uint32_t version;
    uint64_t source_digest;
    uint64_t step_count;
    double substep_dt_seconds;
    double physical_time_seconds;
    uint32_t requested_projection_iterations;
    uint32_t executed_projection_iterations;
    uint64_t constraint_evaluation_count;
    ConnectedMechanicsScalableClothResidualDiagnostics overall;
    ConnectedMechanicsScalableClothResidualDiagnostics structural;
    ConnectedMechanicsScalableClothResidualDiagnostics shear;
    ConnectedMechanicsScalableClothResidualDiagnostics bend;
    double maximum_anchor_position_error_m;
    double maximum_anchor_previous_position_error_m;
    double total_signed_area_ratio;
    double minimum_signed_area_ratio;
    double maximum_absolute_relative_area_error;
    size_t inverted_triangle_count;
    bool finite;
} ConnectedMechanicsScalableClothQualityDiagnostics;

/* This world owns its contiguous buffers. Allocation occurs only in compile;
 * reset and step neither allocate nor call into the K1--K16 fixed-capacity
 * world. Tier A supports structural and standard (structural/shear/bend)
 * sheets; Tier B and high/area families remain deferred. */
typedef struct ConnectedMechanicsScalableClothCheckpoint ConnectedMechanicsScalableClothCheckpoint;

typedef struct ConnectedMechanicsScalableClothWorld {
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsScalableClothTopology topology;
    ConnectedMechanicsScalableClothPoint *points;
    double *inverse_masses_per_kg;
    double *solver_delta_x_m;
    double *solver_delta_y_m;
    ConnectedMechanicsScalableClothDistanceConstraint *constraints;
    uint64_t *excluded_pair_keys;
    ConnectedMechanicsScalableClothCellEntry *cell_entries;
    ConnectedMechanicsScalableClothCellEntry *cell_sort_scratch;
    ConnectedMechanicsScalableClothCellRun *cell_runs;
    size_t point_count;
    size_t constraint_count;
    size_t excluded_pair_count;
    ConnectedMechanicsScalableClothContactQuality contact_quality;
    ConnectedMechanicsScalableClothContactDiagnostics contact_diagnostics;
    ConnectedMechanicsScalableClothQualityDiagnostics quality_diagnostics;
    uint64_t step_count;
    double maximum_constraint_residual_m;
    ConnectedMechanicsScalableClothSolverDiagnostics solver_diagnostics;
    ConnectedMechanicsScalableClothCheckpoint *step_checkpoint;
    ConnectedMechanicsScalableClothCheckpoint *frame_checkpoint;
    bool compiled;
} ConnectedMechanicsScalableClothWorld;

void connected_mechanics_sim_scalable_cloth_world_init(
    ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_world_compile(
    const ConnectedMechanicsScalableClothSource *source,
    ConnectedMechanicsScalableClothWorld *world);
void connected_mechanics_sim_scalable_cloth_world_destroy(
    ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_world_validate(
    const ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_world_reset(
    ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_world_step(
    ConnectedMechanicsScalableClothWorld *world,
    double dt_seconds);
uint64_t connected_mechanics_sim_scalable_cloth_world_state_digest(
    const ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_world_set_contact_quality(
    ConnectedMechanicsScalableClothWorld *world,
    ConnectedMechanicsScalableClothContactQuality quality);
const char *connected_mechanics_sim_scalable_cloth_contact_quality_name(
    ConnectedMechanicsScalableClothContactQuality quality);

#endif
