#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_CLOTH_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_CLOTH_H

#include "connected_mechanics_sim/mechanics/mechanics_material.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"

#define CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION 2u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_MATERIAL_SOURCE_VERSION 3u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVE_PROFILE_VERSION 2u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_VERSION 1u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_ID "tier_a_standard_baseline_v1"
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID "tier_a_standard_xpbd_family_v2"
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_SUBSTEPS_PER_TICK 4u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROJECTION_ITERATIONS 10u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_CAPACITY 8u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_MAX_POINTS 1024u
#define CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B_MAX_POINTS 4096u

typedef enum ConnectedMechanicsScalableClothTier {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B = 2
} ConnectedMechanicsScalableClothTier;

typedef enum ConnectedMechanicsScalableClothQuality {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD = 2,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH = 3
} ConnectedMechanicsScalableClothQuality;

typedef enum ConnectedMechanicsScalableClothSolverModel {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1 = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2 = 2
} ConnectedMechanicsScalableClothSolverModel;

typedef enum ConnectedMechanicsScalableClothConstraintTraversal {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_GENERATED_FORWARD_V1 = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2 = 2
} ConnectedMechanicsScalableClothConstraintTraversal;

typedef enum ConnectedMechanicsScalableClothAnchorEnforcement {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_EXACT_EACH_ITERATION_V1 = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2 = 2
} ConnectedMechanicsScalableClothAnchorEnforcement;

typedef struct ConnectedMechanicsScalableClothSolveProfile {
    uint32_t version;
    char profile_id[40];
    ConnectedMechanicsScalableClothSolverModel solver_model;
    uint32_t substeps_per_core_tick;
    uint32_t projection_iterations_per_substep;
    ConnectedMechanicsScalableClothConstraintTraversal constraint_traversal;
    ConnectedMechanicsScalableClothAnchorEnforcement anchor_enforcement;
} ConnectedMechanicsScalableClothSolveProfile;

typedef struct ConnectedMechanicsScalableClothAnchor {
    uint32_t row;
    uint32_t column;
    double target_x_m;
    double target_y_m;
} ConnectedMechanicsScalableClothAnchor;

/* Compact source only. K17-S1 deliberately does not compile this into the
 * protected fixed-capacity dynamic world; K17-S2 owns that runtime boundary. */
typedef struct ConnectedMechanicsScalableClothSource {
    uint32_t version;
    char scene_id[32];
    char label[32];
    ConnectedMechanicsScalableClothTier tier;
    ConnectedMechanicsScalableClothQuality quality;
    ConnectedMechanicsScalableClothSolveProfile solve_profile;
    uint32_t rows;
    uint32_t columns;
    double spacing_m;
    double top_y_m;
    double point_mass_kg;
    ConnectedMechanicsScalableClothAnchor anchors[
        CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_CAPACITY];
    size_t anchor_count;
    ConnectedMechanicsElasticMaterial material;
    ConnectedMechanicsRestState rest;
    double gravity_y_m_per_s2;
} ConnectedMechanicsScalableClothSource;

typedef struct ConnectedMechanicsScalableClothTopology {
    uint32_t point_count;
    uint32_t stretch_count;
    uint32_t shear_count;
    uint32_t bend_count;
    uint32_t area_count;
    uint32_t attachment_count;
    uint32_t constraint_count;
    uint64_t source_digest;
} ConnectedMechanicsScalableClothTopology;

void connected_mechanics_sim_scalable_cloth_solve_profile_baseline(
    ConnectedMechanicsScalableClothSolveProfile *profile);
void connected_mechanics_sim_scalable_cloth_solve_profile_selected(
    ConnectedMechanicsScalableClothSolveProfile *profile);
bool connected_mechanics_sim_scalable_cloth_solve_profile_validate(
    const ConnectedMechanicsScalableClothSolveProfile *profile);
const char *connected_mechanics_sim_scalable_cloth_solver_model_name(
    ConnectedMechanicsScalableClothSolverModel model);
const char *connected_mechanics_sim_scalable_cloth_constraint_traversal_name(
    ConnectedMechanicsScalableClothConstraintTraversal traversal);
const char *connected_mechanics_sim_scalable_cloth_anchor_enforcement_name(
    ConnectedMechanicsScalableClothAnchorEnforcement enforcement);

bool connected_mechanics_sim_scalable_cloth_make_material_explicit(
    ConnectedMechanicsScalableClothSource *source);
bool connected_mechanics_sim_scalable_cloth_source_validate(
    const ConnectedMechanicsScalableClothSource *source);
bool connected_mechanics_sim_scalable_cloth_source_topology(
    const ConnectedMechanicsScalableClothSource *source,
    ConnectedMechanicsScalableClothTopology *topology);
uint64_t connected_mechanics_sim_scalable_cloth_source_digest(
    const ConnectedMechanicsScalableClothSource *source);
bool connected_mechanics_sim_scalable_cloth_parse_composable_request(
    const char *request,
    ConnectedMechanicsScalableClothSource *source,
    ConnectedMechanicsComposablePresetResult *result);
const char *connected_mechanics_sim_scalable_cloth_tier_name(
    ConnectedMechanicsScalableClothTier tier);
const char *connected_mechanics_sim_scalable_cloth_quality_name(
    ConnectedMechanicsScalableClothQuality quality);
size_t connected_mechanics_sim_scalable_cloth_preset_count(void);
bool connected_mechanics_sim_scalable_cloth_preset_at(
    size_t index, ConnectedMechanicsScalableClothSource *source);

#endif
