#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool id_valid(const char *value) {
    size_t index;
    if (value == NULL || value[0] == '\0') return false;
    for (index = 0u; value[index] != '\0'; ++index) {
        if (!((value[index] >= 'a' && value[index] <= 'z') ||
              (value[index] >= '0' && value[index] <= '9') || value[index] == '_')) return false;
    }
    return true;
}

static bool anchors_valid(const ConnectedMechanicsScalableClothSource *source) {
    size_t index, other;
    if (source->anchor_count == 0u || source->anchor_count > CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_CAPACITY) return false;
    for (index = 0u; index < source->anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &source->anchors[index];
        if (anchor->row >= source->rows || anchor->column >= source->columns ||
            !isfinite(anchor->target_x_m) || !isfinite(anchor->target_y_m)) return false;
        for (other = 0u; other < index; ++other) {
            if (anchor->row == source->anchors[other].row && anchor->column == source->anchors[other].column) return false;
        }
    }
    return true;
}

void connected_mechanics_sim_scalable_cloth_solve_profile_baseline(
    ConnectedMechanicsScalableClothSolveProfile *profile) {
    if (profile == NULL) return;
    memset(profile, 0, sizeof(*profile));
    profile->version = CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_VERSION;
    (void)snprintf(profile->profile_id, sizeof(profile->profile_id), "%s",
        CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_ID);
    profile->solver_model = CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1;
    profile->substeps_per_core_tick = CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_SUBSTEPS_PER_TICK;
    profile->projection_iterations_per_substep =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROJECTION_ITERATIONS;
    profile->constraint_traversal =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_GENERATED_FORWARD_V1;
    profile->anchor_enforcement =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_EXACT_EACH_ITERATION_V1;
}

void connected_mechanics_sim_scalable_cloth_solve_profile_selected(
    ConnectedMechanicsScalableClothSolveProfile *profile) {
    if (profile == NULL) return;
    connected_mechanics_sim_scalable_cloth_solve_profile_baseline(profile);
    profile->version = CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVE_PROFILE_VERSION;
    (void)snprintf(profile->profile_id, sizeof(profile->profile_id), "%s",
        CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID);
    profile->solver_model =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2;
    profile->constraint_traversal =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2;
    profile->anchor_enforcement =
        CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2;
}

const char *connected_mechanics_sim_scalable_cloth_solver_model_name(
    ConnectedMechanicsScalableClothSolverModel model) {
    switch (model) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1:
            return "verlet_distance_projection_v1";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2:
            return "xpbd_family_projection_v2";
        default: return "invalid";
    }
}

const char *connected_mechanics_sim_scalable_cloth_constraint_traversal_name(
    ConnectedMechanicsScalableClothConstraintTraversal traversal) {
    switch (traversal) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_GENERATED_FORWARD_V1:
            return "generated_forward_v1";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2:
            return "family_alternating_v2";
        default: return "invalid";
    }
}

const char *connected_mechanics_sim_scalable_cloth_anchor_enforcement_name(
    ConnectedMechanicsScalableClothAnchorEnforcement enforcement) {
    switch (enforcement) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_EXACT_EACH_ITERATION_V1:
            return "exact_each_iteration_v1";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2:
            return "zero_inverse_mass_v2";
        default: return "invalid";
    }
}

bool connected_mechanics_sim_scalable_cloth_solve_profile_validate(
    const ConnectedMechanicsScalableClothSolveProfile *profile) {
    bool baseline, selected;
    if (profile == NULL) return false;
    baseline =
        profile->version == CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_VERSION &&
        profile->profile_id[sizeof(profile->profile_id) - 1u] == '\0' &&
        strcmp(profile->profile_id, CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_ID) == 0 &&
        profile->solver_model == CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1 &&
        profile->substeps_per_core_tick == CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_SUBSTEPS_PER_TICK &&
        profile->projection_iterations_per_substep ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROJECTION_ITERATIONS &&
        profile->constraint_traversal ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_GENERATED_FORWARD_V1 &&
        profile->anchor_enforcement ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_EXACT_EACH_ITERATION_V1;
    selected = profile->version == CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVE_PROFILE_VERSION &&
        profile->profile_id[sizeof(profile->profile_id) - 1u] == '\0' &&
        strcmp(profile->profile_id, CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) == 0 &&
        profile->solver_model ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2 &&
        profile->substeps_per_core_tick == CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_SUBSTEPS_PER_TICK &&
        profile->projection_iterations_per_substep ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROJECTION_ITERATIONS &&
        profile->anchor_enforcement ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2 &&
        profile->constraint_traversal ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2;
    bool material = profile->version == 3u && profile->profile_id[sizeof(profile->profile_id)-1u] == '\0' &&
        strcmp(profile->profile_id, "tier_a_material_xpbd_v1") == 0 &&
        profile->solver_model == CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2 &&
        profile->substeps_per_core_tick == 4u &&
        (profile->projection_iterations_per_substep == 5u || profile->projection_iterations_per_substep == 10u || profile->projection_iterations_per_substep == 20u) &&
        profile->constraint_traversal == CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2 &&
        profile->anchor_enforcement == CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2;
    return baseline || selected || material;
}

const char *connected_mechanics_sim_scalable_cloth_tier_name(ConnectedMechanicsScalableClothTier tier) {
    switch (tier) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A: return "A";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B: return "B";
        default: return "invalid";
    }
}

const char *connected_mechanics_sim_scalable_cloth_quality_name(ConnectedMechanicsScalableClothQuality quality) {
    switch (quality) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL: return "structural";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD: return "standard";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH: return "high";
        default: return "invalid";
    }
}

bool connected_mechanics_sim_scalable_cloth_source_validate(const ConnectedMechanicsScalableClothSource *source) {
    size_t points;
    if (source == NULL || (source->version != CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION && source->version != CONNECTED_MECHANICS_SCALABLE_CLOTH_MATERIAL_SOURCE_VERSION) ||
        source->scene_id[sizeof(source->scene_id)-1u] != '\0' || source->label[sizeof(source->label)-1u] != '\0' ||
        !id_valid(source->scene_id) || source->label[0] == '\0' || strchr(source->label, '\n') != NULL ||
        strchr(source->label, '\r') != NULL || strchr(source->label, '=') != NULL ||
        source->rows < 2u || source->columns < 2u || !isfinite(source->spacing_m) || source->spacing_m <= 0.0 ||
        !isfinite(source->top_y_m) || !isfinite(source->point_mass_kg) || source->point_mass_kg <= 0.0 ||
        !connected_mechanics_sim_scalable_cloth_solve_profile_validate(&source->solve_profile) ||
        (source->quality != CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL &&
         source->quality != CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD &&
         source->quality != CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH)) return false;
    points = (size_t)source->rows * (size_t)source->columns;
    if ((source->tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A && points > CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_MAX_POINTS) ||
        (source->tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B &&
         (points <= CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_MAX_POINTS || points > CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B_MAX_POINTS)) ||
        (source->tier != CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A && source->tier != CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B)) return false;
    if (source->version == 2u && (source->solve_profile.version == 3u ||
        source->material.version != 0u || source->rest.version != 0u || source->gravity_y_m_per_s2 != 0.0 ||
        source->material.stretch_compliance_m_per_n != 0.0 || source->material.shear_compliance_m_per_n != 0.0 ||
        source->material.bend_compliance_m_per_n != 0.0 || source->material.velocity_retention_per_480 != 0.0 ||
        source->material.correction_damping != 0.0 || source->rest.kind != 0 || source->rest.curtain_span_ratio != 0.0)) return false;
    if (source->version == 3u) {
        if (source->solve_profile.version != 3u || !connected_mechanics_sim_material_validate(&source->material) ||
            !connected_mechanics_sim_rest_validate(&source->rest) ||
            !isfinite(source->gravity_y_m_per_s2) || fabs(source->gravity_y_m_per_s2) > 100.0 ||
            source->solve_profile.solver_model != CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2) return false;
        if (source->rest.kind == CONNECTED_MECHANICS_REST_RELAXED_CURTAIN) {
            const ConnectedMechanicsScalableClothAnchor *a = &source->anchors[0], *b = &source->anchors[1];
            double width = (source->columns - 1u) * source->spacing_m;
            if (source->quality != CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD || source->anchor_count != 2u ||
                a->row != 0u || b->row != 0u || a->column != 0u || b->column != source->columns - 1u ||
                a->target_y_m != b->target_y_m || b->target_x_m <= a->target_x_m ||
                b->target_x_m - a->target_x_m >= width || (b->target_x_m - a->target_x_m) / width < 0.7) return false;
        }
    }
    return anchors_valid(source);
}

bool connected_mechanics_sim_scalable_cloth_source_topology(const ConnectedMechanicsScalableClothSource *source,
    ConnectedMechanicsScalableClothTopology *topology) {
    uint64_t rows, columns, horizontal, vertical, shear = 0u, bend = 0u, area = 0u, total;
    ConnectedMechanicsScalableClothTopology candidate;
    if (topology == NULL || !connected_mechanics_sim_scalable_cloth_source_validate(source)) return false;
    rows = source->rows; columns = source->columns;
    horizontal = rows * (columns - 1u); vertical = (rows - 1u) * columns;
    if (source->quality >= CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD) {
        shear = 2u * (rows - 1u) * (columns - 1u);
        bend = rows * (columns - 2u) + (rows - 2u) * columns;
    }
    if (source->quality >= CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH) area = 2u * (rows - 1u) * (columns - 1u);
    total = horizontal + vertical + shear + bend + area + source->anchor_count;
    if (total > UINT32_MAX) return false;
    memset(&candidate, 0, sizeof(candidate));
    candidate.point_count = (uint32_t)(rows * columns);
    candidate.stretch_count = (uint32_t)(horizontal + vertical);
    candidate.shear_count = (uint32_t)shear; candidate.bend_count = (uint32_t)bend;
    candidate.area_count = (uint32_t)area; candidate.attachment_count = (uint32_t)source->anchor_count;
    candidate.constraint_count = (uint32_t)total;
    candidate.source_digest = connected_mechanics_sim_scalable_cloth_source_digest(source);
    *topology = candidate;
    return true;
}

static uint64_t hash_byte(uint64_t hash, unsigned char value) { return (hash ^ value) * UINT64_C(1099511628211); }
static uint64_t hash_bytes(uint64_t hash, const void *data, size_t size) {
    const unsigned char *bytes = data; size_t index;
    for (index = 0u; index < size; ++index) hash = hash_byte(hash, bytes[index]);
    return hash;
}

static uint64_t hash_u32(uint64_t hash, uint32_t value) {
    uint32_t shift;
    for (shift = 0u; shift < 32u; shift += 8u) hash = hash_byte(hash, (unsigned char)(value >> shift));
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    uint32_t shift;
    for (shift = 0u; shift < 64u; shift += 8u) hash = hash_byte(hash, (unsigned char)(value >> shift));
    return hash;
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0u;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}

static uint64_t hash_string(uint64_t hash, const char *value) {
    size_t length = strlen(value);
    hash = hash_u32(hash, (uint32_t)length);
    return hash_bytes(hash, value, length);
}

uint64_t connected_mechanics_sim_scalable_cloth_source_digest(const ConnectedMechanicsScalableClothSource *source) {
    uint64_t hash = UINT64_C(1469598103934665603); size_t index;
    if (!connected_mechanics_sim_scalable_cloth_source_validate(source)) return 0u;
    hash = hash_u32(hash, source->version);
    hash = hash_string(hash, source->scene_id);
    hash = hash_string(hash, source->label);
    hash = hash_u32(hash, (uint32_t)source->tier);
    hash = hash_u32(hash, (uint32_t)source->quality);
    hash = hash_u32(hash, source->solve_profile.version);
    hash = hash_string(hash, source->solve_profile.profile_id);
    hash = hash_u32(hash, (uint32_t)source->solve_profile.solver_model);
    hash = hash_u32(hash, source->solve_profile.substeps_per_core_tick);
    hash = hash_u32(hash, source->solve_profile.projection_iterations_per_substep);
    hash = hash_u32(hash, (uint32_t)source->solve_profile.constraint_traversal);
    hash = hash_u32(hash, (uint32_t)source->solve_profile.anchor_enforcement);
    hash = hash_u32(hash, source->rows);
    hash = hash_u32(hash, source->columns);
    hash = hash_double(hash, source->spacing_m);
    hash = hash_double(hash, source->top_y_m);
    hash = hash_double(hash, source->point_mass_kg);
    hash = hash_u32(hash, (uint32_t)source->anchor_count);
    for (index = 0u; index < source->anchor_count; ++index) {
        hash = hash_u32(hash, source->anchors[index].row);
        hash = hash_u32(hash, source->anchors[index].column);
        hash = hash_double(hash, source->anchors[index].target_x_m);
        hash = hash_double(hash, source->anchors[index].target_y_m);
    }
    if (source->version == 3u) {
        hash = hash_u32(hash, source->material.version);
        hash = hash_double(hash, source->material.stretch_compliance_m_per_n);
        hash = hash_double(hash, source->material.shear_compliance_m_per_n);
        hash = hash_double(hash, source->material.bend_compliance_m_per_n);
        hash = hash_double(hash, source->material.velocity_retention_per_480);
        hash = hash_double(hash, source->material.correction_damping);
        hash = hash_u32(hash, source->rest.version);
        hash = hash_u32(hash, (uint32_t)source->rest.kind);
        hash = hash_double(hash, source->rest.curtain_span_ratio);
        hash = hash_double(hash, source->gravity_y_m_per_s2);
    }
    return hash;
}

bool connected_mechanics_sim_scalable_cloth_make_material_explicit(ConnectedMechanicsScalableClothSource *source) {
    ConnectedMechanicsScalableClothSource c;
    if (!connected_mechanics_sim_scalable_cloth_source_validate(source)) return false;
    c = *source;
    if (c.version == 3u) return true;
    c.version = 3u;
    c.solve_profile.version = 3u;
    memset(c.solve_profile.profile_id, 0, sizeof(c.solve_profile.profile_id)); strcpy(c.solve_profile.profile_id, "tier_a_material_xpbd_v1");
    connected_mechanics_sim_material_default(&c.material);
    c.rest.version = 1u; c.rest.curtain_span_ratio = 0.95;
    c.rest.kind = (strcmp(c.scene_id, "cloth_sheet_32x32_v1") == 0 ||
        strcmp(c.scene_id, "cloth_32_deep_drape_v1") == 0 || strcmp(c.scene_id, "cloth_32_heavy_drape_v1") == 0)
        && c.quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD && c.anchor_count == 2u
        ? CONNECTED_MECHANICS_REST_RELAXED_CURTAIN : CONNECTED_MECHANICS_REST_FLAT_GRID;
    c.gravity_y_m_per_s2 = -9.81;
    if (!connected_mechanics_sim_scalable_cloth_source_validate(&c)) return false;
    *source = c; return true;
}

static void set_result(ConnectedMechanicsComposablePresetResult *result, ConnectedMechanicsComposablePresetCode code,
    const char *message, size_t anchors, uint64_t digest) {
    if (result == NULL) return;
    result->code = code;
    (void)snprintf(result->message, sizeof(result->message), "%s", message);
    result->anchor_count = anchors;
    result->candidate_digest = digest;
}

bool connected_mechanics_sim_scalable_cloth_parse_composable_request(const char *request,
    ConnectedMechanicsScalableClothSource *source, ConnectedMechanicsComposablePresetResult *result) {
    char buffer[CONNECTED_MECHANICS_COMPOSABLE_PRESET_REQUEST_CAPACITY], *line, *save = NULL;
    ConnectedMechanicsScalableClothSource candidate; unsigned int row, column; int consumed;
    bool explicit_source = false, material = false, rest = false, load = false, work = false;
    bool family = false, scene_id = false, label = false, tier = false, quality = false, grid = false;
    if (request == NULL || source == NULL || result == NULL || strlen(request) >= sizeof(buffer)) return false;
    memset(&candidate, 0, sizeof(candidate)); candidate.version = CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION;
    connected_mechanics_sim_scalable_cloth_solve_profile_selected(&candidate.solve_profile);
    (void)snprintf(buffer, sizeof(buffer), "%s", request); line = strtok_r(buffer, "\n", &save);
    explicit_source = line != NULL && strcmp(line, "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.2") == 0;
    if (explicit_source) { candidate.version = 3u; candidate.solve_profile.version = 3u; memset(candidate.solve_profile.profile_id, 0, sizeof(candidate.solve_profile.profile_id)); strcpy(candidate.solve_profile.profile_id, "tier_a_material_xpbd_v1"); }
    if (line == NULL || (!explicit_source && strcmp(line, "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1") != 0)) {
        set_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST, "unsupported scalable composable request version", 0u, 0u); return false;
    }
    while ((line = strtok_r(NULL, "\n", &save)) != NULL) {
        consumed = 0;
        if (explicit_source && !work && sscanf(line, "iterations,%u%n", &candidate.solve_profile.projection_iterations_per_substep, &consumed) == 1 && line[consumed] == '\0') work = true;
        else if (explicit_source && !material && connected_mechanics_sim_material_parse(line, &candidate.material)) material = true;
        else if (explicit_source && !rest && connected_mechanics_sim_rest_parse(line, &candidate.rest)) rest = true;
        else if (explicit_source && !load && sscanf(line, "gravity,%lf%n", &candidate.gravity_y_m_per_s2, &consumed) == 1 && line[consumed] == '\0') load = true;
        else if (!family && strcmp(line, "family,cloth_sheet") == 0) family = true;
        else if (!scene_id && sscanf(line, "scene_id,%31[^,]%n", candidate.scene_id, &consumed) == 1 && line[consumed] == '\0' && id_valid(candidate.scene_id)) scene_id = true;
        else if (!label && sscanf(line, "label,%31[^,]%n", candidate.label, &consumed) == 1 && line[consumed] == '\0') label = true;
        else if (!tier && ((strcmp(line, "tier,A") == 0 && (candidate.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A)) || (strcmp(line, "tier,B") == 0 && (candidate.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B)))) tier = true;
        else if (!quality && ((strcmp(line, "quality,structural") == 0 && (candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL)) || (strcmp(line, "quality,standard") == 0 && (candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD)) || (strcmp(line, "quality,high") == 0 && (candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH)))) quality = true;
        else if (!grid && sscanf(line, "grid,%u,%u,%lf,%lf,%lf%n", &row, &column, &candidate.spacing_m, &candidate.top_y_m, &candidate.point_mass_kg, &consumed) == 5 && line[consumed] == '\0') { candidate.rows = row; candidate.columns = column; grid = true; }
        else if (candidate.anchor_count < CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_CAPACITY && sscanf(line, "anchor,%u,%u,%lf,%lf%n", &row, &column, &candidate.anchors[candidate.anchor_count].target_x_m, &candidate.anchors[candidate.anchor_count].target_y_m, &consumed) == 4 && line[consumed] == '\0') { candidate.anchors[candidate.anchor_count].row = row; candidate.anchors[candidate.anchor_count].column = column; candidate.anchor_count += 1u; }
        else { set_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST, "unknown, duplicate, or malformed cloth-sheet request record", candidate.anchor_count, 0u); return false; }
    }
    if ((explicit_source && (!material || !rest || !load)) || !family || !scene_id || !label || !tier || !quality || !grid || candidate.anchor_count == 0u) { set_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST, "incomplete scalable cloth-sheet request", candidate.anchor_count, 0u); return false; }
    if (!connected_mechanics_sim_scalable_cloth_source_validate(&candidate)) { set_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED, "cloth-sheet source exceeds its declared tier or validation limits", candidate.anchor_count, 0u); return false; }
    set_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_OK, "validated source; K17-S2 runtime required", candidate.anchor_count, connected_mechanics_sim_scalable_cloth_source_digest(&candidate));
    *source = candidate; return true;
}

size_t connected_mechanics_sim_scalable_cloth_preset_count(void) {
    return 4u;
}

bool connected_mechanics_sim_scalable_cloth_preset_at(
    size_t index, ConnectedMechanicsScalableClothSource *source) {
    ConnectedMechanicsScalableClothSource candidate;
    if (source == NULL || index >= connected_mechanics_sim_scalable_cloth_preset_count()) return false;
    memset(&candidate, 0, sizeof(candidate));
    candidate.version = CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION;
    connected_mechanics_sim_scalable_cloth_solve_profile_selected(&candidate.solve_profile);
    candidate.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A;
    candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD;
    candidate.rows = 32u;
    candidate.columns = 32u;
    candidate.spacing_m = 0.045;
    candidate.top_y_m = 1.18;
    candidate.anchor_count = 2u;
    switch (index) {
        case 0u:
            (void)snprintf(candidate.scene_id, sizeof(candidate.scene_id), "%s",
                "cloth_sheet_32x32_v1");
            (void)snprintf(candidate.label, sizeof(candidate.label), "%s",
                "Cloth 32x32 - Stress-Free Sag");
            candidate.point_mass_kg = 0.010;
            candidate.anchors[0] = (ConnectedMechanicsScalableClothAnchor){0u, 0u, -0.686, 1.18};
            candidate.anchors[1] = (ConnectedMechanicsScalableClothAnchor){0u, 31u, 0.681, 1.18};
            break;
        case 1u:
            (void)snprintf(candidate.scene_id, sizeof(candidate.scene_id), "%s",
                "cloth_32_natural_drop_v1");
            (void)snprintf(candidate.label, sizeof(candidate.label), "%s",
                "Cloth 32x32 - Natural Drop");
            candidate.point_mass_kg = 0.010;
            candidate.anchors[0] = (ConnectedMechanicsScalableClothAnchor){0u, 0u, -0.6975, 1.18};
            candidate.anchors[1] = (ConnectedMechanicsScalableClothAnchor){0u, 31u, 0.6975, 1.18};
            break;
        case 2u:
            (void)snprintf(candidate.scene_id, sizeof(candidate.scene_id), "%s",
                "cloth_32_deep_drape_v1");
            (void)snprintf(candidate.label, sizeof(candidate.label), "%s",
                "Cloth 32x32 - Deep Drape");
            candidate.point_mass_kg = 0.010;
            candidate.anchors[0] = (ConnectedMechanicsScalableClothAnchor){0u, 0u, -0.65565, 1.18};
            candidate.anchors[1] = (ConnectedMechanicsScalableClothAnchor){0u, 31u, 0.65565, 1.18};
            break;
        case 3u:
            (void)snprintf(candidate.scene_id, sizeof(candidate.scene_id), "%s",
                "cloth_32_heavy_drape_v1");
            (void)snprintf(candidate.label, sizeof(candidate.label), "%s",
                "Cloth 32x32 - Heavy Drape");
            candidate.point_mass_kg = 0.030;
            candidate.anchors[0] = (ConnectedMechanicsScalableClothAnchor){0u, 0u, -0.686, 1.18};
            candidate.anchors[1] = (ConnectedMechanicsScalableClothAnchor){0u, 31u, 0.681, 1.18};
            break;
        default: return false;
    }
    if (!connected_mechanics_sim_scalable_cloth_source_validate(&candidate)) return false;
    *source = candidate;
    return true;
}
