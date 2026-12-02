#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum { CLOTH_ROWS = 3, CLOTH_COLUMNS = 3, CLOTH_NODE_COUNT = CLOTH_ROWS * CLOTH_COLUMNS };

static uint32_t node_index(size_t row, size_t column) {
    return (uint32_t)(row * CLOTH_COLUMNS + column);
}

static double distance_between(const ConnectedMechanicsDynamicAssembly *assembly,
                               uint32_t a, uint32_t b) {
    double dx = assembly->nodes[b].authored_x_m - assembly->nodes[a].authored_x_m;
    double dy = assembly->nodes[b].authored_y_m - assembly->nodes[a].authored_y_m;
    return hypot(dx, dy);
}

static bool add_distance(ConnectedMechanicsDynamicAssembly *assembly, size_t *index,
                         const char *family, size_t ordinal, uint32_t a, uint32_t b,
                         ConnectedMechanicsDynamicConstraintFamily kind, double compliance) {
    ConnectedMechanicsDynamicConstraint *constraint;
    if (assembly == NULL || index == NULL || *index >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY) return false;
    constraint = &assembly->constraints[(*index)++];
    (void)snprintf(constraint->id, sizeof(constraint->id), "%s_%02zu", family, ordinal);
    constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
    constraint->family = kind;
    constraint->node_a_index = a;
    constraint->node_b_index = b;
    constraint->rest_length_m = distance_between(assembly, a, b);
    constraint->compliance_m_per_n = compliance;
    return true;
}

static bool add_area(ConnectedMechanicsDynamicAssembly *assembly, size_t *index,
                     size_t ordinal, uint32_t a, uint32_t b, uint32_t c) {
    ConnectedMechanicsDynamicConstraint *constraint;
    double signed_area;
    if (assembly == NULL || index == NULL || *index >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY) return false;
    constraint = &assembly->constraints[(*index)++];
    signed_area = 0.5 * ((assembly->nodes[b].authored_x_m - assembly->nodes[a].authored_x_m) *
                         (assembly->nodes[c].authored_y_m - assembly->nodes[a].authored_y_m) -
                         (assembly->nodes[b].authored_y_m - assembly->nodes[a].authored_y_m) *
                         (assembly->nodes[c].authored_x_m - assembly->nodes[a].authored_x_m));
    (void)snprintf(constraint->id, sizeof(constraint->id), "area_%02zu", ordinal);
    constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA;
    constraint->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA;
    constraint->node_a_index = a;
    constraint->node_b_index = b;
    constraint->node_c_index = c;
    constraint->rest_area_m2 = signed_area;
    constraint->compliance_m_per_n = 0.006;
    return signed_area > 1e-9;
}

static void set_composable_result(ConnectedMechanicsComposablePresetResult *result,
                                  ConnectedMechanicsComposablePresetCode code,
                                  const char *message, size_t anchor_count,
                                  uint64_t candidate_digest) {
    if (result == NULL) return;
    result->code = code;
    result->anchor_count = anchor_count;
    result->candidate_digest = candidate_digest;
    (void)snprintf(result->message, sizeof(result->message), "%s", message);
}

static bool composable_id_valid(const char *value) {
    size_t index;
    if (value == NULL || value[0] == '\0') return false;
    for (index = 0u; value[index] != '\0'; ++index) {
        unsigned char character = (unsigned char)value[index];
        if (!((character >= 'a' && character <= 'z') ||
              (character >= 'A' && character <= 'Z') ||
              (character >= '0' && character <= '9') ||
              character == '_' || character == '-')) return false;
    }
    return true;
}

bool connected_mechanics_sim_cloth_grid_compile_preset(
    const ConnectedMechanicsClothGridPreset *preset, ConnectedMechanicsMixedScene2D *scene) {
    ConnectedMechanicsDynamicAssembly candidate;
    size_t row, column, index = 0u, ordinal = 0u, anchor;
    if (preset == NULL || scene == NULL || preset->scene_id[0] == '\0' || preset->label[0] == '\0' ||
        preset->rows < 2u || preset->columns < 2u ||
        (size_t)preset->rows * (size_t)preset->columns > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
        preset->anchor_count == 0u || preset->anchor_count > CONNECTED_MECHANICS_CLOTH_GRID_ANCHOR_CAPACITY ||
        !isfinite(preset->spacing_m) || preset->spacing_m <= 0.0 || !isfinite(preset->top_y_m) ||
        !isfinite(preset->point_mass_kg) || preset->point_mass_kg <= 0.0) return false;
    memset(&candidate, 0, sizeof(candidate));
    (void)snprintf(candidate.fixture_id, sizeof(candidate.fixture_id), "%s", preset->scene_id);
    candidate.gravity_y_m_per_s2 = -9.81; candidate.linear_damping_n_s_per_m = 0.16;
    candidate.constraint_iterations = 16u; candidate.node_count = (size_t)preset->rows * (size_t)preset->columns;
    for (row = 0u; row < preset->rows; ++row) for (column = 0u; column < preset->columns; ++column) {
        uint32_t node = (uint32_t)(row * preset->columns + column);
        (void)snprintf(candidate.nodes[node].id, sizeof(candidate.nodes[node].id), "grid_r%02zu_c%02zu", row, column);
        candidate.nodes[node].authored_x_m = ((double)column - ((double)preset->columns - 1.0) * 0.5) * preset->spacing_m;
        candidate.nodes[node].authored_y_m = preset->top_y_m - (double)row * preset->spacing_m;
        candidate.nodes[node].mass_kg = preset->point_mass_kg;
    }
    for (row = 0u; row < preset->rows; ++row) for (column = 0u; column + 1u < preset->columns; ++column)
        if (!add_distance(&candidate, &index, "stretch_h", ordinal++, (uint32_t)(row*preset->columns+column), (uint32_t)(row*preset->columns+column+1u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.10)) return false;
    for (column = 0u; column < preset->columns; ++column) for (row = 0u; row + 1u < preset->rows; ++row)
        if (!add_distance(&candidate, &index, "stretch_v", ordinal++, (uint32_t)(row*preset->columns+column), (uint32_t)((row+1u)*preset->columns+column), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.10)) return false;
    for (anchor = 0u; anchor < preset->anchor_count; ++anchor) {
        const ConnectedMechanicsClothGridAnchor *item = &preset->anchors[anchor];
        ConnectedMechanicsDynamicConstraint *constraint;
        size_t previous_anchor;
        if (item->row >= preset->rows || item->column >= preset->columns || !isfinite(item->target_x_m) || !isfinite(item->target_y_m) || index >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY) return false;
        for (previous_anchor = 0u; previous_anchor < anchor; ++previous_anchor)
            if (preset->anchors[previous_anchor].row == item->row &&
                preset->anchors[previous_anchor].column == item->column) return false;
        constraint = &candidate.constraints[index++];
        (void)snprintf(constraint->id, sizeof(constraint->id), "attachment_%02zu", anchor);
        constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
        constraint->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT;
        constraint->node_a_index = (uint32_t)(item->row * preset->columns + item->column);
        constraint->target_x_m = item->target_x_m; constraint->target_y_m = item->target_y_m;
    }
    candidate.constraint_count = index;
    return connected_mechanics_sim_dynamic_assembly_validate(&candidate) &&
        connected_mechanics_sim_mixed_scene2d_from_preset(preset->scene_id, preset->label, &candidate, NULL, scene);
}

bool connected_mechanics_sim_cloth_grid_apply_composable_request(
    const char *request, ConnectedMechanicsMixedScene2D *scene,
    ConnectedMechanicsComposablePresetResult *result) {
    char buffer[CONNECTED_MECHANICS_COMPOSABLE_PRESET_REQUEST_CAPACITY];
    char *line;
    char *save = NULL;
    ConnectedMechanicsClothGridPreset preset;
    ConnectedMechanicsMixedScene2D candidate;
    bool family_seen = false;
    bool scene_id_seen = false;
    bool label_seen = false;
    bool grid_seen = false;
    if (request == NULL || scene == NULL || strlen(request) >= sizeof(buffer)) {
        set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST,
            "invalid composable request input", 0u, 0u);
        return false;
    }
    memset(&preset, 0, sizeof(preset));
    (void)snprintf(buffer, sizeof(buffer), "%s", request);
    line = strtok_r(buffer, "\r\n", &save);
    if (line == NULL || strcmp(line, "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0") != 0) {
        set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST,
            "missing composable preset request header", 0u, 0u);
        return false;
    }
    while ((line = strtok_r(NULL, "\r\n", &save)) != NULL) {
        int consumed = 0;
        unsigned int row;
        unsigned int column;
        if (line[0] == '\0' || line[0] == '#') continue;
        if (!family_seen && strcmp(line, "family,cloth_grid") == 0) {
            family_seen = true;
        } else if (!scene_id_seen && sscanf(line, "scene_id,%31[^,]%n", preset.scene_id,
                   &consumed) == 1 && line[consumed] == '\0' &&
                   composable_id_valid(preset.scene_id)) {
            scene_id_seen = true;
        } else if (!label_seen && sscanf(line, "label,%31[^,]%n", preset.label,
                   &consumed) == 1 && line[consumed] == '\0') {
            label_seen = true;
        } else if (!grid_seen && sscanf(line, "grid,%u,%u,%lf,%lf,%lf%n", &row,
                   &column, &preset.spacing_m, &preset.top_y_m,
                   &preset.point_mass_kg, &consumed) == 5 && line[consumed] == '\0') {
            preset.rows = row;
            preset.columns = column;
            grid_seen = true;
        } else if (preset.anchor_count < CONNECTED_MECHANICS_CLOTH_GRID_ANCHOR_CAPACITY &&
                   sscanf(line, "anchor,%u,%u,%lf,%lf%n", &row, &column,
                       &preset.anchors[preset.anchor_count].target_x_m,
                       &preset.anchors[preset.anchor_count].target_y_m,
                       &consumed) == 4 && line[consumed] == '\0') {
            preset.anchors[preset.anchor_count].row = row;
            preset.anchors[preset.anchor_count].column = column;
            preset.anchor_count += 1u;
        } else {
            set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST,
                "unknown, duplicate, or malformed composable request record",
                preset.anchor_count, 0u);
            return false;
        }
    }
    if (!family_seen || !scene_id_seen || !label_seen || !grid_seen || preset.anchor_count == 0u) {
        set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST,
            "incomplete composable cloth-grid request", preset.anchor_count, 0u);
        return false;
    }
    if ((size_t)preset.rows * (size_t)preset.columns > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY) {
        set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED,
            "cloth grid exceeds current point capacity", preset.anchor_count, 0u);
        return false;
    }
    if (!connected_mechanics_sim_cloth_grid_compile_preset(&preset, &candidate)) {
        set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_VALIDATION_FAILED,
            "cloth-grid candidate failed validation", preset.anchor_count, 0u);
        return false;
    }
    set_composable_result(result, CONNECTED_MECHANICS_COMPOSABLE_PRESET_OK, "ok",
        preset.anchor_count, connected_mechanics_sim_mixed_scene2d_digest(&candidate));
    *scene = candidate;
    return true;
}

const char *connected_mechanics_sim_composable_preset_code_name(
    ConnectedMechanicsComposablePresetCode code) {
    switch (code) {
        case CONNECTED_MECHANICS_COMPOSABLE_PRESET_OK: return "ok";
        case CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST: return "invalid_request";
        case CONNECTED_MECHANICS_COMPOSABLE_PRESET_VALIDATION_FAILED: return "validation_failed";
        case CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED: return "capacity_exceeded";
        default: return "unknown";
    }
}

bool connected_mechanics_sim_cloth_seed_hanging_patch(ConnectedMechanicsDynamicAssembly *assembly) {
    size_t row, column, index = 0u, ordinal = 0u;
    const double spacing = 0.22;
    if (assembly == NULL) return false;
    memset(assembly, 0, sizeof(*assembly));
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_hanging_patch_v1");
    assembly->gravity_y_m_per_s2 = -9.81;
    assembly->linear_damping_n_s_per_m = 0.16;
    assembly->constraint_iterations = 16u;
    assembly->node_count = CLOTH_NODE_COUNT;
    for (row = 0u; row < CLOTH_ROWS; ++row) for (column = 0u; column < CLOTH_COLUMNS; ++column) {
        uint32_t node = node_index(row, column);
        (void)snprintf(assembly->nodes[node].id, sizeof(assembly->nodes[node].id), "cloth_%zu_%zu", row, column);
        assembly->nodes[node].authored_x_m = ((double)column - 1.0) * spacing;
        assembly->nodes[node].authored_y_m = 1.25 - (double)row * spacing;
        assembly->nodes[node].mass_kg = 0.075;
        /* The two top corners are held by explicit attachment constraints so
         * their reactions remain observable in the K4 grouped diagnostics. */
        assembly->nodes[node].fixed = false;
    }
    for (column = 0u; column < CLOTH_COLUMNS; ++column) for (row = 0u; row + 1u < CLOTH_ROWS; ++row)
        if (!add_distance(assembly, &index, "stretch_v", ordinal++, node_index(row, column), node_index(row + 1u, column), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.10)) return false;
    for (row = 0u; row < CLOTH_ROWS; ++row) for (column = 0u; column + 1u < CLOTH_COLUMNS; ++column)
        if (!add_distance(assembly, &index, "stretch_h", ordinal++, node_index(row, column), node_index(row, column + 1u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.10)) return false;
    ordinal = 0u;
    for (row = 0u; row + 1u < CLOTH_ROWS; ++row) for (column = 0u; column + 1u < CLOTH_COLUMNS; ++column) {
        if (!add_distance(assembly, &index, "shear", ordinal++, node_index(row, column), node_index(row + 1u, column + 1u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR, 0.10) ||
            !add_distance(assembly, &index, "shear", ordinal++, node_index(row + 1u, column), node_index(row, column + 1u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR, 0.10)) return false;
    }
    ordinal = 0u;
    for (row = 0u; row < CLOTH_ROWS; ++row)
        if (!add_distance(assembly, &index, "bend_h", ordinal++, node_index(row, 0u), node_index(row, 2u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND, 0.20)) return false;
    for (column = 0u; column < CLOTH_COLUMNS; ++column)
        if (!add_distance(assembly, &index, "bend_v", ordinal++, node_index(0u, column), node_index(2u, column), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND, 0.20)) return false;
    ordinal = 0u;
    for (row = 0u; row + 1u < CLOTH_ROWS; ++row) for (column = 0u; column + 1u < CLOTH_COLUMNS; ++column)
        if (!add_area(assembly, &index, ordinal++, node_index(row, column), node_index(row + 1u, column), node_index(row, column + 1u))) return false;
    for (column = 0u; column < 2u; ++column) {
        ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index++];
        (void)snprintf(constraint->id, sizeof(constraint->id), "attachment_%02zu", column);
        constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
        constraint->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT;
        constraint->node_a_index = node_index(0u, column == 0u ? 0u : 2u);
        constraint->target_x_m = assembly->nodes[constraint->node_a_index].authored_x_m;
        constraint->target_y_m = assembly->nodes[constraint->node_a_index].authored_y_m;
    }
    assembly->constraint_count = index;
    return index == 32u && connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_cloth_seed_hanging_patch_on_floor(ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicStaticCollider *floor;
    if (assembly == NULL || !connected_mechanics_sim_cloth_seed_hanging_patch(assembly)) return false;
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_hanging_patch_floor_v1");
    assembly->particle_contact_radius_m = 0.035;
    assembly->contact_iterations = 2u;
    floor = &assembly->static_colliders[0];
    (void)snprintf(floor->id, sizeof(floor->id), "%s", "cloth_floor");
    floor->kind = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;
    floor->center_x_m = 0.0;
    floor->center_y_m = 0.54;
    floor->half_width_m = 0.72;
    floor->half_height_m = 0.08;
    floor->restitution = 0.0;
    floor->friction = 0.55;
    assembly->static_collider_count = 1u;
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_impact(ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicKinematicBody *body;
    if (assembly == NULL || !connected_mechanics_sim_cloth_seed_hanging_patch(assembly)) return false;
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_kinematic_impact_v1");
    assembly->particle_contact_radius_m = 0.035;
    assembly->contact_iterations = 2u;
    assembly->kinematic_body_count = 1u;
    body = &assembly->kinematic_bodies[0];
    (void)snprintf(body->id, sizeof(body->id), "%s", "impact_disc");
    body->authored_x_m = -0.75;
    body->authored_y_m = 0.96;
    body->velocity_x_m_per_s = 0.75;
    body->velocity_y_m_per_s = 0.0;
    body->radius_m = 0.10;
    body->restitution = 0.05;
    body->friction = 0.35;
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_anchor_block(
    ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicKinematicBody *body;
    if (assembly == NULL || !connected_mechanics_sim_cloth_seed_hanging_patch(assembly)) return false;
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_kinematic_anchor_block_v1");
    assembly->particle_contact_radius_m = 0.035;
    assembly->contact_iterations = 2u;
    assembly->kinematic_body_count = 1u;
    body = &assembly->kinematic_bodies[0];
    (void)snprintf(body->id, sizeof(body->id), "%s", "anchor_test_disc");
    body->authored_x_m = -0.70;
    body->authored_y_m = 1.25;
    body->velocity_x_m_per_s = 0.80;
    body->velocity_y_m_per_s = 0.0;
    body->radius_m = 0.10;
    body->restitution = 0.0;
    body->friction = 0.35;
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_cloth_seed_hanging_patch_floor_box(ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicStaticCollider *box;
    if (assembly == NULL || !connected_mechanics_sim_cloth_seed_hanging_patch_on_floor(assembly)) return false;
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_hanging_patch_floor_box_v1");
    box = &assembly->static_colliders[1];
    (void)snprintf(box->id, sizeof(box->id), "%s", "cloth_obstacle_box");
    box->kind = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;
    box->center_x_m = 0.0;
    box->center_y_m = 0.77;
    box->half_width_m = 0.12;
    box->half_height_m = 0.07;
    box->restitution = 0.0;
    box->friction = 0.55;
    assembly->static_collider_count = 2u;
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

static bool seed_folded_strip(ConnectedMechanicsDynamicAssembly *assembly, bool kinematic_push) {
    size_t index = 0u;
    const double x[4] = {-0.12, 0.12, -0.04, 0.04};
    const double y[4] = {1.24, 1.24, 0.90, 0.90};
    size_t node;
    if (assembly == NULL) return false;
    memset(assembly, 0, sizeof(*assembly));
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s",
        kinematic_push ? "strand_pair_kinematic_push_v1" : "cloth_folded_self_contact_v1");
    assembly->gravity_y_m_per_s2 = -9.81;
    assembly->linear_damping_n_s_per_m = 0.18;
    assembly->constraint_iterations = 12u;
    assembly->contact_iterations = 4u;
    assembly->particle_contact_radius_m = 0.08;
    assembly->self_contact_enabled = true;
    assembly->node_count = 4u;
    for (node = 0u; node < assembly->node_count; ++node) {
        (void)snprintf(assembly->nodes[node].id, sizeof(assembly->nodes[node].id), "fold_%zu", node);
        assembly->nodes[node].authored_x_m = x[node];
        assembly->nodes[node].authored_y_m = y[node];
        assembly->nodes[node].mass_kg = 0.075;
    }
    if (!add_distance(assembly, &index, "fold_stretch", 0u, 0u, 2u,
            CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.04) ||
        !add_distance(assembly, &index, "fold_stretch", 1u, 1u, 3u,
            CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.04)) return false;
    for (node = 0u; node < 2u; ++node) {
        ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index++];
        (void)snprintf(constraint->id, sizeof(constraint->id), "fold_attachment_%zu", node);
        constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
        constraint->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT;
        constraint->node_a_index = (uint32_t)node;
        constraint->target_x_m = x[node];
        constraint->target_y_m = y[node];
    }
    assembly->constraint_count = index;
    assembly->static_collider_count = 1u;
    (void)snprintf(assembly->static_colliders[0].id, sizeof(assembly->static_colliders[0].id), "%s", "fold_floor");
    assembly->static_colliders[0].kind = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;
    assembly->static_colliders[0].center_y_m = 0.40;
    assembly->static_colliders[0].half_width_m = 0.70;
    assembly->static_colliders[0].half_height_m = 0.06;
    assembly->static_colliders[0].friction = 0.45;
    if (kinematic_push) {
        ConnectedMechanicsDynamicKinematicBody *body = &assembly->kinematic_bodies[0];
        assembly->kinematic_body_count = 1u;
        (void)snprintf(body->id, sizeof(body->id), "%s", "fold_push_disc");
        body->authored_x_m = -0.55;
        body->authored_y_m = 0.90;
        body->velocity_x_m_per_s = 0.45;
        body->radius_m = 0.09;
        body->friction = 0.25;
    }
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_cloth_seed_folded_strip_self_contact(ConnectedMechanicsDynamicAssembly *assembly) {
    return seed_folded_strip(assembly, false);
}

bool connected_mechanics_sim_strand_seed_hanging_pair_kinematic_push(ConnectedMechanicsDynamicAssembly *assembly) {
    return seed_folded_strip(assembly, true);
}

bool connected_mechanics_sim_cloth_seed_dense_stretch_grid(ConnectedMechanicsDynamicAssembly *assembly) {
    const size_t rows = 4u, columns = 4u;
    const double spacing = 0.16;
    size_t row, column, index = 0u, ordinal = 0u;
    if (assembly == NULL) return false;
    memset(assembly, 0, sizeof(*assembly));
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "cloth_dense_grid_v1");
    assembly->gravity_y_m_per_s2 = -9.81; assembly->linear_damping_n_s_per_m = 0.20;
    assembly->particle_contact_radius_m = 0.026; assembly->constraint_iterations = 18u;
    assembly->contact_iterations = 4u; assembly->self_contact_enabled = true;
    assembly->node_count = rows * columns;
    for (row = 0u; row < rows; ++row) for (column = 0u; column < columns; ++column) {
        uint32_t node = (uint32_t)(row * columns + column);
        (void)snprintf(assembly->nodes[node].id, sizeof(assembly->nodes[node].id), "dense_%zu_%zu", row, column);
        assembly->nodes[node].authored_x_m = ((double)column - 1.5) * spacing;
        assembly->nodes[node].authored_y_m = 1.32 - (double)row * spacing;
        assembly->nodes[node].mass_kg = 0.050;
    }
    for (row = 0u; row < rows; ++row) for (column = 0u; column + 1u < columns; ++column)
        if (!add_distance(assembly, &index, "dense_h", ordinal++, (uint32_t)(row * columns + column),
                (uint32_t)(row * columns + column + 1u), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.06)) return false;
    for (column = 0u; column < columns; ++column) for (row = 0u; row + 1u < rows; ++row)
        if (!add_distance(assembly, &index, "dense_v", ordinal++, (uint32_t)(row * columns + column),
                (uint32_t)((row + 1u) * columns + column), CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH, 0.06)) return false;
    for (column = 0u; column < columns; column += columns - 1u) {
        ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index++];
        (void)snprintf(constraint->id, sizeof(constraint->id), "dense_pin_%zu", column);
        constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
        constraint->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT;
        constraint->node_a_index = (uint32_t)column;
        constraint->target_x_m = assembly->nodes[column].authored_x_m;
        constraint->target_y_m = assembly->nodes[column].authored_y_m;
    }
    assembly->constraint_count = index;
    return index == 26u && connected_mechanics_sim_dynamic_assembly_validate(assembly);
}
