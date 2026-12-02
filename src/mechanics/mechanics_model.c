#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool copy_id(char *destination, size_t capacity, const char *source) {
    int written;
    if (destination == NULL || capacity == 0u || source == NULL || source[0] == '\0') {
        return false;
    }
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

static bool id_is_valid(const char *id) {
    return id != NULL && id[0] != '\0' && strchr(id, '\n') == NULL &&
           strchr(id, '=') == NULL && strchr(id, ' ') == NULL;
}

static bool ids_are_unique(const char *const *ids, size_t count) {
    size_t index;
    size_t other;
    for (index = 0u; index < count; ++index) {
        if (!id_is_valid(ids[index])) {
            return false;
        }
        for (other = index + 1u; other < count; ++other) {
            if (strcmp(ids[index], ids[other]) == 0) {
                return false;
            }
        }
    }
    return true;
}

static bool material_exists(const ConnectedMechanicsModel *model, const char *id) {
    size_t index;
    for (index = 0u; index < model->material_count; ++index) {
        if (strcmp(model->materials[index].id, id) == 0) return true;
    }
    return false;
}

static bool section_exists(const ConnectedMechanicsModel *model, const char *id) {
    size_t index;
    for (index = 0u; index < model->section_count; ++index) {
        if (strcmp(model->sections[index].id, id) == 0) return true;
    }
    return false;
}

static bool experiment_exists(const ConnectedMechanicsModel *model, const char *id) {
    size_t index;
    for (index = 0u; index < model->experiment_count; ++index) {
        if (strcmp(model->experiments[index].id, id) == 0) return true;
    }
    return false;
}

static bool node_exists(const ConnectedMechanicsModel *model,
                        const char *experiment_id,
                        const char *id) {
    size_t index;
    for (index = 0u; index < model->node_count; ++index) {
        if (strcmp(model->nodes[index].experiment_id, experiment_id) == 0 &&
            strcmp(model->nodes[index].id, id) == 0) return true;
    }
    return false;
}

void connected_mechanics_sim_model_init(ConnectedMechanicsModel *model) {
    if (model != NULL) memset(model, 0, sizeof(*model));
}

bool connected_mechanics_sim_model_validate(const ConnectedMechanicsModel *model) {
    const char *ids[CONNECTED_MECHANICS_MEMBER_CAPACITY];
    size_t index;
    if (model == NULL || model->material_count > CONNECTED_MECHANICS_MATERIAL_CAPACITY ||
        model->section_count > CONNECTED_MECHANICS_SECTION_CAPACITY ||
        model->node_count > CONNECTED_MECHANICS_NODE_CAPACITY ||
        model->member_count > CONNECTED_MECHANICS_MEMBER_CAPACITY ||
        model->support_count > CONNECTED_MECHANICS_SUPPORT_CAPACITY ||
        model->load_count > CONNECTED_MECHANICS_LOAD_CAPACITY ||
        model->experiment_count > CONNECTED_MECHANICS_EXPERIMENT_CAPACITY) return false;
    for (index = 0u; index < model->material_count; ++index) {
        const ConnectedMechanicsMaterial *item = &model->materials[index];
        ids[index] = item->id;
        if (!isfinite(item->youngs_modulus_pa) || item->youngs_modulus_pa <= 0.0 ||
            !isfinite(item->density_kg_per_m3) || item->density_kg_per_m3 <= 0.0 ||
            !isfinite(item->allowable_stress_pa) || item->allowable_stress_pa <= 0.0) return false;
    }
    if (!ids_are_unique(ids, model->material_count)) return model->material_count == 0u;
    for (index = 0u; index < model->section_count; ++index) {
        const ConnectedMechanicsSection *item = &model->sections[index];
        ids[index] = item->id;
        if (!isfinite(item->width_m) || item->width_m <= 0.0 ||
            !isfinite(item->height_m) || item->height_m <= 0.0) return false;
    }
    if (!ids_are_unique(ids, model->section_count)) return model->section_count == 0u;
    for (index = 0u; index < model->experiment_count; ++index) ids[index] = model->experiments[index].id;
    if (!ids_are_unique(ids, model->experiment_count)) return model->experiment_count == 0u;
    for (index = 0u; index < model->node_count; ++index) {
        const ConnectedMechanicsNode *item = &model->nodes[index];
        if (!id_is_valid(item->id) || !experiment_exists(model, item->experiment_id) ||
            !isfinite(item->x_m) || !isfinite(item->y_m)) return false;
    }
    for (index = 0u; index < model->member_count; ++index) {
        const ConnectedMechanicsMember *item = &model->members[index];
        if (!id_is_valid(item->id) || !experiment_exists(model, item->experiment_id) ||
            !node_exists(model, item->experiment_id, item->node_a_id) ||
            !node_exists(model, item->experiment_id, item->node_b_id) ||
            strcmp(item->node_a_id, item->node_b_id) == 0 ||
            !material_exists(model, item->material_id) || !section_exists(model, item->section_id)) return false;
    }
    for (index = 0u; index < model->support_count; ++index) {
        const ConnectedMechanicsSupport *item = &model->supports[index];
        if (!id_is_valid(item->id) || !experiment_exists(model, item->experiment_id) ||
            !node_exists(model, item->experiment_id, item->node_id) ||
            item->kind < CONNECTED_MECHANICS_SUPPORT_FIXED || item->kind > CONNECTED_MECHANICS_SUPPORT_ROLLER_Y) return false;
    }
    for (index = 0u; index < model->load_count; ++index) {
        const ConnectedMechanicsPointLoad *item = &model->loads[index];
        if (!id_is_valid(item->id) || !experiment_exists(model, item->experiment_id) ||
            !node_exists(model, item->experiment_id, item->node_id) ||
            !isfinite(item->force_x_n) || !isfinite(item->force_y_n) || !isfinite(item->moment_z_nm)) return false;
    }
    return true;
}

static bool add_experiment(ConnectedMechanicsModel *model, const char *id, const char *name) {
    ConnectedMechanicsExperiment *item;
    if (model == NULL || model->experiment_count >= CONNECTED_MECHANICS_EXPERIMENT_CAPACITY) return false;
    item = &model->experiments[model->experiment_count++];
    return copy_id(item->id, sizeof(item->id), id) && copy_id(item->name, sizeof(item->name), name);
}

static bool add_material(ConnectedMechanicsModel *model, const char *id, const char *name,
                         double modulus, double density, double allowable) {
    ConnectedMechanicsMaterial *item;
    if (model == NULL || model->material_count >= CONNECTED_MECHANICS_MATERIAL_CAPACITY) return false;
    item = &model->materials[model->material_count++];
    item->youngs_modulus_pa = modulus; item->density_kg_per_m3 = density; item->allowable_stress_pa = allowable;
    return copy_id(item->id, sizeof(item->id), id) && copy_id(item->name, sizeof(item->name), name);
}

static bool add_section(ConnectedMechanicsModel *model, const char *id, const char *name,
                        double width, double height) {
    ConnectedMechanicsSection *item;
    if (model == NULL || model->section_count >= CONNECTED_MECHANICS_SECTION_CAPACITY) return false;
    item = &model->sections[model->section_count++]; item->width_m = width; item->height_m = height;
    return copy_id(item->id, sizeof(item->id), id) && copy_id(item->name, sizeof(item->name), name);
}

static bool add_span_variant(ConnectedMechanicsModel *model, const char *experiment_id,
                             const char *material_id, const char *section_id, double x_offset) {
    ConnectedMechanicsNode *nodes;
    ConnectedMechanicsMember *members;
    ConnectedMechanicsSupport *supports;
    ConnectedMechanicsPointLoad *load;
    char text[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    if (model == NULL || model->node_count + 3u > CONNECTED_MECHANICS_NODE_CAPACITY ||
        model->member_count + 2u > CONNECTED_MECHANICS_MEMBER_CAPACITY ||
        model->support_count + 2u > CONNECTED_MECHANICS_SUPPORT_CAPACITY ||
        model->load_count >= CONNECTED_MECHANICS_LOAD_CAPACITY) return false;
    nodes = &model->nodes[model->node_count];
    memset(nodes, 0, sizeof(*nodes) * 3u);
    (void)snprintf(text, sizeof(text), "%s.left", experiment_id);
    if (!copy_id(nodes[0].id, sizeof(nodes[0].id), text) || !copy_id(nodes[0].experiment_id, sizeof(nodes[0].experiment_id), experiment_id)) return false;
    nodes[0].x_m = x_offset; nodes[0].y_m = 0.0;
    (void)snprintf(text, sizeof(text), "%s.mid", experiment_id);
    if (!copy_id(nodes[1].id, sizeof(nodes[1].id), text) || !copy_id(nodes[1].experiment_id, sizeof(nodes[1].experiment_id), experiment_id)) return false;
    nodes[1].x_m = x_offset + 2.0; nodes[1].y_m = 0.0;
    (void)snprintf(text, sizeof(text), "%s.right", experiment_id);
    if (!copy_id(nodes[2].id, sizeof(nodes[2].id), text) || !copy_id(nodes[2].experiment_id, sizeof(nodes[2].experiment_id), experiment_id)) return false;
    nodes[2].x_m = x_offset + 4.0; nodes[2].y_m = 0.0; model->node_count += 3u;
    members = &model->members[model->member_count]; memset(members, 0, sizeof(*members) * 2u);
    (void)snprintf(text, sizeof(text), "%s.member_a", experiment_id);
    if (!copy_id(members[0].id, sizeof(members[0].id), text) || !copy_id(members[0].experiment_id, sizeof(members[0].experiment_id), experiment_id) ||
        !copy_id(members[0].node_a_id, sizeof(members[0].node_a_id), nodes[0].id) || !copy_id(members[0].node_b_id, sizeof(members[0].node_b_id), nodes[1].id) ||
        !copy_id(members[0].material_id, sizeof(members[0].material_id), material_id) || !copy_id(members[0].section_id, sizeof(members[0].section_id), section_id)) return false;
    (void)snprintf(text, sizeof(text), "%s.member_b", experiment_id);
    if (!copy_id(members[1].id, sizeof(members[1].id), text) || !copy_id(members[1].experiment_id, sizeof(members[1].experiment_id), experiment_id) ||
        !copy_id(members[1].node_a_id, sizeof(members[1].node_a_id), nodes[1].id) || !copy_id(members[1].node_b_id, sizeof(members[1].node_b_id), nodes[2].id) ||
        !copy_id(members[1].material_id, sizeof(members[1].material_id), material_id) || !copy_id(members[1].section_id, sizeof(members[1].section_id), section_id)) return false;
    model->member_count += 2u;
    supports = &model->supports[model->support_count]; memset(supports, 0, sizeof(*supports) * 2u);
    (void)snprintf(text, sizeof(text), "%s.pin", experiment_id);
    if (!copy_id(supports[0].id, sizeof(supports[0].id), text) || !copy_id(supports[0].experiment_id, sizeof(supports[0].experiment_id), experiment_id) || !copy_id(supports[0].node_id, sizeof(supports[0].node_id), nodes[0].id)) return false;
    supports[0].kind = CONNECTED_MECHANICS_SUPPORT_PIN;
    (void)snprintf(text, sizeof(text), "%s.roller", experiment_id);
    if (!copy_id(supports[1].id, sizeof(supports[1].id), text) || !copy_id(supports[1].experiment_id, sizeof(supports[1].experiment_id), experiment_id) || !copy_id(supports[1].node_id, sizeof(supports[1].node_id), nodes[2].id)) return false;
    supports[1].kind = CONNECTED_MECHANICS_SUPPORT_ROLLER_Y; model->support_count += 2u;
    load = &model->loads[model->load_count++]; memset(load, 0, sizeof(*load));
    (void)snprintf(text, sizeof(text), "%s.center_load", experiment_id);
    return copy_id(load->id, sizeof(load->id), text) && copy_id(load->experiment_id, sizeof(load->experiment_id), experiment_id) &&
           copy_id(load->node_id, sizeof(load->node_id), nodes[1].id) && ((load->force_y_n = -5000.0) == -5000.0);
}

bool connected_mechanics_sim_model_seed_four_beams(ConnectedMechanicsModel *model) {
    if (model == NULL) return false;
    connected_mechanics_sim_model_init(model);
    return add_material(model, "spruce", "Spruce", 10e9, 450.0, 8e6) &&
           add_material(model, "pine", "Pine", 8e9, 500.0, 7e6) &&
           add_material(model, "oak", "Oak", 11e9, 750.0, 12e6) &&
           add_section(model, "standard", "50 x 150 mm", 0.05, 0.15) &&
           add_section(model, "tall", "50 x 200 mm", 0.05, 0.20) &&
           add_section(model, "wide", "80 x 150 mm", 0.08, 0.15) &&
           add_experiment(model, "spruce_standard", "Spruce Standard") &&
           add_experiment(model, "pine_tall", "Pine Tall") &&
           add_experiment(model, "oak_standard", "Oak Standard") &&
           add_experiment(model, "spruce_wide", "Spruce Wide") &&
           add_span_variant(model, "spruce_standard", "spruce", "standard", -10.0) &&
           add_span_variant(model, "pine_tall", "pine", "tall", -5.0) &&
           add_span_variant(model, "oak_standard", "oak", "standard", 0.0) &&
           add_span_variant(model, "spruce_wide", "spruce", "wide", 5.0) &&
           connected_mechanics_sim_model_validate(model);
}
