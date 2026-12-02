#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <stdio.h>
#include <string.h>

#define CMS_AUTHORING_REQUEST_CAPACITY 4096u

static void set_result(ConnectedMechanicsAuthoringResult *result,
                       ConnectedMechanicsAuthoringCode code, const char *message,
                       size_t operations) {
    if (result == NULL) return;
    result->code = code;
    result->operation_count = operations;
    (void)snprintf(result->message, sizeof(result->message), "%s", message);
}

static bool copy_id(char *destination, size_t capacity, const char *source) {
    int written;
    if (destination == NULL || source == NULL || source[0] == '\0') return false;
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

bool connected_mechanics_sim_dynamic_find_node(
    const ConnectedMechanicsDynamicAssembly *assembly, const char *id, size_t *index_out) {
    size_t index;
    if (assembly == NULL || id == NULL) return false;
    for (index = 0u; index < assembly->node_count; ++index) {
        if (strcmp(assembly->nodes[index].id, id) == 0) {
            if (index_out != NULL) *index_out = index;
            return true;
        }
    }
    return false;
}

bool connected_mechanics_sim_dynamic_find_connector(
    const ConnectedMechanicsDynamicAssembly *assembly, const char *id, size_t *index_out) {
    size_t index;
    if (assembly == NULL || id == NULL) return false;
    for (index = 0u; index < assembly->connector_count; ++index) {
        if (strcmp(assembly->connectors[index].id, id) == 0) {
            if (index_out != NULL) *index_out = index;
            return true;
        }
    }
    return false;
}

static bool parse_bool(unsigned int value, bool *out) {
    if (out == NULL || value > 1u) return false;
    *out = value != 0u;
    return true;
}

static bool execute_line(ConnectedMechanicsDynamicAssembly *assembly, const char *line,
                         ConnectedMechanicsAuthoringCode *failure) {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char other_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char node_b_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    size_t index;
    size_t other_index;
    double a, b, c, d;
    unsigned int fixed;
    if (sscanf(line, "set_gravity,%lf,%lf", &a, &b) == 2) {
        assembly->gravity_x_m_per_s2 = a; assembly->gravity_y_m_per_s2 = b; return true;
    }
    if (sscanf(line, "add_node,%31[^,],%lf,%lf,%lf,%u", id, &a, &b, &c, &fixed) == 5) {
        if (assembly->node_count >= CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY) {
            *failure = CONNECTED_MECHANICS_AUTHORING_CAPACITY_EXCEEDED; return false;
        }
        if (connected_mechanics_sim_dynamic_find_node(assembly, id, NULL) || !parse_bool(fixed, &assembly->nodes[assembly->node_count].fixed) ||
            !copy_id(assembly->nodes[assembly->node_count].id, sizeof(assembly->nodes[assembly->node_count].id), id)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        assembly->nodes[assembly->node_count].authored_x_m = a;
        assembly->nodes[assembly->node_count].authored_y_m = b;
        assembly->nodes[assembly->node_count].mass_kg = c;
        assembly->node_count += 1u;
        return true;
    }
    if (sscanf(line, "set_node,%31[^,],%lf,%lf,%lf,%u", id, &a, &b, &c, &fixed) == 5) {
        if (!connected_mechanics_sim_dynamic_find_node(assembly, id, &index) || !parse_bool(fixed, &assembly->nodes[index].fixed)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        assembly->nodes[index].authored_x_m = a; assembly->nodes[index].authored_y_m = b;
        assembly->nodes[index].mass_kg = c; return true;
    }
    if (sscanf(line, "set_load,%31[^,],%lf,%lf", id, &a, &b) == 3) {
        if (!connected_mechanics_sim_dynamic_find_node(assembly, id, &index)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        assembly->nodes[index].external_force_x_n = a; assembly->nodes[index].external_force_y_n = b; return true;
    }
    if (sscanf(line, "add_connector,%31[^,],%31[^,],%31[^,],%lf,%lf,%lf,%lf", id, other_id, node_b_id, &a, &b, &c, &d) == 7) {
        if (assembly->connector_count >= CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY) {
            *failure = CONNECTED_MECHANICS_AUTHORING_CAPACITY_EXCEEDED; return false;
        }
        if (connected_mechanics_sim_dynamic_find_connector(assembly, id, NULL) ||
            !connected_mechanics_sim_dynamic_find_node(assembly, other_id, &index) ||
            !connected_mechanics_sim_dynamic_find_node(assembly, node_b_id, &other_index) ||
            !copy_id(assembly->connectors[assembly->connector_count].id,
                     sizeof(assembly->connectors[assembly->connector_count].id), id)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        assembly->connectors[assembly->connector_count].node_a_index = (uint32_t)index;
        assembly->connectors[assembly->connector_count].node_b_index = (uint32_t)other_index;
        assembly->connectors[assembly->connector_count].rest_length_m = a;
        assembly->connectors[assembly->connector_count].stiffness_n_per_m = b;
        assembly->connectors[assembly->connector_count].damping_n_s_per_m = c;
        assembly->connectors[assembly->connector_count].extension_limit_m = d;
        assembly->connector_count += 1u;
        return true;
    }
    if (sscanf(line, "set_connector,%31[^,],%lf,%lf,%lf,%lf", id, &a, &b, &c, &d) == 5) {
        if (!connected_mechanics_sim_dynamic_find_connector(assembly, id, &index)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        assembly->connectors[index].rest_length_m = a;
        assembly->connectors[index].stiffness_n_per_m = b;
        assembly->connectors[index].damping_n_s_per_m = c;
        assembly->connectors[index].extension_limit_m = d;
        return true;
    }
    if (sscanf(line, "remove_connector,%31[^,]", id) == 1) {
        if (!connected_mechanics_sim_dynamic_find_connector(assembly, id, &index)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        memmove(&assembly->connectors[index], &assembly->connectors[index + 1u],
                (assembly->connector_count - index - 1u) * sizeof(assembly->connectors[0]));
        assembly->connector_count -= 1u;
        return true;
    }
    if (sscanf(line, "remove_node,%31[^,]", id) == 1) {
        size_t connector;
        if (!connected_mechanics_sim_dynamic_find_node(assembly, id, &index)) {
            *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST; return false;
        }
        for (connector = 0u; connector < assembly->connector_count; ++connector) {
            if (assembly->connectors[connector].node_a_index == index || assembly->connectors[connector].node_b_index == index) {
                *failure = CONNECTED_MECHANICS_AUTHORING_VALIDATION_FAILED; return false;
            }
        }
        memmove(&assembly->nodes[index], &assembly->nodes[index + 1u],
                (assembly->node_count - index - 1u) * sizeof(assembly->nodes[0]));
        assembly->node_count -= 1u;
        return true;
    }
    *failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST;
    return false;
}

bool connected_mechanics_sim_dynamic_authoring_apply_request(
    const ConnectedMechanicsDynamicAssembly *source, const char *request,
    ConnectedMechanicsDynamicAssembly *result, ConnectedMechanicsAuthoringResult *authoring_result) {
    char buffer[CMS_AUTHORING_REQUEST_CAPACITY];
    char *line;
    char *save = NULL;
    ConnectedMechanicsDynamicAssembly candidate;
    ConnectedMechanicsAuthoringCode failure = CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST;
    size_t operation_count = 0u;
    if (source == NULL || request == NULL || result == NULL || !connected_mechanics_sim_dynamic_assembly_validate(source) ||
        strlen(request) >= sizeof(buffer)) {
        set_result(authoring_result, CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST, "invalid request input", 0u); return false;
    }
    candidate = *source;
    (void)snprintf(buffer, sizeof(buffer), "%s", request);
    line = strtok_r(buffer, "\r\n", &save);
    if (line == NULL || strcmp(line, "CMS_AUTHORING_REQUEST 1.0") != 0) {
        set_result(authoring_result, CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST, "missing CMS authoring request header", 0u); return false;
    }
    while ((line = strtok_r(NULL, "\r\n", &save)) != NULL) {
        if (line[0] == '\0' || line[0] == '#') continue;
        if (!execute_line(&candidate, line, &failure)) {
            set_result(authoring_result, failure, "operation rejected; source preserved", operation_count); return false;
        }
        operation_count += 1u;
    }
    if (operation_count == 0u || !connected_mechanics_sim_dynamic_assembly_validate(&candidate)) {
        set_result(authoring_result, CONNECTED_MECHANICS_AUTHORING_VALIDATION_FAILED, "candidate assembly failed validation", operation_count); return false;
    }
    (void)copy_id(candidate.fixture_id, sizeof(candidate.fixture_id), "authored_custom_v1");
    *result = candidate;
    set_result(authoring_result, CONNECTED_MECHANICS_AUTHORING_OK, "ok", operation_count);
    return true;
}

const char *connected_mechanics_sim_authoring_code_name(ConnectedMechanicsAuthoringCode code) {
    switch (code) {
        case CONNECTED_MECHANICS_AUTHORING_OK: return "ok";
        case CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST: return "invalid_request";
        case CONNECTED_MECHANICS_AUTHORING_VALIDATION_FAILED: return "validation_failed";
        case CONNECTED_MECHANICS_AUTHORING_CAPACITY_EXCEEDED: return "capacity_exceeded";
        default: return "unknown";
    }
}
