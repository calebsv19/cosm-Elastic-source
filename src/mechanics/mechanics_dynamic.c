#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#include "connected_mechanics_sim/mechanics/mechanics_surface_material.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool copy_id(char *destination, size_t capacity, const char *source) {
    int written;
    if (destination == NULL || source == NULL || capacity == 0u || source[0] == '\0') return false;
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

static bool valid_id(const char *id) {
    return id != NULL && id[0] != '\0' && strchr(id, ' ') == NULL && strchr(id, ',') == NULL;
}

static bool finite_runtime(const ConnectedMechanicsDynamicRuntime *runtime, size_t count) {
    size_t index;
    for (index = 0u; index < count; ++index) {
        const ConnectedMechanicsRuntimeNodeState *node = &runtime->nodes[index];
        if (!isfinite(node->position_x_m) || !isfinite(node->position_y_m) ||
            !isfinite(node->velocity_x_m_per_s) || !isfinite(node->velocity_y_m_per_s)) return false;
    }
    return true;
}

static void append_trail(const ConnectedMechanicsDynamicAssembly *assembly,
                         ConnectedMechanicsDynamicRuntime *runtime) {
    size_t node_index;
    size_t write_index;
    if (assembly == NULL || runtime == NULL) return;
    for (node_index = 0u; node_index < assembly->node_count; ++node_index) {
        if (!assembly->nodes[node_index].fixed) break;
    }
    if (node_index == assembly->node_count) return;
    if (runtime->trail_count == CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY) {
        memmove(runtime->trail_x_m, runtime->trail_x_m + 1u,
                (CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY - 1u) * sizeof(double));
        memmove(runtime->trail_y_m, runtime->trail_y_m + 1u,
                (CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY - 1u) * sizeof(double));
        runtime->trail_count -= 1u;
    }
    write_index = runtime->trail_count++;
    runtime->trail_x_m[write_index] = runtime->nodes[node_index].position_x_m;
    runtime->trail_y_m[write_index] = runtime->nodes[node_index].position_y_m;
}

void connected_mechanics_sim_dynamic_assembly_init(ConnectedMechanicsDynamicAssembly *assembly) {
    if (assembly != NULL) memset(assembly, 0, sizeof(*assembly));
}

bool connected_mechanics_sim_dynamic_assembly_validate(const ConnectedMechanicsDynamicAssembly *assembly) {
    size_t index;
    size_t other;
    if (assembly == NULL || assembly->node_count == 0u ||
        assembly->node_count > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
        assembly->connector_count > CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY ||
        assembly->constraint_count > CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY ||
        assembly->static_collider_count > CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY ||
        assembly->kinematic_body_count > CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY ||
        !valid_id(assembly->fixture_id) ||
        !isfinite(assembly->gravity_x_m_per_s2) || !isfinite(assembly->gravity_y_m_per_s2) ||
        !isfinite(assembly->mass_decay_per_s) || assembly->mass_decay_per_s<0 || assembly->mass_decay_per_s>10 ||
        !isfinite(assembly->linear_damping_n_s_per_m) || assembly->linear_damping_n_s_per_m < 0.0 ||
        !isfinite(assembly->wind_amplitude_n) || assembly->wind_amplitude_n < 0.0 ||
        !isfinite(assembly->wind_frequency_rad_per_s) || assembly->wind_frequency_rad_per_s < 0.0 ||
        !isfinite(assembly->particle_contact_radius_m) || assembly->particle_contact_radius_m < 0.0 ||
        assembly->friction_policy > 1u || assembly->momentum_policy > 1u || assembly->constraint_iterations > 64u || assembly->contact_iterations > 32u) return false;
    if(!connected_mechanics_sim_contact_bindings_validate(&assembly->contact_materials,assembly->node_count,assembly->static_collider_count,assembly->kinematic_body_count))return false;
    for (index = 0u; index < assembly->node_count; ++index) {
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        if (!valid_id(node->id) || !isfinite(node->authored_x_m) || !isfinite(node->authored_y_m) ||
            !isfinite(node->mass_kg) || node->mass_kg <= 0.0 ||
            !isfinite(node->external_force_x_n) || !isfinite(node->external_force_y_n)) return false;
        for (other = index + 1u; other < assembly->node_count; ++other) {
            if (strcmp(node->id, assembly->nodes[other].id) == 0) return false;
        }
    }
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        if (!valid_id(connector->id) || connector->node_a_index >= assembly->node_count ||
            connector->node_b_index >= assembly->node_count || connector->node_a_index == connector->node_b_index ||
            !isfinite(connector->rest_length_m) || connector->rest_length_m <= 0.0 ||
            !isfinite(connector->stiffness_n_per_m) || connector->stiffness_n_per_m <= 0.0 ||
            !isfinite(connector->damping_n_s_per_m) || connector->damping_n_s_per_m < 0.0 ||
            !isfinite(connector->extension_limit_m) || connector->extension_limit_m < 0.0) return false;
        for (other = index + 1u; other < assembly->connector_count; ++other) {
            const ConnectedMechanicsSpringDamper *other_connector = &assembly->connectors[other];
            if (strcmp(connector->id, other_connector->id) == 0) return false;
            if ((connector->node_a_index == other_connector->node_a_index &&
                 connector->node_b_index == other_connector->node_b_index) ||
                (connector->node_a_index == other_connector->node_b_index &&
                 connector->node_b_index == other_connector->node_a_index)) return false;
        }
    }
    for (index = 0u; index < assembly->constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index];
        if (!valid_id(constraint->id) || constraint->node_a_index >= assembly->node_count ||
            constraint->family >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_COUNT ||
            !isfinite(constraint->compliance_m_per_n) || constraint->compliance_m_per_n < 0.0) return false;
        if(constraint->kind>=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION &&
            (constraint->target_x_m!=0 || constraint->target_y_m!=0 ||
             (constraint->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION && (constraint->node_c_index!=0 || constraint->rest_area_m2!=0)) ||
             (constraint->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE && constraint->rest_length_m!=0)))return false;
        if (constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT) {
            if (!isfinite(constraint->target_x_m) || !isfinite(constraint->target_y_m)) return false;
        } else if ((constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE || constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION)) {
            if (constraint->node_b_index >= assembly->node_count ||
                constraint->node_a_index == constraint->node_b_index ||
                !isfinite(constraint->rest_length_m) || constraint->rest_length_m <= 1e-9) return false;
        } else if (constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA) {
            if (constraint->node_b_index >= assembly->node_count ||
                constraint->node_c_index >= assembly->node_count ||
                constraint->node_a_index == constraint->node_b_index ||
                constraint->node_a_index == constraint->node_c_index ||
                constraint->node_b_index == constraint->node_c_index ||
                !isfinite(constraint->rest_area_m2) || constraint->rest_area_m2 <= 1e-9) return false;
        } else if (constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE) {
            if (constraint->node_b_index >= assembly->node_count || constraint->node_c_index >= assembly->node_count ||
                constraint->node_a_index == constraint->node_b_index || constraint->node_a_index == constraint->node_c_index ||
                constraint->node_b_index == constraint->node_c_index || !isfinite(constraint->rest_angle_rad) ||
                fabs(constraint->rest_angle_rad) > 3.141592653589793) return false;
            const ConnectedMechanicsDynamicNode *a=&assembly->nodes[constraint->node_a_index],
                *b=&assembly->nodes[constraint->node_b_index],*c=&assembly->nodes[constraint->node_c_index];
            if(hypot(b->authored_x_m-a->authored_x_m,b->authored_y_m-a->authored_y_m)<1e-9 ||
                hypot(c->authored_x_m-b->authored_x_m,c->authored_y_m-b->authored_y_m)<1e-9) return false;
        } else return false;
        for (other = index + 1u; other < assembly->constraint_count; ++other) {
            if (strcmp(constraint->id, assembly->constraints[other].id) == 0) return false;
        }
    }
    for (index = 0u; index < assembly->static_collider_count; ++index) {
        const ConnectedMechanicsDynamicStaticCollider *collider = &assembly->static_colliders[index];
        if (!valid_id(collider->id) || !isfinite(collider->center_x_m) ||
            !isfinite(collider->center_y_m) || !isfinite(collider->restitution) ||
            collider->restitution < 0.0 || !isfinite(collider->friction) || collider->friction < 0.0) {
            return false;
        }
        if ((collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE &&
             (!isfinite(collider->radius_m) || collider->radius_m <= 0.0)) ||
            (collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX &&
             (!isfinite(collider->half_width_m) || collider->half_width_m <= 0.0 ||
              !isfinite(collider->half_height_m) || collider->half_height_m <= 0.0)) ||
            (collider->kind != CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE &&
             collider->kind != CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX)) {
            return false;
        }
        for (other = index + 1u; other < assembly->static_collider_count; ++other) {
            if (strcmp(collider->id, assembly->static_colliders[other].id) == 0) return false;
        }
    }
    for (index = 0u; index < assembly->kinematic_body_count; ++index) {
        const ConnectedMechanicsDynamicKinematicBody *body = &assembly->kinematic_bodies[index];
        if (!valid_id(body->id) || !isfinite(body->authored_x_m) || !isfinite(body->authored_y_m) ||
            !isfinite(body->velocity_x_m_per_s) || !isfinite(body->velocity_y_m_per_s) ||
            !isfinite(body->radius_m) || body->radius_m <= 0.0 || !isfinite(body->restitution) ||
            body->restitution < 0.0 || !isfinite(body->friction) || body->friction < 0.0) return false;
    }
    if ((assembly->static_collider_count > 0u || assembly->kinematic_body_count > 0u ||
         assembly->self_contact_enabled) &&
        (assembly->particle_contact_radius_m <= 0.0 || assembly->contact_iterations == 0u)) return false;
    return connected_mechanics_sim_surface_material_consistent(assembly);
}

static bool seed_node(ConnectedMechanicsDynamicAssembly *assembly, size_t index,
                      const char *id, double x, double y, double mass, bool fixed) {
    ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
    node->authored_x_m = x; node->authored_y_m = y; node->mass_kg = mass; node->fixed = fixed;
    return copy_id(node->id, sizeof(node->id), id);
}

static bool seed_connector(ConnectedMechanicsDynamicAssembly *assembly, size_t index,
                           const char *id, uint32_t a, uint32_t b, double rest,
                           double stiffness, double damping) {
    ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
    connector->node_a_index = a; connector->node_b_index = b;
    connector->rest_length_m = rest; connector->stiffness_n_per_m = stiffness;
    connector->damping_n_s_per_m = damping; connector->extension_limit_m = 1.5;
    return copy_id(connector->id, sizeof(connector->id), id);
}

bool connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
    ConnectedMechanicsDynamicAssembly *assembly) {
    if (assembly == NULL) return false;
    connected_mechanics_sim_dynamic_assembly_init(assembly);
    assembly->node_count = 2u; assembly->connector_count = 1u;
    assembly->gravity_y_m_per_s2 = -9.81;
    return copy_id(assembly->fixture_id, sizeof(assembly->fixture_id), "vertical_spring_weight_v1") &&
           seed_node(assembly, 0u, "anchor", 0.0, 1.8, 1.0, true) &&
           seed_node(assembly, 1u, "weight", 0.0, 0.65, 1.0, false) &&
           seed_connector(assembly, 0u, "spring", 0u, 1u, 1.0, 35.0, 1.4) &&
           connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(
    ConnectedMechanicsDynamicAssembly *assembly) {
    if (assembly == NULL) return false;
    connected_mechanics_sim_dynamic_assembly_init(assembly);
    assembly->node_count = 3u; assembly->connector_count = 2u;
    assembly->gravity_y_m_per_s2 = -9.81;
    return copy_id(assembly->fixture_id, sizeof(assembly->fixture_id), "two_mass_chain_v1") &&
           seed_node(assembly, 0u, "anchor", 0.0, 2.1, 1.0, true) &&
           seed_node(assembly, 1u, "upper_mass", 0.0, 1.2, 0.75, false) &&
           seed_node(assembly, 2u, "lower_mass", 0.0, 0.3, 0.75, false) &&
           seed_connector(assembly, 0u, "upper_spring", 0u, 1u, 0.7, 32.0, 1.1) &&
           seed_connector(assembly, 1u, "lower_spring", 1u, 2u, 0.7, 32.0, 1.1) &&
           connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

static bool derive_measurements(const ConnectedMechanicsDynamicAssembly *assembly,
                                ConnectedMechanicsDynamicRuntime *runtime) {
    size_t index;
    double kinetic = 0.0;
    double potential = 0.0;
    double maximum_extension = 0.0;
    double maximum_force = 0.0;
    for (index = 0u; index < assembly->node_count; ++index) {
        const ConnectedMechanicsDynamicNode *authored = &assembly->nodes[index];
        const ConnectedMechanicsRuntimeNodeState *node = &runtime->nodes[index];
        kinetic += 0.5 * authored->mass_kg *
            (node->velocity_x_m_per_s * node->velocity_x_m_per_s + node->velocity_y_m_per_s * node->velocity_y_m_per_s);
        potential += -authored->mass_kg * assembly->gravity_y_m_per_s2 * node->position_y_m;
    }
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        const ConnectedMechanicsRuntimeConstraintState *state = &runtime->constraints[index];
        potential += 0.5 * connector->stiffness_n_per_m * state->extension_m * state->extension_m;
        if (fabs(state->extension_m) > maximum_extension) maximum_extension = fabs(state->extension_m);
        if (fabs(state->spring_force_n + state->damping_force_n) > maximum_force) maximum_force = fabs(state->spring_force_n + state->damping_force_n);
    }
    runtime->measurements.kinetic_energy_j = kinetic;
    runtime->measurements.potential_energy_j = potential;
    runtime->measurements.total_energy_j = kinetic + potential;
    runtime->measurements.maximum_extension_m = maximum_extension;
    runtime->measurements.maximum_force_n = maximum_force;
    if (maximum_extension > runtime->measurements.peak_extension_m) runtime->measurements.peak_extension_m = maximum_extension;
    if (maximum_force > runtime->measurements.peak_force_n) runtime->measurements.peak_force_n = maximum_force;
    runtime->measurements.settled = kinetic < 0.0005 && maximum_extension < 0.04;
    return isfinite(runtime->measurements.total_energy_j);
}

bool connected_mechanics_sim_dynamic_runtime_reset(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime) {
    size_t index;
    if (!connected_mechanics_sim_dynamic_assembly_validate(assembly) || runtime == NULL) return false;
    memset(runtime, 0, sizeof(*runtime));
    for (index = 0u; index < assembly->node_count; ++index) {
        runtime->nodes[index].position_x_m = assembly->nodes[index].authored_x_m;
        runtime->nodes[index].position_y_m = assembly->nodes[index].authored_y_m;
    }
    for (index = 0u; index < assembly->kinematic_body_count; ++index) {
        runtime->kinematic_bodies[index].position_x_m = assembly->kinematic_bodies[index].authored_x_m;
        runtime->kinematic_bodies[index].position_y_m = assembly->kinematic_bodies[index].authored_y_m;
        runtime->kinematic_bodies[index].velocity_x_m_per_s = assembly->kinematic_bodies[index].velocity_x_m_per_s;
        runtime->kinematic_bodies[index].velocity_y_m_per_s = assembly->kinematic_bodies[index].velocity_y_m_per_s;
    }
    append_trail(assembly, runtime);
    runtime->code = CONNECTED_MECHANICS_DYNAMIC_OK;
    (void)snprintf(runtime->message, sizeof(runtime->message), "%s", "ok");
    runtime->initialized = true;
    /* Populate connector measurements before the first visible frame. */
    return connected_mechanics_sim_dynamic_runtime_advance(assembly, runtime, 0.0);
}

bool connected_mechanics_sim_dynamic_runtime_advance(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime,
    double dt_seconds) {
    double force_x[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY] = {0.0};
    double force_y[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY] = {0.0};
    size_t index;
    if (!connected_mechanics_sim_dynamic_assembly_validate(assembly) || runtime == NULL ||
        !runtime->initialized || !isfinite(dt_seconds) || dt_seconds < 0.0 || dt_seconds > 0.1) return false;
    if(assembly->mass_decay_per_s>0 && dt_seconds>0)return false;
    for (index = 0u; index < assembly->node_count; ++index) {
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        force_x[index] = node->external_force_x_n + node->mass_kg * assembly->gravity_x_m_per_s2;
        force_y[index] = node->external_force_y_n + node->mass_kg * assembly->gravity_y_m_per_s2;
    }
    for (index = 0u; index < assembly->kinematic_body_count; ++index) {
        runtime->kinematic_bodies[index].position_x_m +=
            runtime->kinematic_bodies[index].velocity_x_m_per_s * dt_seconds;
        runtime->kinematic_bodies[index].position_y_m +=
            runtime->kinematic_bodies[index].velocity_y_m_per_s * dt_seconds;
    }
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        ConnectedMechanicsRuntimeNodeState *a = &runtime->nodes[connector->node_a_index];
        ConnectedMechanicsRuntimeNodeState *b = &runtime->nodes[connector->node_b_index];
        ConnectedMechanicsRuntimeConstraintState *state = &runtime->constraints[index];
        double dx = b->position_x_m - a->position_x_m;
        double dy = b->position_y_m - a->position_y_m;
        double length = sqrt(dx * dx + dy * dy);
        double nx;
        double ny;
        double relative_speed;
        double force;
        if (!isfinite(length) || length <= 1e-9) {
            runtime->code = CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE;
            (void)snprintf(runtime->message, sizeof(runtime->message), "%s", "connector has zero length");
            return false;
        }
        nx = dx / length; ny = dy / length;
        relative_speed = (b->velocity_x_m_per_s - a->velocity_x_m_per_s) * nx +
            (b->velocity_y_m_per_s - a->velocity_y_m_per_s) * ny;
        state->length_m = length;
        state->extension_m = length - connector->rest_length_m;
        state->relative_speed_m_per_s = relative_speed;
        state->spring_force_n = connector->stiffness_n_per_m * state->extension_m;
        state->damping_force_n = connector->damping_n_s_per_m * relative_speed;
        state->limit_exceeded = connector->extension_limit_m > 0.0 && fabs(state->extension_m) > connector->extension_limit_m;
        force = state->spring_force_n + state->damping_force_n;
        force_x[connector->node_a_index] += force * nx;
        force_y[connector->node_a_index] += force * ny;
        force_x[connector->node_b_index] -= force * nx;
        force_y[connector->node_b_index] -= force * ny;
    }
    if (dt_seconds > 0.0) {
        for (index = 0u; index < assembly->node_count; ++index) {
            const ConnectedMechanicsDynamicNode *authored = &assembly->nodes[index];
            ConnectedMechanicsRuntimeNodeState *node = &runtime->nodes[index];
            if (authored->fixed) {
                node->position_x_m = authored->authored_x_m; node->position_y_m = authored->authored_y_m;
                node->velocity_x_m_per_s = 0.0; node->velocity_y_m_per_s = 0.0;
            } else {
                node->velocity_x_m_per_s += force_x[index] / authored->mass_kg * dt_seconds;
                node->velocity_y_m_per_s += force_y[index] / authored->mass_kg * dt_seconds;
                node->position_x_m += node->velocity_x_m_per_s * dt_seconds;
                node->position_y_m += node->velocity_y_m_per_s * dt_seconds;
            }
        }
        runtime->measurements.simulation_time_s += dt_seconds;
        append_trail(assembly, runtime);
    }
    if (!finite_runtime(runtime, assembly->node_count) || !derive_measurements(assembly, runtime)) {
        runtime->code = CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE;
        (void)snprintf(runtime->message, sizeof(runtime->message), "%s", "non-finite dynamic state");
        return false;
    }
    runtime->code = CONNECTED_MECHANICS_DYNAMIC_OK;
    (void)snprintf(runtime->message, sizeof(runtime->message), "%s", "ok");
    return true;
}

const char *connected_mechanics_sim_dynamic_solve_code_name(ConnectedMechanicsDynamicSolveCode code) {
    switch (code) {
        case CONNECTED_MECHANICS_DYNAMIC_OK: return "ok";
        case CONNECTED_MECHANICS_DYNAMIC_INVALID_ASSEMBLY: return "invalid_assembly";
        case CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE: return "numeric_failure";
        default: return "unknown";
    }
}
