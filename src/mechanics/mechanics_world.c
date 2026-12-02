#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/mechanics/mechanics_momentum.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_contact.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static void capacity_readback(size_t particles, size_t connections, size_t constraints, size_t static_colliders,
                              ConnectedMechanicsWorldCapacityDiagnostics *capacity) {
    if (capacity == NULL) return;
    capacity->particle_count = particles;
    capacity->particle_capacity = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
    capacity->connection_count = connections;
    capacity->connection_capacity = CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY;
    capacity->force_slot_count = particles;
    capacity->force_slot_capacity = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
    capacity->constraint_count = constraints;
    capacity->constraint_capacity = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY;
    capacity->static_collider_count = static_colliders;
    capacity->static_collider_capacity = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY;
    capacity->self_contact_pair_capacity = CONNECTED_MECHANICS_DYNAMIC_SELF_CONTACT_PAIR_CAPACITY;
    capacity->within_capacity = particles <= capacity->particle_capacity &&
        connections <= capacity->connection_capacity &&
        particles <= capacity->force_slot_capacity && constraints <= capacity->constraint_capacity &&
        static_colliders <= capacity->static_collider_capacity;
}

static bool fail(ConnectedMechanicsWorldDiagnostics *diagnostics,
                 ConnectedMechanicsWorldCode code, const char *entity_id,
                 const char *message) {
    if (diagnostics != NULL) {
        diagnostics->code = code;
        (void)snprintf(diagnostics->entity_id, sizeof(diagnostics->entity_id), "%s",
                       entity_id != NULL ? entity_id : "");
        (void)snprintf(diagnostics->message, sizeof(diagnostics->message), "%s", message);
    }
    return false;
}

static void succeed(const ConnectedMechanicsCompiledWorld *world,
                    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    if (diagnostics == NULL) return;
    memset(diagnostics, 0, sizeof(*diagnostics));
    diagnostics->code = CONNECTED_MECHANICS_WORLD_OK;
    capacity_readback(world != NULL ? world->particle_count : 0u,
                      world != NULL ? world->connection_count : 0u,
                      world != NULL ? world->constraint_count : 0u,
                      world != NULL ? world->static_collider_count : 0u,
                      &diagnostics->capacity);
    (void)snprintf(diagnostics->message, sizeof(diagnostics->message), "%s", "ok");
}

static bool world_valid(const ConnectedMechanicsCompiledWorld *world) {
    return world != NULL && world->compiled &&
        connected_mechanics_sim_contact_bindings_validate(&world->contact_materials,world->particle_count,world->static_collider_count,world->kinematic_body_count) && isfinite(world->mass_decay_per_s) && world->mass_decay_per_s>=0 && world->mass_decay_per_s<=10 && world->particle_count > 0u &&
        world->particle_count <= CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY &&
        world->connection_count <= CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY &&
        world->constraint_count <= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY &&
        world->static_collider_count <= CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY;
}

bool connected_mechanics_sim_world_compile(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    ConnectedMechanicsCompiledWorld candidate;
    size_t index;
    if (world == NULL || assembly == NULL) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT, NULL,
                    "null world compile argument");
    }
    if (diagnostics != NULL) {
        memset(diagnostics, 0, sizeof(*diagnostics));
        capacity_readback(assembly->node_count, assembly->connector_count, assembly->constraint_count,
                          assembly->static_collider_count,
                          &diagnostics->capacity);
    }
    if (assembly->node_count > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
        assembly->connector_count > CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY ||
        assembly->constraint_count > CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY ||
        assembly->static_collider_count > CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_CAPACITY_EXCEEDED,
                    assembly->fixture_id, "authored assembly exceeds runtime world capacity");
    }
    if (!connected_mechanics_sim_dynamic_assembly_validate(assembly)) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY,
                    assembly->fixture_id, "authored assembly validation failed");
    }
    memset(&candidate, 0, sizeof(candidate));
    (void)snprintf(candidate.source_fixture_id, sizeof(candidate.source_fixture_id),
                   "%s", assembly->fixture_id);
    candidate.gravity_x_m_per_s2 = assembly->gravity_x_m_per_s2;
    candidate.gravity_y_m_per_s2 = assembly->gravity_y_m_per_s2;
    candidate.linear_damping_n_s_per_m = assembly->linear_damping_n_s_per_m;
    candidate.mass_decay_per_s=assembly->mass_decay_per_s;
    candidate.wind_amplitude_n = assembly->wind_amplitude_n;
    candidate.wind_frequency_rad_per_s = assembly->wind_frequency_rad_per_s;
    candidate.particle_count = assembly->node_count;
    candidate.connection_count = assembly->connector_count;
    candidate.constraint_count = assembly->constraint_count;
    candidate.static_collider_count = assembly->static_collider_count;
    candidate.kinematic_body_count = assembly->kinematic_body_count;
    candidate.particle_contact_radius_m = assembly->particle_contact_radius_m;
    candidate.momentum_policy = assembly->momentum_policy;
    candidate.friction_policy = assembly->friction_policy;
    candidate.contact_materials = assembly->contact_materials;
    candidate.constraint_iterations = assembly->constraint_iterations == 0u ? 8u :
        assembly->constraint_iterations;
    candidate.contact_iterations = assembly->contact_iterations;
    candidate.self_contact_enabled = assembly->self_contact_enabled;
    for (index = 0u; index < candidate.particle_count; ++index) {
        const ConnectedMechanicsDynamicNode *source = &assembly->nodes[index];
        ConnectedMechanicsWorldParticle *particle = &candidate.particles[index];
        (void)snprintf(particle->id, sizeof(particle->id), "%s", source->id);
        particle->authored_x_m = source->authored_x_m;
        particle->authored_y_m = source->authored_y_m;
        particle->mass_kg = source->mass_kg;
        particle->external_force_x_n = source->external_force_x_n;
        particle->external_force_y_n = source->external_force_y_n;
        particle->fixed = source->fixed;
    }
    for (index = 0u; index < candidate.connection_count; ++index) {
        const ConnectedMechanicsSpringDamper *source = &assembly->connectors[index];
        ConnectedMechanicsWorldConnection *connection = &candidate.connections[index];
        (void)snprintf(connection->id, sizeof(connection->id), "%s", source->id);
        connection->kind = CONNECTED_MECHANICS_WORLD_CONNECTION_SPRING_DAMPER;
        connection->particle_a_index = source->node_a_index;
        connection->particle_b_index = source->node_b_index;
        connection->rest_length_m = source->rest_length_m;
        connection->stiffness_n_per_m = source->stiffness_n_per_m;
        connection->damping_n_s_per_m = source->damping_n_s_per_m;
        connection->extension_limit_m = source->extension_limit_m;
    }
    for (index = 0u; index < candidate.constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *source = &assembly->constraints[index];
        ConnectedMechanicsWorldConstraint *constraint = &candidate.constraints[index];
        size_t previous;
        if (source->id[0] == '\0' || source->node_a_index >= candidate.particle_count ||
            !isfinite(source->compliance_m_per_n) || source->compliance_m_per_n < 0.0) {
            return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                        "invalid constraint definition");
        }
        for (previous = 0u; previous < index; ++previous) {
            if (strcmp(candidate.constraints[previous].id, source->id) == 0) {
                return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                            "duplicate constraint id");
            }
        }
        (void)snprintf(constraint->id, sizeof(constraint->id), "%s", source->id);
        constraint->kind = (ConnectedMechanicsWorldConstraintKind)source->kind;
        constraint->family = source->family;
        constraint->particle_a_index = source->node_a_index;
        constraint->particle_b_index = source->node_b_index;
        constraint->particle_c_index = source->node_c_index;
        constraint->target_x_m = source->target_x_m;
        constraint->target_y_m = source->target_y_m;
        constraint->rest_length_m = source->rest_length_m;
        constraint->rest_area_m2 = source->rest_area_m2;
        constraint->compliance_m_per_n = source->compliance_m_per_n;
        if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT) {
            if (!isfinite(constraint->target_x_m) || !isfinite(constraint->target_y_m)) {
                return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                            "pin target must be finite");
            }
        } else if ((constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE || constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION)) {
            if (constraint->particle_b_index >= candidate.particle_count ||
                constraint->particle_a_index == constraint->particle_b_index ||
                !isfinite(constraint->rest_length_m) || constraint->rest_length_m <= 1e-9) {
                return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                        "invalid distance constraint");
            }
        } else if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA) {
            if (constraint->particle_b_index >= candidate.particle_count ||
                constraint->particle_c_index >= candidate.particle_count ||
                constraint->particle_a_index == constraint->particle_b_index ||
                constraint->particle_a_index == constraint->particle_c_index ||
                constraint->particle_b_index == constraint->particle_c_index ||
                !isfinite(constraint->rest_area_m2) || constraint->rest_area_m2 <= 1e-9) {
                return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                            "invalid area constraint");
            }
        } else if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) {
            /* Authored validation already checked finite angle and endpoint arity. */
        } else {
            return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY, source->id,
                        "unsupported constraint kind");
        }
    }
    for (index = 0u; index < candidate.static_collider_count; ++index) {
        candidate.static_colliders[index] = assembly->static_colliders[index];
    }
    for (index = 0u; index < candidate.kinematic_body_count; ++index) {
        candidate.kinematic_bodies[index] = assembly->kinematic_bodies[index];
    }
    /* Projection is Gauss-Seidel; canonical IDs make authored registration order irrelevant. */
    for (index = 1u; index < candidate.constraint_count; ++index) {
        ConnectedMechanicsWorldConstraint value = candidate.constraints[index];
        size_t insert = index;
        while (insert > 0u && strcmp(candidate.constraints[insert - 1u].id, value.id) > 0) {
            candidate.constraints[insert] = candidate.constraints[insert - 1u];
            --insert;
        }
        candidate.constraints[insert] = value;
    }
    candidate.compiled = true;
    *world = candidate;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_matches_assembly(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsDynamicAssembly *assembly) {
    size_t index;
    if (!world_valid(world) ||
        !connected_mechanics_sim_dynamic_assembly_validate(assembly) ||
        strcmp(world->source_fixture_id, assembly->fixture_id) != 0 ||
        world->gravity_x_m_per_s2 != assembly->gravity_x_m_per_s2 ||
        world->gravity_y_m_per_s2 != assembly->gravity_y_m_per_s2 ||
        world->momentum_policy != assembly->momentum_policy ||
        world->friction_policy != assembly->friction_policy ||
        !connected_mechanics_sim_contact_bindings_equal(&world->contact_materials,&assembly->contact_materials) ||
        world->linear_damping_n_s_per_m != assembly->linear_damping_n_s_per_m ||
        world->mass_decay_per_s != assembly->mass_decay_per_s ||
        world->wind_amplitude_n != assembly->wind_amplitude_n ||
        world->wind_frequency_rad_per_s != assembly->wind_frequency_rad_per_s ||
        world->constraint_iterations != (assembly->constraint_iterations == 0u ? 8u : assembly->constraint_iterations) ||
        world->particle_count != assembly->node_count ||
        world->connection_count != assembly->connector_count ||
        world->constraint_count != assembly->constraint_count) return false;
    if (world->static_collider_count != assembly->static_collider_count ||
        world->kinematic_body_count != assembly->kinematic_body_count ||
        world->particle_contact_radius_m != assembly->particle_contact_radius_m ||
        world->contact_iterations != assembly->contact_iterations ||
        world->self_contact_enabled != assembly->self_contact_enabled) return false;
    for (index = 0u; index < world->particle_count; ++index) {
        const ConnectedMechanicsWorldParticle *particle = &world->particles[index];
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        if (strcmp(particle->id, node->id) != 0 ||
            particle->authored_x_m != node->authored_x_m ||
            particle->authored_y_m != node->authored_y_m ||
            particle->mass_kg != node->mass_kg ||
            particle->external_force_x_n != node->external_force_x_n ||
            particle->external_force_y_n != node->external_force_y_n ||
            particle->fixed != node->fixed) return false;
    }
    for (index = 0u; index < world->static_collider_count; ++index) {
        if (memcmp(&world->static_colliders[index], &assembly->static_colliders[index],
                   sizeof(world->static_colliders[index])) != 0) return false;
    }
    for (index = 0u; index < world->kinematic_body_count; ++index) {
        if (memcmp(&world->kinematic_bodies[index], &assembly->kinematic_bodies[index],
                   sizeof(world->kinematic_bodies[index])) != 0) return false;
    }
    for (index = 0u; index < world->connection_count; ++index) {
        const ConnectedMechanicsWorldConnection *connection = &world->connections[index];
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        if (connection->kind != CONNECTED_MECHANICS_WORLD_CONNECTION_SPRING_DAMPER ||
            strcmp(connection->id, connector->id) != 0 ||
            connection->particle_a_index != connector->node_a_index ||
            connection->particle_b_index != connector->node_b_index ||
            connection->rest_length_m != connector->rest_length_m ||
            connection->stiffness_n_per_m != connector->stiffness_n_per_m ||
            connection->damping_n_s_per_m != connector->damping_n_s_per_m ||
            connection->extension_limit_m != connector->extension_limit_m) return false;
    }
    /* Compiled K2 constraints are canonicalized by ID; compare source membership, not insertion order. */
    for (index = 0u; index < assembly->constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *source = &assembly->constraints[index];
        size_t world_index;
        bool found = false;
        for (world_index = 0u; world_index < world->constraint_count; ++world_index) {
            const ConnectedMechanicsWorldConstraint *constraint = &world->constraints[world_index];
            if (strcmp(constraint->id, source->id) == 0 &&
                constraint->kind == (ConnectedMechanicsWorldConstraintKind)source->kind &&
                constraint->particle_a_index == source->node_a_index &&
                constraint->particle_b_index == source->node_b_index &&
                constraint->particle_c_index == source->node_c_index &&
                constraint->family == source->family &&
                constraint->target_x_m == source->target_x_m &&
                constraint->target_y_m == source->target_y_m &&
                constraint->rest_length_m == source->rest_length_m &&
                constraint->rest_area_m2 == source->rest_area_m2 &&
                constraint->compliance_m_per_n == source->compliance_m_per_n) {
                found = true;
                break;
            }
        }
        if (!found) return false;
    }
    return true;
}

static bool find_id(const char *id, size_t count, size_t stride,
                    const char *base, size_t *index_out) {
    size_t index;
    if (id == NULL || id[0] == '\0' || base == NULL || index_out == NULL) return false;
    for (index = 0u; index < count; ++index) {
        if (strcmp(base + index * stride, id) == 0) {
            *index_out = index;
            return true;
        }
    }
    return false;
}

bool connected_mechanics_sim_world_find_particle(
    const ConnectedMechanicsCompiledWorld *world, const char *id, size_t *index_out) {
    return world_valid(world) && find_id(id, world->particle_count,
        sizeof(world->particles[0]), world->particles[0].id, index_out);
}

bool connected_mechanics_sim_world_find_connection(
    const ConnectedMechanicsCompiledWorld *world, const char *id, size_t *index_out) {
    return world_valid(world) && find_id(id, world->connection_count,
        sizeof(world->connections[0]), world->connections[0].id, index_out);
}

static void append_trail(const ConnectedMechanicsCompiledWorld *world,
                         ConnectedMechanicsWorldState *state) {
    size_t index;
    size_t write_index;
    for (index = 0u; index < world->particle_count; ++index) {
        if (!world->particles[index].fixed) break;
    }
    if (index == world->particle_count) return;
    if (state->trail_count == CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY) {
        memmove(state->trail_x_m, state->trail_x_m + 1u,
                (CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY - 1u) * sizeof(double));
        memmove(state->trail_y_m, state->trail_y_m + 1u,
                (CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY - 1u) * sizeof(double));
        state->trail_count -= 1u;
    }
    write_index = state->trail_count++;
    state->trail_x_m[write_index] = state->particles[index].position_x_m;
    state->trail_y_m[write_index] = state->particles[index].position_y_m;
}

bool connected_mechanics_sim_world_accumulate_forces(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsWorldState *state,
    double dt_seconds,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    size_t index;
    if (!world_valid(world) || state == NULL || !state->initialized || scratch == NULL ||
        !isfinite(dt_seconds) || dt_seconds < 0.0 || dt_seconds > 0.1) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT, NULL,
                    "invalid force accumulation input");
    }
    memset(scratch, 0, sizeof(*scratch));
    scratch->dt_seconds = dt_seconds;
    for (index = 0u; index < world->particle_count; ++index) {
        const ConnectedMechanicsWorldParticle *particle = &world->particles[index];
        scratch->force_x_n[index] = particle->external_force_x_n +
            particle->mass_kg * world->gravity_x_m_per_s2;
        scratch->force_y_n[index] = particle->external_force_y_n +
            particle->mass_kg * world->gravity_y_m_per_s2;
        if (!particle->fixed) {
            scratch->force_x_n[index] -= world->linear_damping_n_s_per_m *
                state->particles[index].velocity_x_m_per_s;
            scratch->force_y_n[index] -= world->linear_damping_n_s_per_m *
                state->particles[index].velocity_y_m_per_s;
            if(world->mass_decay_per_s>0) {
                double drag=particle->mass_kg*world->mass_decay_per_s;
                scratch->force_x_n[index]-=drag*state->particles[index].velocity_x_m_per_s;
                scratch->force_y_n[index]-=drag*state->particles[index].velocity_y_m_per_s;
            }
            if (world->wind_amplitude_n > 0.0) {
                double phase_time = state->measurements.simulation_time_s;
                double phase_scale = world->wind_frequency_rad_per_s / 1.91;
                scratch->force_x_n[index] += connected_mechanics_sim_strand_wind_x_n(
                    world->source_fixture_id, index, phase_time * phase_scale,
                    world->wind_amplitude_n);
            }
        }
    }
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_FORCES_ACCUMULATED;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_evaluate_connections(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    size_t index;
    if (!world_valid(world) || state == NULL || scratch == NULL ||
        scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_FORCES_ACCUMULATED) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "connection evaluation requires accumulated forces");
    }
    for (index = 0u; index < world->connection_count; ++index) {
        const ConnectedMechanicsWorldConnection *connection = &world->connections[index];
        ConnectedMechanicsRuntimeNodeState *a = &state->particles[connection->particle_a_index];
        ConnectedMechanicsRuntimeNodeState *b = &state->particles[connection->particle_b_index];
        ConnectedMechanicsRuntimeConstraintState *connection_state = &state->connections[index];
        double dx = b->position_x_m - a->position_x_m;
        double dy = b->position_y_m - a->position_y_m;
        double length = sqrt(dx * dx + dy * dy);
        double nx;
        double ny;
        double relative_speed;
        double force;
        if (connection->kind != CONNECTED_MECHANICS_WORLD_CONNECTION_SPRING_DAMPER) {
            return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY,
                        connection->id, "unsupported runtime connection kind");
        }
        if (!isfinite(length) || length <= 1e-9) {
            return fail(diagnostics, CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE,
                        connection->id, "connector has zero length");
        }
        nx = dx / length;
        ny = dy / length;
        relative_speed = (b->velocity_x_m_per_s - a->velocity_x_m_per_s) * nx +
            (b->velocity_y_m_per_s - a->velocity_y_m_per_s) * ny;
        connection_state->length_m = length;
        connection_state->extension_m = length - connection->rest_length_m;
        connection_state->relative_speed_m_per_s = relative_speed;
        connection_state->spring_force_n = connection->stiffness_n_per_m * connection_state->extension_m;
        connection_state->damping_force_n = connection->damping_n_s_per_m * relative_speed;
        connection_state->limit_exceeded = connection->extension_limit_m > 0.0 &&
            fabs(connection_state->extension_m) > connection->extension_limit_m;
        force = connection_state->spring_force_n + connection_state->damping_force_n;
        scratch->force_x_n[connection->particle_a_index] += force * nx;
        scratch->force_y_n[connection->particle_a_index] += force * ny;
        scratch->force_x_n[connection->particle_b_index] -= force * nx;
        scratch->force_y_n[connection->particle_b_index] -= force * ny;
    }
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_CONNECTIONS_EVALUATED;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_integrate(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    size_t index;
    if (!world_valid(world) || state == NULL || scratch == NULL ||
        scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_CONNECTIONS_EVALUATED) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "integration requires evaluated connections");
    }
    for (index = 0u; index < world->kinematic_body_count; ++index) {
        scratch->kinematic_previous_x_m[index] = state->kinematic_bodies[index].position_x_m;
        scratch->kinematic_previous_y_m[index] = state->kinematic_bodies[index].position_y_m;
    }
    if (scratch->dt_seconds > 0.0) {
        for (index = 0u; index < world->particle_count; ++index) {
            const ConnectedMechanicsWorldParticle *compiled = &world->particles[index];
            ConnectedMechanicsRuntimeNodeState *particle = &state->particles[index];
            if (compiled->fixed) {
                particle->position_x_m = compiled->authored_x_m;
                particle->position_y_m = compiled->authored_y_m;
                particle->velocity_x_m_per_s = 0.0;
                particle->velocity_y_m_per_s = 0.0;
            } else {
                particle->velocity_x_m_per_s += scratch->force_x_n[index] /
                    compiled->mass_kg * scratch->dt_seconds;
                particle->velocity_y_m_per_s += scratch->force_y_n[index] /
                    compiled->mass_kg * scratch->dt_seconds;
                particle->position_x_m += particle->velocity_x_m_per_s * scratch->dt_seconds;
                particle->position_y_m += particle->velocity_y_m_per_s * scratch->dt_seconds;
            }
        }
        for (index = 0u; index < world->kinematic_body_count; ++index) {
            if (state->kinematic_body_blocked[index]) {
                state->kinematic_bodies[index].velocity_x_m_per_s = 0.0;
                state->kinematic_bodies[index].velocity_y_m_per_s = 0.0;
                continue;
            }
            state->kinematic_bodies[index].position_x_m +=
                world->kinematic_bodies[index].velocity_x_m_per_s * scratch->dt_seconds;
            state->kinematic_bodies[index].position_y_m +=
                world->kinematic_bodies[index].velocity_y_m_per_s * scratch->dt_seconds;
            state->kinematic_bodies[index].velocity_x_m_per_s =
                world->kinematic_bodies[index].velocity_x_m_per_s;
            state->kinematic_bodies[index].velocity_y_m_per_s =
                world->kinematic_bodies[index].velocity_y_m_per_s;
        }
        state->measurements.simulation_time_s += scratch->dt_seconds;
        append_trail(world, state);
    }
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED;
    succeed(world, diagnostics);
    return true;
}

static double inverse_mass(const ConnectedMechanicsWorldParticle *particle) {
    return particle->fixed ? 0.0 : 1.0 / particle->mass_kg;
}

static bool project_scalar(const ConnectedMechanicsWorldParticle *a_compiled,
                           const ConnectedMechanicsWorldParticle *b_compiled,
                           ConnectedMechanicsRuntimeNodeState *a,
                           ConnectedMechanicsRuntimeNodeState *b,
                           double gx, double gy, double constraint_value,
                           double compliance, double dt, double *lambda,
                           double *residual) {
    double wa = inverse_mass(a_compiled);
    double wb = b_compiled != NULL ? inverse_mass(b_compiled) : 0.0;
    double alpha = compliance / (dt * dt);
    double denominator = wa + wb + alpha;
    double delta_lambda;
    /* An exactly satisfied rigid constraint between prescribed points needs
     * no correction. An incompatible prescribed constraint still fails. */
    if (denominator == 0.0 && constraint_value == 0.0) {
        *residual = 0.0;
        return isfinite(*lambda);
    }
    if (!isfinite(denominator) || denominator <= 0.0) return false;
    delta_lambda = -(constraint_value + alpha * *lambda) / denominator;
    a->position_x_m -= wa * gx * delta_lambda;
    a->position_y_m -= wa * gy * delta_lambda;
    if (b != NULL) {
        b->position_x_m += wb * gx * delta_lambda;
        b->position_y_m += wb * gy * delta_lambda;
    }
    if (dt > 0.0) {
        a->velocity_x_m_per_s -= wa * gx * delta_lambda / dt;
        a->velocity_y_m_per_s -= wa * gy * delta_lambda / dt;
        if (b != NULL) {
            b->velocity_x_m_per_s += wb * gx * delta_lambda / dt;
            b->velocity_y_m_per_s += wb * gy * delta_lambda / dt;
        }
    }
    *lambda += delta_lambda;
    *residual = fabs(constraint_value);
    return isfinite(*lambda) && isfinite(*residual);
}

static bool project_area(const ConnectedMechanicsWorldParticle *a_compiled,
                         const ConnectedMechanicsWorldParticle *b_compiled,
                         const ConnectedMechanicsWorldParticle *c_compiled,
                         ConnectedMechanicsRuntimeNodeState *a,
                         ConnectedMechanicsRuntimeNodeState *b,
                         ConnectedMechanicsRuntimeNodeState *c,
                         double rest_area_m2, double compliance, double dt,
                         double *lambda, double *residual) {
    double area = 0.5 * ((b->position_x_m - a->position_x_m) * (c->position_y_m - a->position_y_m) -
                         (b->position_y_m - a->position_y_m) * (c->position_x_m - a->position_x_m));
    double gradients[3][2] = {
        {0.5 * (b->position_y_m - c->position_y_m), 0.5 * (c->position_x_m - b->position_x_m)},
        {0.5 * (c->position_y_m - a->position_y_m), 0.5 * (a->position_x_m - c->position_x_m)},
        {0.5 * (a->position_y_m - b->position_y_m), 0.5 * (b->position_x_m - a->position_x_m)}
    };
    ConnectedMechanicsRuntimeNodeState *nodes[3] = {a, b, c};
    const ConnectedMechanicsWorldParticle *compiled[3] = {a_compiled, b_compiled, c_compiled};
    double alpha = compliance / (dt * dt);
    double denominator = alpha;
    double delta_lambda;
    size_t index;
    if (!isfinite(area) || !isfinite(alpha)) return false;
    for (index = 0u; index < 3u; ++index) {
        double weight = inverse_mass(compiled[index]);
        denominator += weight * (gradients[index][0] * gradients[index][0] +
                                 gradients[index][1] * gradients[index][1]);
    }
    if (!isfinite(denominator) || denominator <= 1e-12) return false;
    delta_lambda = -((area - rest_area_m2) + alpha * *lambda) / denominator;
    for (index = 0u; index < 3u; ++index) {
        double weight = inverse_mass(compiled[index]);
        nodes[index]->position_x_m += weight * gradients[index][0] * delta_lambda;
        nodes[index]->position_y_m += weight * gradients[index][1] * delta_lambda;
        nodes[index]->velocity_x_m_per_s += weight * gradients[index][0] * delta_lambda / dt;
        nodes[index]->velocity_y_m_per_s += weight * gradients[index][1] * delta_lambda / dt;
    }
    *lambda += delta_lambda;
    *residual = fabs(area - rest_area_m2);
    return isfinite(*lambda) && isfinite(*residual);
}

static bool project_constraints(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics, uint32_t iterations, bool reset) {
    uint32_t iteration;
    double total_residual = 0.0;
    size_t residual_count = 0u;
    if (!world_valid(world) || state == NULL || scratch == NULL ||
        scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "constraint projection requires integrated state");
    }
    memset(&state->constraint_diagnostics, 0, sizeof(state->constraint_diagnostics));
    if (scratch->dt_seconds == 0.0) {
        succeed(world, diagnostics);
        return true;
    }
    state->constraint_diagnostics.requested_iterations = world->constraint_count == 0u ? 0u :
        iterations;
    for (iteration = 0u; iteration < state->constraint_diagnostics.requested_iterations; ++iteration) {
        size_t index;
        for (index = 0u; index < world->constraint_count; ++index) {
            const ConnectedMechanicsWorldConstraint *constraint = &world->constraints[index];
            ConnectedMechanicsWorldConstraintState *constraint_state = &state->constraints[index];
            ConnectedMechanicsRuntimeNodeState *a = &state->particles[constraint->particle_a_index];
            ConnectedMechanicsRuntimeNodeState *b = constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE
                ? &state->particles[constraint->particle_b_index] : NULL;
            bool ok;
            if (reset && iteration == 0u) {
                constraint_state->lambda = 0.0;
                constraint_state->pin_lambda_y = 0.0;
            }
            if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION ||
                constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) {
                ok = connected_mechanics_sim_deformable_project(world,state,index,scratch->dt_seconds);
            } else if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT) {
                double residual_x = 0.0;
                double residual_y = 0.0;
                ok = project_scalar(&world->particles[constraint->particle_a_index], NULL, a, NULL,
                    -1.0, 0.0, a->position_x_m - constraint->target_x_m,
                    constraint->compliance_m_per_n, scratch->dt_seconds, &constraint_state->lambda,
                    &residual_x) &&
                    project_scalar(&world->particles[constraint->particle_a_index], NULL, a, NULL,
                    0.0, -1.0, a->position_y_m - constraint->target_y_m,
                    constraint->compliance_m_per_n, scratch->dt_seconds, &constraint_state->pin_lambda_y,
                    &residual_y);
                constraint_state->residual_m = hypot(residual_x, residual_y);
            } else if ((constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE || constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION)) {
                double dx = b->position_x_m - a->position_x_m;
                double dy = b->position_y_m - a->position_y_m;
                double length = hypot(dx, dy);
                if (length <= 1e-9 || !isfinite(length)) {
                    return fail(diagnostics, CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE, constraint->id,
                                "distance constraint has zero length");
                }
                ok = project_scalar(&world->particles[constraint->particle_a_index],
                    &world->particles[constraint->particle_b_index], a, b, dx / length, dy / length,
                    length - constraint->rest_length_m, constraint->compliance_m_per_n,
                    scratch->dt_seconds, &constraint_state->lambda, &constraint_state->residual_m);
            } else {
                ok = project_area(&world->particles[constraint->particle_a_index],
                    &world->particles[constraint->particle_b_index],
                    &world->particles[constraint->particle_c_index], a,
                    &state->particles[constraint->particle_b_index],
                    &state->particles[constraint->particle_c_index], constraint->rest_area_m2,
                    constraint->compliance_m_per_n, scratch->dt_seconds, &constraint_state->lambda,
                    &constraint_state->residual_m);
            }
            if (!ok) return fail(diagnostics, CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE,
                                 constraint->id, "constraint projection failed");
            constraint_state->solved = true;
        }
        state->constraint_diagnostics.executed_iterations++;
    }
    for (size_t index = 0u; index < world->constraint_count; ++index) {
        double residual = state->constraints[index].residual_m;
        if (world->constraints[index].kind != CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) {
            total_residual += residual;
            residual_count++;
            if (residual > state->constraint_diagnostics.maximum_residual_m)
                state->constraint_diagnostics.maximum_residual_m = residual;
        }
        if (state->constraints[index].solved) state->constraint_diagnostics.solved_count++;
        if (world->constraints[index].family < CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_COUNT) {
            size_t family = (size_t)world->constraints[index].family;
            state->constraint_diagnostics.families[family].constraint_count++;
            state->constraint_diagnostics.families[family].maximum_residual = fmax(
                state->constraint_diagnostics.families[family].maximum_residual, residual);
            if (state->constraints[index].solved)
                state->constraint_diagnostics.families[family].solved_count++;
        }
    }
    state->constraint_diagnostics.mean_residual_m = residual_count > 0u ? total_residual / (double)residual_count : 0.0;
    succeed(world, diagnostics);
    return true;
}

static bool project_with_momentum(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *s,ConnectedMechanicsWorldScratch *x,ConnectedMechanicsWorldDiagnostics *d,uint32_t iterations,bool reset) {
    if(!w || !w->momentum_policy)return project_constraints(w,s,x,d,iterations,reset);
    if(w->momentum_policy!=1u || !s || !x)return fail(d,CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT,NULL,"invalid momentum policy input");
    ConnectedMechanicsWorldState candidate=*s;
    ConnectedMechanicsMomentumFrame momentum;
    if(!connected_mechanics_sim_momentum_capture(w,&candidate,&momentum))
        return fail(d,CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE,NULL,"momentum capture failed");
    if(!project_constraints(w,&candidate,x,d,iterations,reset))return false;
    if(x->dt_seconds>0 && !connected_mechanics_sim_momentum_restore(w,&candidate,&momentum))
        return fail(d,CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE,NULL,"momentum restoration failed");
    *s=candidate;return true;
}

bool connected_mechanics_sim_world_project_constraints(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *s,ConnectedMechanicsWorldScratch *x,ConnectedMechanicsWorldDiagnostics *d) {
    return project_with_momentum(w,s,x,d,w ? w->constraint_iterations : 0,true);
}
bool connected_mechanics_sim_world_constraint_sweep(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *s,ConnectedMechanicsWorldScratch *x,ConnectedMechanicsWorldDiagnostics *d,bool reset) {
    return project_with_momentum(w,s,x,d,1,reset);
}

bool connected_mechanics_sim_world_resolve_static_contacts(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    if (!world_valid(world) || state == NULL || scratch == NULL ||
        scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "static contact requires integrated state");
    }
    if (!connected_mechanics_sim_contact_resolve_static(world, state, scratch, diagnostics)) return false;
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_measure(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    size_t index;
    double kinetic = 0.0;
    double potential = 0.0;
    double maximum_extension = 0.0;
    double maximum_force = 0.0;
    if (!world_valid(world) || state == NULL || scratch == NULL ||
        (scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED &&
         (scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED ||
          world->static_collider_count != 0u))) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "measurement requires integrated or resolved-contact state");
    }
    for (index = 0u; index < world->particle_count; ++index) {
        const ConnectedMechanicsWorldParticle *compiled = &world->particles[index];
        const ConnectedMechanicsRuntimeNodeState *particle = &state->particles[index];
        if (!isfinite(particle->position_x_m) || !isfinite(particle->position_y_m) ||
        !isfinite(particle->velocity_x_m_per_s) || !isfinite(particle->velocity_y_m_per_s)) {
            return fail(diagnostics, CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE,
                        compiled->id, "non-finite particle state");
        }
        kinetic += 0.5 * compiled->mass_kg *
            (particle->velocity_x_m_per_s * particle->velocity_x_m_per_s +
             particle->velocity_y_m_per_s * particle->velocity_y_m_per_s);
        potential += -compiled->mass_kg * world->gravity_y_m_per_s2 * particle->position_y_m;
    }
    for (index = 0u; index < world->connection_count; ++index) {
        const ConnectedMechanicsWorldConnection *connection = &world->connections[index];
        const ConnectedMechanicsRuntimeConstraintState *connection_state = &state->connections[index];
        potential += 0.5 * connection->stiffness_n_per_m *
            connection_state->extension_m * connection_state->extension_m;
        if (fabs(connection_state->extension_m) > maximum_extension)
            maximum_extension = fabs(connection_state->extension_m);
        if (fabs(connection_state->spring_force_n + connection_state->damping_force_n) > maximum_force)
            maximum_force = fabs(connection_state->spring_force_n + connection_state->damping_force_n);
    }
    state->measurements.kinetic_energy_j = kinetic;
    state->measurements.potential_energy_j = potential;
    state->measurements.total_energy_j = kinetic + potential;
    state->measurements.maximum_extension_m = maximum_extension;
    state->measurements.maximum_force_n = maximum_force;
    state->measurements.contact_count = state->contact_diagnostics.contact_count;
    state->measurements.broadphase_pair_count = state->contact_diagnostics.broadphase_pair_count;
    state->measurements.self_contact_count = state->contact_diagnostics.self_contact_count;
    state->measurements.self_excluded_pair_count = state->contact_diagnostics.self_excluded_pair_count;
    if (state->measurements.contact_count > state->measurements.peak_contact_count) {
        state->measurements.peak_contact_count = state->measurements.contact_count;
    }
    state->measurements.maximum_penetration_m = state->contact_diagnostics.maximum_penetration_m;
    if (state->contact_diagnostics.maximum_impulse_kg_mps >
        state->measurements.peak_contact_impulse_kg_mps) {
        state->measurements.peak_contact_impulse_kg_mps =
            state->contact_diagnostics.maximum_impulse_kg_mps;
    }
    if (maximum_extension > state->measurements.peak_extension_m)
        state->measurements.peak_extension_m = maximum_extension;
    if (maximum_force > state->measurements.peak_force_n)
        state->measurements.peak_force_n = maximum_force;
    state->measurements.settled = kinetic < 0.0005 && maximum_extension < 0.04;
    if (!isfinite(state->measurements.total_energy_j)) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE, NULL,
                    "non-finite world measurement");
    }
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_MEASURED;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_publish(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    if (!world_valid(world) || state == NULL || scratch == NULL || published == NULL ||
        scratch->stage != CONNECTED_MECHANICS_WORLD_PASS_MEASURED) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER, NULL,
                    "publication requires measured state");
    }
    memset(published, 0, sizeof(*published));
    memcpy(published->nodes, state->particles, sizeof(published->nodes));
    memcpy(published->kinematic_bodies, state->kinematic_bodies,
           sizeof(published->kinematic_bodies));
    memcpy(published->constraints, state->connections, sizeof(published->constraints));
    published->measurements = state->measurements;
    memcpy(published->trail_x_m, state->trail_x_m, sizeof(published->trail_x_m));
    memcpy(published->trail_y_m, state->trail_y_m, sizeof(published->trail_y_m));
    published->trail_count = state->trail_count;
    published->code = CONNECTED_MECHANICS_DYNAMIC_OK;
    (void)snprintf(published->message, sizeof(published->message), "%s", "ok");
    published->initialized = true;
    scratch->stage = CONNECTED_MECHANICS_WORLD_PASS_PUBLISHED;
    succeed(world, diagnostics);
    return true;
}

bool connected_mechanics_sim_world_step(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    double dt_seconds,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    ConnectedMechanicsWorldState candidate;
    ConnectedMechanicsWorldScratch candidate_scratch;
    ConnectedMechanicsDynamicRuntime candidate_published;
    if (state == NULL || scratch == NULL || published == NULL) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT, NULL,
                    "null world step argument");
    }
    candidate = *state;
    if (!connected_mechanics_sim_world_accumulate_forces(world, &candidate, dt_seconds,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_evaluate_connections(world, &candidate,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_integrate(world, &candidate,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_project_constraints(world, &candidate,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_resolve_static_contacts(world, &candidate,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_measure(world, &candidate,
            &candidate_scratch, diagnostics) ||
        !connected_mechanics_sim_world_publish(world, &candidate,
            &candidate_scratch, &candidate_published, diagnostics)) return false;
    *state = candidate;
    *scratch = candidate_scratch;
    *published = candidate_published;
    return true;
}

bool connected_mechanics_sim_world_state_reset(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    ConnectedMechanicsWorldState candidate;
    ConnectedMechanicsWorldScratch candidate_scratch;
    ConnectedMechanicsDynamicRuntime candidate_published;
    size_t index;
    if (!world_valid(world) || state == NULL || scratch == NULL || published == NULL) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT, NULL,
                    "invalid world reset input");
    }
    memset(&candidate, 0, sizeof(candidate));
    for (index = 0u; index < world->particle_count; ++index) {
        candidate.particles[index].position_x_m = world->particles[index].authored_x_m;
        candidate.particles[index].position_y_m = world->particles[index].authored_y_m;
    }
    for (index = 0u; index < world->kinematic_body_count; ++index) {
        candidate.kinematic_bodies[index].position_x_m = world->kinematic_bodies[index].authored_x_m;
        candidate.kinematic_bodies[index].position_y_m = world->kinematic_bodies[index].authored_y_m;
        candidate.kinematic_bodies[index].velocity_x_m_per_s = world->kinematic_bodies[index].velocity_x_m_per_s;
        candidate.kinematic_bodies[index].velocity_y_m_per_s = world->kinematic_bodies[index].velocity_y_m_per_s;
    }
    candidate.initialized = true;
    append_trail(world, &candidate);
    if (!connected_mechanics_sim_world_step(world, &candidate, &candidate_scratch, 0.0,
                                            &candidate_published, diagnostics)) return false;
    *state = candidate;
    *scratch = candidate_scratch;
    *published = candidate_published;
    return true;
}

bool connected_mechanics_sim_world_runtime_reset(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    ConnectedMechanicsCompiledWorld candidate_world;
    ConnectedMechanicsWorldState candidate_state;
    ConnectedMechanicsWorldScratch candidate_scratch;
    ConnectedMechanicsDynamicRuntime candidate_published;
    if (world == NULL || state == NULL || scratch == NULL || published == NULL) {
        return fail(diagnostics, CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT, NULL,
                    "null runtime reset argument");
    }
    if (!connected_mechanics_sim_world_compile(assembly, &candidate_world, diagnostics) ||
        !connected_mechanics_sim_world_state_reset(&candidate_world, &candidate_state,
            &candidate_scratch, &candidate_published, diagnostics)) return false;
    *world = candidate_world;
    *state = candidate_state;
    *scratch = candidate_scratch;
    *published = candidate_published;
    return true;
}

const char *connected_mechanics_sim_world_code_name(ConnectedMechanicsWorldCode code) {
    switch (code) {
        case CONNECTED_MECHANICS_WORLD_OK: return "ok";
        case CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT: return "invalid_argument";
        case CONNECTED_MECHANICS_WORLD_CAPACITY_EXCEEDED: return "capacity_exceeded";
        case CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY: return "invalid_assembly";
        case CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER: return "invalid_pass_order";
        case CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE: return "numeric_failure";
        default: return "unknown";
    }
}
