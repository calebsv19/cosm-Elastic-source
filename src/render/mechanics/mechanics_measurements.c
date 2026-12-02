#include "connected_mechanics_sim/render/mechanics_measurements.h"

#include "connected_mechanics_sim/render/render_types.h"

#include <math.h>
#include <string.h>

static double authored_length(
    const ConnectedMechanicsDynamicNode *a,
    const ConnectedMechanicsDynamicNode *b) {
    const double dx = b->authored_x_m - a->authored_x_m;
    const double dy = b->authored_y_m - a->authored_y_m;
    return sqrt(dx * dx + dy * dy);
}

static uint32_t focus_force_node(
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const ConnectedMechanicsSpringDamper *connector) {
    if (snapshot->dynamic_selected_node_index < snapshot->dynamic_assembly.node_count &&
        (snapshot->dynamic_selected_node_index == connector->node_a_index ||
         snapshot->dynamic_selected_node_index == connector->node_b_index)) {
        return snapshot->dynamic_selected_node_index;
    }
    return snapshot->dynamic_assembly.nodes[connector->node_b_index].fixed
        ? connector->node_a_index : connector->node_b_index;
}

static size_t node_connector_count(
    const ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t node_index) {
    size_t index;
    size_t count = 0u;
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        if (connector->node_a_index == node_index || connector->node_b_index == node_index) {
            count += 1u;
        }
    }
    return count;
}

static CoreResult build_spring_measurement(
    ConnectedMechanicsSpringMeasurement *measurement,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    uint32_t connector_index) {
    const ConnectedMechanicsSpringDamper *connector;
    const ConnectedMechanicsRuntimeConstraintState *state;
    const ConnectedMechanicsDynamicNode *node_a;
    const ConnectedMechanicsDynamicNode *node_b;
    const ConnectedMechanicsDynamicNode *force_node;
    const ConnectedMechanicsRuntimeNodeState *runtime_a;
    const ConnectedMechanicsRuntimeNodeState *runtime_b;
    const ConnectedMechanicsRuntimeNodeState *force_runtime;
    uint32_t force_node_index;
    double dx;
    double dy;
    double length;
    double direction_x;
    double direction_y;
    double force_sign;
    double total_connector_force;
    if (measurement == NULL || snapshot == NULL ||
        connector_index >= snapshot->dynamic_assembly.connector_count) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement spring index"};
    }
    connector = &snapshot->dynamic_assembly.connectors[connector_index];
    if (connector->node_a_index >= snapshot->dynamic_assembly.node_count ||
        connector->node_b_index >= snapshot->dynamic_assembly.node_count) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement spring node index"};
    }
    state = &snapshot->dynamic_runtime.constraints[connector_index];
    node_a = &snapshot->dynamic_assembly.nodes[connector->node_a_index];
    node_b = &snapshot->dynamic_assembly.nodes[connector->node_b_index];
    runtime_a = &snapshot->dynamic_runtime.nodes[connector->node_a_index];
    runtime_b = &snapshot->dynamic_runtime.nodes[connector->node_b_index];
    force_node_index = focus_force_node(snapshot, connector);
    force_node = &snapshot->dynamic_assembly.nodes[force_node_index];
    force_runtime = &snapshot->dynamic_runtime.nodes[force_node_index];
    dx = runtime_b->position_x_m - runtime_a->position_x_m;
    dy = runtime_b->position_y_m - runtime_a->position_y_m;
    length = sqrt(dx * dx + dy * dy);
    direction_x = length > 1e-9 ? dx / length : 0.0;
    direction_y = length > 1e-9 ? dy / length : 0.0;
    force_sign = force_node_index == connector->node_b_index ? -1.0 : 1.0;
    total_connector_force = state->spring_force_n + state->damping_force_n;
    *measurement = (ConnectedMechanicsSpringMeasurement){
        connector_index,
        false,
        {runtime_a->position_x_m, runtime_a->position_y_m, 0.0},
        {runtime_b->position_x_m, runtime_b->position_y_m, 0.0},
        connector->rest_length_m,
        authored_length(node_a, node_b),
        state->length_m,
        state->extension_m,
        state->relative_speed_m_per_s,
        connector->stiffness_n_per_m,
        state->spring_force_n,
        state->damping_force_n,
        total_connector_force,
        force_node_index,
        {force_runtime->position_x_m, force_runtime->position_y_m, 0.0},
        force_sign * direction_x * state->spring_force_n,
        force_sign * direction_y * state->spring_force_n,
        force_sign * direction_x * state->damping_force_n,
        force_sign * direction_y * state->damping_force_n,
        force_node->mass_kg * snapshot->dynamic_assembly.gravity_y_m_per_s2,
        force_node->external_force_y_n,
        force_sign * direction_y * total_connector_force +
            force_node->external_force_y_n +
            force_node->mass_kg * snapshot->dynamic_assembly.gravity_y_m_per_s2,
        node_connector_count(&snapshot->dynamic_assembly, force_node_index) == 1u,
        state->limit_exceeded};
    return core_result_ok();
}

static CoreResult build_mass_measurement(
    ConnectedMechanicsMassMeasurement *measurement,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    uint32_t node_index) {
    const ConnectedMechanicsDynamicNode *node;
    size_t fact_index;
    if (measurement == NULL || facts == NULL || snapshot == NULL ||
        node_index >= snapshot->dynamic_assembly.node_count) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement mass index"};
    }
    node = &snapshot->dynamic_assembly.nodes[node_index];
    *measurement = (ConnectedMechanicsMassMeasurement){
        .node_index = node_index,
        .point = {snapshot->dynamic_runtime.nodes[node_index].position_x_m,
                  snapshot->dynamic_runtime.nodes[node_index].position_y_m, 0.0},
        .mass_kg = node->mass_kg,
        .external_force_x_n = node->external_force_x_n,
        .external_force_y_n = node->external_force_y_n,
        .gravity_force_y_n = node->mass_kg *
            snapshot->dynamic_assembly.gravity_y_m_per_s2};
    for (fact_index = 0u; fact_index < facts->connector_count; ++fact_index) {
        const uint32_t connector_index = facts->connector_indices[fact_index];
        const ConnectedMechanicsSpringDamper *connector =
            &snapshot->dynamic_assembly.connectors[connector_index];
        const ConnectedMechanicsRuntimeConstraintState *state =
            &snapshot->dynamic_runtime.constraints[connector_index];
        const ConnectedMechanicsRuntimeNodeState *runtime_a;
        const ConnectedMechanicsRuntimeNodeState *runtime_b;
        double dx;
        double dy;
        double length;
        double direction_x;
        double direction_y;
        double sign;
        double total_force;
        if (connector->node_a_index != node_index && connector->node_b_index != node_index) {
            continue;
        }
        runtime_a = &snapshot->dynamic_runtime.nodes[connector->node_a_index];
        runtime_b = &snapshot->dynamic_runtime.nodes[connector->node_b_index];
        dx = runtime_b->position_x_m - runtime_a->position_x_m;
        dy = runtime_b->position_y_m - runtime_a->position_y_m;
        length = sqrt(dx * dx + dy * dy);
        direction_x = length > 1e-9 ? dx / length : 0.0;
        direction_y = length > 1e-9 ? dy / length : 0.0;
        sign = node_index == connector->node_b_index ? -1.0 : 1.0;
        total_force = state->spring_force_n + state->damping_force_n;
        measurement->incident_connector_count += 1u;
        measurement->connector_force_x_n += sign * direction_x * total_force;
        measurement->connector_force_y_n += sign * direction_y * total_force;
    }
    measurement->net_force_x_n = measurement->connector_force_x_n +
        measurement->external_force_x_n;
    measurement->net_force_y_n = measurement->connector_force_y_n +
        measurement->external_force_y_n + measurement->gravity_force_y_n;
    return core_result_ok();
}

CoreResult connected_mechanics_sim_mechanics_measurements_build(
    ConnectedMechanicsMeasurementFrame *measurement_frame,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsAnnotationPolicy *policy,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    size_t connector_index;
    uint32_t node_index;

    if (measurement_frame == NULL || facts == NULL || records == NULL || policy == NULL || snapshot == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "measurement frame arguments"};
    }
    memset(measurement_frame, 0, sizeof(*measurement_frame));
    /* Draft geometry intentionally has no published measurement callouts. */
    if (!facts->dynamic_visible) {
        return core_result_ok();
    }
    measurement_frame->dynamic_visible = true;
    measurement_frame->time_s = snapshot->dynamic_runtime.measurements.simulation_time_s;
    measurement_frame->total_energy_j = snapshot->dynamic_runtime.measurements.total_energy_j;
    for (connector_index = 0u; connector_index < facts->connector_count; ++connector_index) {
        CoreResult result = build_spring_measurement(
            &measurement_frame->summary_springs[connector_index], snapshot,
            facts->connector_indices[connector_index]);
        if (result.code != CORE_OK) return result;
        measurement_frame->summary_springs[connector_index].summary_visible =
            policy->summary_relation_visible[
                measurement_frame->summary_springs[connector_index].connector_index];
        measurement_frame->summary_spring_count += 1u;
    }
    if (policy->has_selected_connector) {
        measurement_frame->has_selected_spring = true;
        measurement_frame->spring_detail_visible = true;
        measurement_frame->selected_spring =
            measurement_frame->summary_springs[policy->selected_connector_index];
    }

    if (policy->has_selected_mass) {
        node_index = policy->selected_mass_index;
        measurement_frame->has_selected_mass = true;
        measurement_frame->mass_detail_visible = true;
        {
            CoreResult result = build_mass_measurement(&measurement_frame->selected_mass,
                facts, snapshot, node_index);
            if (result.code != CORE_OK) return result;
        }
    }
    return core_result_ok();
}
