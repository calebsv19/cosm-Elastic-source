#include "connected_mechanics_sim/mechanics/mechanics_strand.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool seed_chain(ConnectedMechanicsDynamicAssembly *assembly, const char *id,
                       size_t count, double spacing, double wind_amplitude,
                       uint32_t constraint_iterations) {
    size_t index;
    if (assembly == NULL || count < 2u || count > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
        (count - 1u) + (count - 2u) > CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY) return false;
    memset(assembly, 0, sizeof(*assembly));
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", id);
    assembly->gravity_y_m_per_s2 = -9.81;
    assembly->linear_damping_n_s_per_m = 0.12;
    assembly->wind_amplitude_n = wind_amplitude;
    assembly->wind_frequency_rad_per_s = 1.91;
    assembly->constraint_iterations = constraint_iterations;
    assembly->node_count = count;
    assembly->constraint_count = (count - 1u) + (count - 2u);
    for (index = 0u; index < count; ++index) {
        (void)snprintf(assembly->nodes[index].id, sizeof(assembly->nodes[index].id), "strand_%02zu", index);
        assembly->nodes[index].authored_y_m = -(double)index * spacing;
        assembly->nodes[index].mass_kg = index == 0u ? 1.0 : 0.08;
        assembly->nodes[index].fixed = index == 0u;
        if (index > 0u) {
            ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index - 1u];
            (void)snprintf(constraint->id, sizeof(constraint->id), "stretch_%02zu", index - 1u);
            constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
            constraint->node_a_index = (uint32_t)(index - 1u);
            constraint->node_b_index = (uint32_t)index;
            constraint->rest_length_m = spacing;
            constraint->compliance_m_per_n = 0.0;
        }
        if (index > 1u) {
            ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[(count - 1u) + index - 2u];
            (void)snprintf(constraint->id, sizeof(constraint->id), "bend_%02zu", index - 2u);
            constraint->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
            constraint->node_a_index = (uint32_t)(index - 2u);
            constraint->node_b_index = (uint32_t)index;
            constraint->rest_length_m = 2.0 * spacing;
            constraint->compliance_m_per_n = 0.0005;
        }
    }
    return true;
}

double connected_mechanics_sim_strand_wind_x_n(const char *strand_id, size_t node_index,
                                                double time_s, double amplitude_n) {
    unsigned char key = strand_id != NULL && strand_id[0] != '\0' ? (unsigned char)strand_id[0] : 0u;
    if (!isfinite(time_s) || !isfinite(amplitude_n)) return 0.0;
    return amplitude_n * sin(0.73 * (double)(key + node_index) + 1.91 * time_s);
}

bool connected_mechanics_sim_strand_seed_hanging_rope(ConnectedMechanicsDynamicAssembly *assembly) {
    return seed_chain(assembly, "rope_hanging_v1", 8u, 0.18, 0.0, 8u);
}

bool connected_mechanics_sim_strand_seed_hair_wind(ConnectedMechanicsDynamicAssembly *assembly) {
    return seed_chain(assembly, "hair_tuft_wind_v1", 6u, 0.12, 0.15, 12u);
}
