#ifndef CMS_MECHANICS_ENERGY_H
#define CMS_MECHANICS_ENERGY_H
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
/* Standalone particle-domain readback. Does not mutate legacy measurements.
 * Gravity reference is the world origin. Hard distance/angle/area/tension
 * constraints have no finite-compliance stored-energy model: total is incomplete.
 * Static pins are ideal supports with no stored energy. External work and losses
 * are not accumulated; a complete instantaneous total is not conservation proof. */
typedef struct ConnectedMechanicsEnergyReadback {
    double kinetic_j,elastic_j,gravity_j,total_j;
    size_t elastic_terms,hard_constraints,ideal_pins;
    bool valid,complete;
} ConnectedMechanicsEnergyReadback;
/* Invalid state or arithmetic leaves output untouched. */
bool connected_mechanics_sim_energy_measure(const ConnectedMechanicsDynamicAssembly *assembly,
    const ConnectedMechanicsRuntimeNodeState *nodes,size_t count,ConnectedMechanicsEnergyReadback *output);
#endif
