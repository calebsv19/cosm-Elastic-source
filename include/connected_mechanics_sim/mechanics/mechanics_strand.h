#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_STRAND_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_STRAND_H

#include "connected_mechanics_sim/mechanics/mechanics_types.h"

/* K3 strand presets compile to the existing app-local particle/constraint world. */
bool connected_mechanics_sim_strand_seed_hanging_rope(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_strand_seed_hair_wind(ConnectedMechanicsDynamicAssembly *assembly);
double connected_mechanics_sim_strand_wind_x_n(const char *strand_id, size_t node_index,
                                                double time_s, double amplitude_n);

#endif
