#ifndef CONNECTED_MECHANICS_SIM_SURFACE_MATERIAL_H
#define CONNECTED_MECHANICS_SIM_SURFACE_MATERIAL_H
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
/* Version 1: directional triangle-edge strain energy and signed area energy.
 * K_edge and K_area are 2D energy densities (N/m), not 3D Young's modulus.
 * Rest lengths/areas are authoritative; current positions may be strained.
 * Retains the source material plus compiled coefficients; preserves mass, damping and rest state.
 * This is a directional network, not an isotropic continuum constitutive law. */
/* Transactional, alias-safe. Requires a manifold triangle mesh with exactly one
 * distance edge per triangle side; unattached pins are permitted. */
bool connected_mechanics_sim_surface_material_compile(
    const ConnectedMechanicsDynamicAssembly *source,
    const ConnectedMechanicsSurfaceMaterial *material,
    ConnectedMechanicsDynamicAssembly *output);
bool connected_mechanics_sim_surface_material_consistent(const ConnectedMechanicsDynamicAssembly *assembly);
#endif
