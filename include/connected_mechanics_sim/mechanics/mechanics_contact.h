#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_CONTACT_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_CONTACT_H

#include "connected_mechanics_sim/mechanics/mechanics_world.h"

bool connected_mechanics_sim_contact_resolve_static(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);

#endif
