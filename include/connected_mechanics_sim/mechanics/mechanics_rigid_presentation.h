#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_RIGID_PRESENTATION_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_RIGID_PRESENTATION_H

#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"

/* Read-only adapter: the app's established 2D visual shell consumes these
 * proxy nodes, while K11/K12 state remains authoritative in the rigid world. */
bool connected_mechanics_sim_rigid_sync_visual_proxy(
    const char *fixture_id,
    const ConnectedMechanicsRigidWorld *world,
    const ConnectedMechanicsRigidWorldState *state,
    ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime);

#endif
