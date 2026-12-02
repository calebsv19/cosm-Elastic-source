#ifndef CONNECTED_MECHANICS_SIM_CONTACT_BINDING_H
#define CONNECTED_MECHANICS_SIM_CONTACT_BINDING_H
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
bool connected_mechanics_sim_contact_bindings_validate(const ConnectedMechanicsContactBindings *b,
    size_t nodes,size_t colliders,size_t kinematic);
bool connected_mechanics_sim_contact_bindings_equal(const ConnectedMechanicsContactBindings *a,
    const ConnectedMechanicsContactBindings *b);
#endif
