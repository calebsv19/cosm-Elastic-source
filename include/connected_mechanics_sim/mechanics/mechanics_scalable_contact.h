#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_CONTACT_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_CONTACT_H

#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"

bool connected_mechanics_sim_scalable_cloth_contact_prepare(
    ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_cloth_contact_resolve(
    ConnectedMechanicsScalableClothWorld *world);

#endif
