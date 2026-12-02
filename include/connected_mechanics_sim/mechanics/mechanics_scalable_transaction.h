#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_TRANSACTION_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCALABLE_TRANSACTION_H
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"

/* Owned by one compiled world. Separate step/frame checkpoints support nested
 * transactions. Create/destroy allocate; save/restore never allocate. Source
 * replacement is prohibited between save and restore. */
ConnectedMechanicsScalableClothCheckpoint *connected_mechanics_sim_scalable_checkpoint_create(
    const ConnectedMechanicsScalableClothWorld *world);
void connected_mechanics_sim_scalable_checkpoint_destroy(ConnectedMechanicsScalableClothCheckpoint *checkpoint);
bool connected_mechanics_sim_scalable_checkpoint_save(
    ConnectedMechanicsScalableClothCheckpoint *checkpoint, const ConnectedMechanicsScalableClothWorld *world);
bool connected_mechanics_sim_scalable_checkpoint_restore(
    const ConnectedMechanicsScalableClothCheckpoint *checkpoint, ConnectedMechanicsScalableClothWorld *world);
#endif
