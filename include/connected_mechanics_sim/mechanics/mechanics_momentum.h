#ifndef CONNECTED_MECHANICS_MOMENTUM_H
#define CONNECTED_MECHANICS_MOMENTUM_H
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
typedef struct ConnectedMechanicsMomentumFrame {
    size_t root[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    bool free_component[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    double angular[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
} ConnectedMechanicsMomentumFrame;
/* Capture after integration, restore after internal projection and before contacts.
 * Fixed particles and world-pin constraints exclude their entire component. */
bool connected_mechanics_sim_momentum_capture(const ConnectedMechanicsCompiledWorld *, const ConnectedMechanicsWorldState *, ConnectedMechanicsMomentumFrame *);
bool connected_mechanics_sim_momentum_restore(const ConnectedMechanicsCompiledWorld *, ConnectedMechanicsWorldState *, const ConnectedMechanicsMomentumFrame *);
#endif
