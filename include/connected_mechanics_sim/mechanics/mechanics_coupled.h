#ifndef CMS_COUPLED_H
#define CMS_COUPLED_H
#include "connected_mechanics_sim/mechanics/mechanics_coupled_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
/* Opt-in mixed source v6. All accepted outputs publish together. Attempted
 * report is copied on failure and has no accepted-state authority. */
bool cms_coupled_step(const ConnectedMechanicsMixedScene2D *,
                      const ConnectedMechanicsCompiledWorld *, ConnectedMechanicsWorldState *,
                      ConnectedMechanicsWorldScratch *, ConnectedMechanicsDynamicRuntime *,
                      ConnectedMechanicsRigidWorldState *, double, CmsCoupledReport *);
bool cms_coupled_step_bounded(const ConnectedMechanicsMixedScene2D *,
                              const ConnectedMechanicsCompiledWorld *,
                              ConnectedMechanicsWorldState *, ConnectedMechanicsWorldScratch *,
                              ConnectedMechanicsDynamicRuntime *,
                              ConnectedMechanicsRigidWorldState *, double, uint64_t,
                              CmsCoupledReport *);
#endif
