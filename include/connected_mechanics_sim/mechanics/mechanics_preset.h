#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_PRESET_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_PRESET_H

#include <stdbool.h>
#include <stddef.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"

/* Presentation-neutral catalogue for the app's diagnostic mechanics scenarios.
 * It deliberately owns scenario purpose, not a generic saved-preset format. */
typedef bool (*ConnectedMechanicsPresetSeedFn)(ConnectedMechanicsDynamicAssembly *assembly);
typedef bool (*ConnectedMechanicsRigidPresetSeedFn)(ConnectedMechanicsRigidWorld *world);

typedef struct ConnectedMechanicsMechanicsPreset {
    const char *id;
    const char *label;
    const char *group;
    const char *summary;
    ConnectedMechanicsPresetSeedFn seed;
    ConnectedMechanicsRigidPresetSeedFn rigid_seed;
} ConnectedMechanicsMechanicsPreset;

typedef struct ConnectedMechanicsMechanicsProofSpec {
    const char *purpose;
    uint32_t horizon_steps;
    double fixed_dt_seconds;
    size_t maximum_particles;
    size_t maximum_constraints;
    size_t minimum_peak_contacts;
    double maximum_residual_m;
} ConnectedMechanicsMechanicsProofSpec;

typedef struct ConnectedMechanicsMechanicsProofResult {
    uint64_t replay_digest;
    size_t peak_contacts;
    double maximum_residual_m;
    bool finite;
    bool accepted;
} ConnectedMechanicsMechanicsProofResult;

size_t connected_mechanics_sim_mechanics_preset_count(void);
const ConnectedMechanicsMechanicsPreset *connected_mechanics_sim_mechanics_preset_at(size_t index);
const ConnectedMechanicsMechanicsPreset *connected_mechanics_sim_mechanics_preset_find(const char *id);
bool connected_mechanics_sim_mechanics_preset_seed(
    const ConnectedMechanicsMechanicsPreset *preset,
    ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_mechanics_preset_seed_rigid(
    const ConnectedMechanicsMechanicsPreset *preset, ConnectedMechanicsRigidWorld *world);
const ConnectedMechanicsMechanicsProofSpec *connected_mechanics_sim_mechanics_preset_proof_at(size_t index);
bool connected_mechanics_sim_mechanics_preset_run_proof(const ConnectedMechanicsMechanicsPreset *preset,
    const ConnectedMechanicsMechanicsProofSpec *spec, ConnectedMechanicsMechanicsProofResult *result);

#endif
