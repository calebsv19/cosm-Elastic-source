#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_H

#include "connected_mechanics_sim/mechanics/mechanics_types.h"

void connected_mechanics_sim_model_init(ConnectedMechanicsModel *model);
bool connected_mechanics_sim_model_validate(const ConnectedMechanicsModel *model);
bool connected_mechanics_sim_model_seed_four_beams(ConnectedMechanicsModel *model);
bool connected_mechanics_sim_solve_experiment(
    const ConnectedMechanicsModel *model,
    const char *experiment_id,
    ConnectedMechanicsExperimentResult *result);
bool connected_mechanics_sim_solve_comparison(
    const ConnectedMechanicsModel *model,
    ConnectedMechanicsComparison *comparison);
const char *connected_mechanics_sim_solve_code_name(ConnectedMechanicsSolveCode code);

void connected_mechanics_sim_dynamic_assembly_init(ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_dynamic_assembly_validate(const ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
    ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(
    ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_dynamic_runtime_reset(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime);
bool connected_mechanics_sim_dynamic_runtime_advance(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime,
    double dt_seconds);
const char *connected_mechanics_sim_dynamic_solve_code_name(
    ConnectedMechanicsDynamicSolveCode code);

bool connected_mechanics_sim_dynamic_find_node(
    const ConnectedMechanicsDynamicAssembly *assembly, const char *id, size_t *index_out);
bool connected_mechanics_sim_dynamic_find_connector(
    const ConnectedMechanicsDynamicAssembly *assembly, const char *id, size_t *index_out);
bool connected_mechanics_sim_dynamic_authoring_apply_request(
    const ConnectedMechanicsDynamicAssembly *source,
    const char *request,
    ConnectedMechanicsDynamicAssembly *result,
    ConnectedMechanicsAuthoringResult *authoring_result);
const char *connected_mechanics_sim_authoring_code_name(ConnectedMechanicsAuthoringCode code);

#endif
