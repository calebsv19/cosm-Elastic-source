#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_MATRIX_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_MATRIX_H

#include <stdbool.h>
#include <stddef.h>

typedef struct ConnectedMechanicsScenarioMatrixResult {
    size_t case_count;
    size_t accepted_count;
    bool invalid_scene_rejected;
    bool accepted;
} ConnectedMechanicsScenarioMatrixResult;

bool connected_mechanics_sim_mechanics_run_scenario_matrix(
    ConnectedMechanicsScenarioMatrixResult *result);

#endif
