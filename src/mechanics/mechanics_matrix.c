#include "connected_mechanics_sim/mechanics/mechanics_matrix.h"

#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"

#include <string.h>

typedef struct MatrixCase { const char *preset_id; size_t minimum_contacts; } MatrixCase;

bool connected_mechanics_sim_mechanics_run_scenario_matrix(
    ConnectedMechanicsScenarioMatrixResult *result) {
    static const MatrixCase cases[] = {
        {"cloth_hanging_patch_floor_v1", 0u},       /* dropped cloth */
        {"cloth_wind_drapery_v1", 0u},              /* wind drapery */
        {"rope_self_contact_v1", 0u},               /* rope coil/contact policy */
        {"cloth_hanging_patch_floor_box_v", 0u},    /* obstacle maze basis */
        {"cloth_kinematic_impact_v1", 1u},          /* grazing/impact contact */
        {"strand_pair_kinematic_push_v1", 1u},      /* fast swept impact */
        {"rope_long_contact_v1", 0u},               /* near particle capacity */
        {"cloth_dense_grid_v1", 0u}                 /* near constraint density */
    };
    size_t index;
    if (result == NULL) return false;
    memset(result, 0, sizeof(*result));
    result->case_count = sizeof(cases) / sizeof(cases[0]);
    for (index = 0u; index < result->case_count; ++index) {
        const ConnectedMechanicsMechanicsPreset *preset =
            connected_mechanics_sim_mechanics_preset_find(cases[index].preset_id);
        const ConnectedMechanicsMechanicsProofSpec *spec =
            preset == NULL ? NULL : connected_mechanics_sim_mechanics_preset_proof_at(
                (size_t)(preset - connected_mechanics_sim_mechanics_preset_at(0u)));
        ConnectedMechanicsMechanicsProofResult first;
        ConnectedMechanicsMechanicsProofResult second;
        if (preset != NULL && spec != NULL &&
            connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &first) &&
            connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &second) &&
            first.finite && first.accepted && first.peak_contacts >= cases[index].minimum_contacts &&
            first.replay_digest == second.replay_digest) {
            result->accepted_count += 1u;
        }
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsScene2D scene;
        const ConnectedMechanicsMechanicsPreset *preset =
            connected_mechanics_sim_mechanics_preset_find("cloth_obstacle_push_v1");
        result->invalid_scene_rejected = preset != NULL &&
            connected_mechanics_sim_mechanics_preset_seed(preset, &assembly) &&
            connected_mechanics_sim_scene2d_from_assembly("matrix_invalid_scene", &assembly, &scene);
        if (result->invalid_scene_rejected) {
            scene.probes[0].source_index = 999u;
            result->invalid_scene_rejected = !connected_mechanics_sim_scene2d_validate(&scene);
        }
    }
    result->accepted = result->accepted_count == result->case_count &&
        result->invalid_scene_rejected;
    return result->accepted;
}
