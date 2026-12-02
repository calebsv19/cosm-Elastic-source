#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>

static bool seed(ConnectedMechanicsDynamicAssembly *assembly) {
    if (!connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(assembly)) return false;
    assembly->constraint_count = 1u;
    (void)strcpy(assembly->constraints[0].id, "pin_weight");
    assembly->constraints[0].kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
    assembly->constraints[0].node_a_index = 1u;
    assembly->constraints[0].target_x_m = assembly->nodes[1].authored_x_m;
    assembly->constraints[0].target_y_m = assembly->nodes[1].authored_y_m;
    return true;
}

static void test_pin_and_distance(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    CMS_TEST_REQUIRE(suite, seed(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
        &scratch, &published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0,
        &published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, world.constraint_count == 1u &&
        state.constraint_diagnostics.executed_iterations == 8u &&
        state.constraint_diagnostics.solved_count == 1u &&
        fabs(state.particles[1].position_y_m - assembly.constraints[0].target_y_m) < 1e-12,
        "rigid pin remains invariant under gravity with explicit XPBD diagnostics");
    assembly.constraint_count = 1u;
    (void)strcpy(assembly.constraints[0].id, "distance_weight");
    assembly.constraints[0].kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
    assembly.constraints[0].node_a_index = 0u;
    assembly.constraints[0].node_b_index = 1u;
    assembly.constraints[0].rest_length_m = 1.0;
    assembly.constraints[0].compliance_m_per_n = 0.0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
        &scratch, &published, &diagnostics));
    state.particles[1].position_y_m = -2.0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0,
        &published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, fabs(hypot(state.particles[1].position_x_m - state.particles[0].position_x_m,
        state.particles[1].position_y_m - state.particles[0].position_y_m) - 1.0) < 1e-10,
        "rigid distance recovers a stretched two-particle separation");
}

static void test_rejection_and_order(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld left;
    ConnectedMechanicsCompiledWorld right;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    ConnectedMechanicsDynamicConstraint temporary;
    CMS_TEST_REQUIRE(suite, seed(&assembly));
    assembly.constraint_count = 2u;
    assembly.constraints[1] = assembly.constraints[0];
    (void)strcpy(assembly.constraints[1].id, "distance_a");
    assembly.constraints[1].kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
    assembly.constraints[1].node_a_index = 0u;
    assembly.constraints[1].node_b_index = 1u;
    assembly.constraints[1].rest_length_m = 1.0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_compile(&assembly, &left, &diagnostics));
    temporary = assembly.constraints[0]; assembly.constraints[0] = assembly.constraints[1]; assembly.constraints[1] = temporary;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_compile(&assembly, &right, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, memcmp(left.constraints, right.constraints, sizeof(left.constraints)) == 0,
        "stable ID canonicalization freezes constraint registration order");
    assembly.constraints[0].kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
    assembly.constraints[0].node_a_index = 1u;
    assembly.constraints[0].node_b_index = 1u;
    assembly.constraints[0].rest_length_m = 0.0;
    CMS_TEST_CHECK_MSG(suite, !connected_mechanics_sim_world_compile(&assembly, &right, &diagnostics) &&
        diagnostics.code == CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY,
        "degenerate constraints fail compilation without a runtime step");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_constraint_contract");
    test_pin_and_distance(&suite);
    test_rejection_and_order(&suite);
    return cms_test_suite_finish(&suite);
}
