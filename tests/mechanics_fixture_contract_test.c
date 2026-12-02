#include "connected_mechanics_sim/mechanics/mechanics_fixture.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>

static bool close_for_case(const ConnectedMechanicsFixtureCase *fixture_case,
                           double actual,
                           double expected) {
    return connected_mechanics_sim_fixture_values_close(
        actual,
        expected,
        fixture_case->absolute_tolerance,
        fixture_case->relative_tolerance);
}

static void test_frozen_catalog(CmsTestSuite *suite) {
    const ConnectedMechanicsFixtureCase *vertical;
    const ConnectedMechanicsFixtureCase *chain;
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_fixture_case_count() == 2u &&
            connected_mechanics_sim_fixture_case_at(2u) == NULL,
        "K0 catalog is bounded to the two accepted M2 fixtures");
    vertical = connected_mechanics_sim_fixture_case_find("k0_vertical_spring_weight");
    chain = connected_mechanics_sim_fixture_case_find("k0_two_mass_chain");
    CMS_TEST_REQUIRE(suite, vertical != NULL && chain != NULL);
    CMS_TEST_CHECK_MSG(
        suite,
        strcmp(vertical->fixture_id, "vertical_spring_weight_v1") == 0 &&
            strcmp(chain->fixture_id, "two_mass_chain_v1") == 0 &&
            vertical->tick_count == 24u && chain->tick_count == 24u &&
            vertical->substeps_per_tick == 4u && chain->substeps_per_tick == 4u &&
            vertical->fixed_dt_seconds == 1.0 / 120.0 &&
            chain->fixed_dt_seconds == 1.0 / 120.0 &&
            vertical->absolute_tolerance == 1e-10 &&
            vertical->relative_tolerance == 1e-9,
        "case identity, horizon, cadence, substeps, and hybrid tolerances are frozen");
}

static void test_frozen_initial_state(CmsTestSuite *suite) {
    const ConnectedMechanicsFixtureCase *vertical =
        connected_mechanics_sim_fixture_case_find("k0_vertical_spring_weight");
    const ConnectedMechanicsFixtureCase *chain =
        connected_mechanics_sim_fixture_case_find("k0_two_mass_chain");
    ConnectedMechanicsDynamicAssembly assembly;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_fixture_seed(vertical, &assembly));
    CMS_TEST_CHECK_MSG(
        suite,
        assembly.node_count == 2u && assembly.connector_count == 1u &&
            assembly.gravity_x_m_per_s2 == 0.0 && assembly.gravity_y_m_per_s2 == -9.81 &&
            strcmp(assembly.nodes[0].id, "anchor") == 0 && assembly.nodes[0].fixed &&
            assembly.nodes[0].authored_y_m == 1.8 &&
            strcmp(assembly.nodes[1].id, "weight") == 0 &&
            assembly.nodes[1].authored_y_m == 0.65 && assembly.nodes[1].mass_kg == 1.0 &&
            strcmp(assembly.connectors[0].id, "spring") == 0 &&
            assembly.connectors[0].rest_length_m == 1.0 &&
            assembly.connectors[0].stiffness_n_per_m == 35.0 &&
            assembly.connectors[0].damping_n_s_per_m == 1.4 &&
            assembly.connectors[0].extension_limit_m == 1.5,
        "vertical spring and weight authored inputs are frozen");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_fixture_seed(chain, &assembly));
    CMS_TEST_CHECK_MSG(
        suite,
        assembly.node_count == 3u && assembly.connector_count == 2u &&
            assembly.nodes[0].authored_y_m == 2.1 && assembly.nodes[0].fixed &&
            assembly.nodes[1].authored_y_m == 1.2 && assembly.nodes[1].mass_kg == 0.75 &&
            assembly.nodes[2].authored_y_m == 0.3 && assembly.nodes[2].mass_kg == 0.75 &&
            assembly.connectors[0].node_a_index == 0u &&
            assembly.connectors[0].node_b_index == 1u &&
            assembly.connectors[1].node_a_index == 1u &&
            assembly.connectors[1].node_b_index == 2u &&
            assembly.connectors[0].rest_length_m == 0.7 &&
            assembly.connectors[1].rest_length_m == 0.7 &&
            assembly.connectors[0].stiffness_n_per_m == 32.0 &&
            assembly.connectors[1].damping_n_s_per_m == 1.1,
        "two-mass chain authored inputs and connector registration are frozen");
}

static void test_repeat_and_per_tick_evidence(CmsTestSuite *suite) {
    size_t case_index;
    for (case_index = 0u;
         case_index < connected_mechanics_sim_fixture_case_count();
         ++case_index) {
        const ConnectedMechanicsFixtureCase *fixture_case =
            connected_mechanics_sim_fixture_case_at(case_index);
        ConnectedMechanicsFixtureRun run;
        size_t tick_index;
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_fixture_run_repeat(fixture_case, &run));
        CMS_TEST_CHECK_MSG(
            suite,
            run.code == CONNECTED_MECHANICS_FIXTURE_RUN_OK && run.accepted &&
                run.finite && run.expected_match && run.exact_replay && run.digest != 0u &&
                run.evidence_count == (size_t)fixture_case->tick_count &&
                run.evidence_capacity == CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY &&
                run.node_count <= run.node_capacity &&
                run.connector_count <= run.connector_capacity &&
                run.terminal == CONNECTED_MECHANICS_FIXTURE_TERMINAL_HORIZON_REACHED,
            "accepted fixture has bounded evidence, frozen expectations, and exact replay");
        for (tick_index = 0u; tick_index < run.evidence_count; ++tick_index) {
            const ConnectedMechanicsFixtureTickEvidence *tick = &run.evidence[tick_index];
            CMS_TEST_CHECK_MSG(
                suite,
                tick->tick_index == (uint32_t)(tick_index + 1u) && tick->finite &&
                    tick->node_count == run.node_count &&
                    tick->node_capacity == run.node_capacity &&
                    tick->connector_count == run.connector_count &&
                    tick->connector_capacity == run.connector_capacity &&
                    close_for_case(
                        fixture_case,
                        tick->measurements.simulation_time_s,
                        (double)(tick_index + 1u) * fixture_case->fixed_dt_seconds) &&
                    isfinite(tick->measurements.total_energy_j) &&
                    isfinite(tick->measurements.maximum_extension_m) &&
                    isfinite(tick->measurements.maximum_force_n),
                "every K0 tick exposes indexed node, connector, energy, finite, and capacity evidence");
        }
    }
}

static void test_reversed_connector_registration(CmsTestSuite *suite) {
    const ConnectedMechanicsFixtureCase *fixture_case =
        connected_mechanics_sim_fixture_case_find("k0_two_mass_chain");
    ConnectedMechanicsDynamicAssembly canonical_assembly;
    ConnectedMechanicsDynamicAssembly reversed_assembly;
    ConnectedMechanicsFixtureRun canonical;
    ConnectedMechanicsFixtureRun reversed;
    ConnectedMechanicsSpringDamper temporary;
    size_t tick_index;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_fixture_seed(fixture_case, &canonical_assembly));
    reversed_assembly = canonical_assembly;
    temporary = reversed_assembly.connectors[0];
    reversed_assembly.connectors[0] = reversed_assembly.connectors[1];
    reversed_assembly.connectors[1] = temporary;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_fixture_run_assembly(
            fixture_case, &canonical_assembly, &canonical));
    (void)connected_mechanics_sim_fixture_run_assembly(
        fixture_case, &reversed_assembly, &reversed);
    CMS_TEST_REQUIRE(
        suite,
        reversed.evidence_count == canonical.evidence_count && reversed.finite);
    for (tick_index = 0u; tick_index < canonical.evidence_count; ++tick_index) {
        const ConnectedMechanicsFixtureTickEvidence *left = &canonical.evidence[tick_index];
        const ConnectedMechanicsFixtureTickEvidence *right = &reversed.evidence[tick_index];
        size_t node_index;
        for (node_index = 0u; node_index < canonical.node_count; ++node_index) {
            CMS_TEST_CHECK_MSG(
                suite,
                close_for_case(fixture_case,
                               left->nodes[node_index].position_x_m,
                               right->nodes[node_index].position_x_m) &&
                    close_for_case(fixture_case,
                                   left->nodes[node_index].position_y_m,
                                   right->nodes[node_index].position_y_m) &&
                    close_for_case(fixture_case,
                                   left->nodes[node_index].velocity_x_m_per_s,
                                   right->nodes[node_index].velocity_x_m_per_s) &&
                    close_for_case(fixture_case,
                                   left->nodes[node_index].velocity_y_m_per_s,
                                   right->nodes[node_index].velocity_y_m_per_s),
                "connector registration order preserves node motion within the frozen tolerance");
        }
        CMS_TEST_CHECK_MSG(
            suite,
            close_for_case(fixture_case,
                           left->constraints[0].extension_m,
                           right->constraints[1].extension_m) &&
                close_for_case(fixture_case,
                               left->constraints[1].extension_m,
                               right->constraints[0].extension_m) &&
                close_for_case(fixture_case,
                               left->measurements.total_energy_j,
                               right->measurements.total_energy_j),
            "reversed connector registration preserves mapped constraint and energy evidence");
    }
}

static void test_typed_rejections(CmsTestSuite *suite) {
    const ConnectedMechanicsFixtureCase *fixture_case =
        connected_mechanics_sim_fixture_case_find("k0_vertical_spring_weight");
    ConnectedMechanicsFixtureCase invalid_case;
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsFixtureRun run;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_fixture_seed(fixture_case, &assembly));
    invalid_case = *fixture_case;
    invalid_case.tick_count = CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY + 1u;
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_fixture_run_assembly(&invalid_case, &assembly, &run) &&
            run.code == CONNECTED_MECHANICS_FIXTURE_RUN_CAPACITY_EXCEEDED &&
            run.terminal == CONNECTED_MECHANICS_FIXTURE_TERMINAL_REJECTED &&
            run.evidence_count == 0u,
        "over-capacity horizons are rejected before partial evidence is emitted");
    invalid_case = *fixture_case;
    invalid_case.absolute_tolerance = 0.0;
    invalid_case.relative_tolerance = 0.0;
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_fixture_run_assembly(&invalid_case, &assembly, &run) &&
            run.code == CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_CASE &&
            !connected_mechanics_sim_fixture_values_close(1.0, 1.0, 0.0, 0.0) &&
            !connected_mechanics_sim_fixture_values_close(NAN, 1.0, 1e-10, 1e-9),
        "ambiguous zero-tolerance and non-finite comparisons fail closed");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_fixture_contract");
    test_frozen_catalog(&suite);
    test_frozen_initial_state(&suite);
    test_repeat_and_per_tick_evidence(&suite);
    test_reversed_connector_registration(&suite);
    test_typed_rejections(&suite);
    return cms_test_suite_finish(&suite);
}
