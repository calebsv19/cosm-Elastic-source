#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool close_to(double actual, double expected) {
    double tolerance = fmax(1e-8, fabs(expected) * 1e-6);
    return fabs(actual - expected) <= tolerance;
}

static bool set_id(char *destination, size_t capacity, const char *source) {
    int written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

static bool seed_single_member(
    ConnectedMechanicsModel *model,
    const char *experiment_id,
    ConnectedMechanicsSupportKind support_b,
    double force_x_n,
    double force_y_n) {
    ConnectedMechanicsMaterial *material;
    ConnectedMechanicsSection *section;
    ConnectedMechanicsNode *nodes;
    ConnectedMechanicsMember *member;
    ConnectedMechanicsSupport *supports;
    ConnectedMechanicsPointLoad *load;
    if (model == NULL) {
        return false;
    }
    connected_mechanics_sim_model_init(model);
    material = &model->materials[0];
    section = &model->sections[0];
    nodes = &model->nodes[0];
    member = &model->members[0];
    supports = &model->supports[0];
    load = &model->loads[0];
    model->material_count = 1u;
    model->section_count = 1u;
    model->experiment_count = 1u;
    model->node_count = 2u;
    model->member_count = 1u;
    model->support_count = 2u;
    model->load_count = 1u;
    material->youngs_modulus_pa = 200e9;
    material->density_kg_per_m3 = 7800.0;
    material->allowable_stress_pa = 250e6;
    section->width_m = 0.1;
    section->height_m = 0.2;
    nodes[1].x_m = 2.0;
    load->force_x_n = force_x_n;
    load->force_y_n = force_y_n;
    supports[0].kind = CONNECTED_MECHANICS_SUPPORT_FIXED;
    supports[1].kind = support_b;
    return set_id(material->id, sizeof(material->id), "steel") &&
           set_id(section->id, sizeof(section->id), "rect") &&
           set_id(model->experiments[0].id,
                  sizeof(model->experiments[0].id), experiment_id) &&
           set_id(nodes[0].id, sizeof(nodes[0].id), "a") &&
           set_id(nodes[0].experiment_id,
                  sizeof(nodes[0].experiment_id), experiment_id) &&
           set_id(nodes[1].id, sizeof(nodes[1].id), "b") &&
           set_id(nodes[1].experiment_id,
                  sizeof(nodes[1].experiment_id), experiment_id) &&
           set_id(member->id, sizeof(member->id), "beam") &&
           set_id(member->experiment_id,
                  sizeof(member->experiment_id), experiment_id) &&
           set_id(member->node_a_id, sizeof(member->node_a_id), "a") &&
           set_id(member->node_b_id, sizeof(member->node_b_id), "b") &&
           set_id(member->material_id, sizeof(member->material_id), "steel") &&
           set_id(member->section_id, sizeof(member->section_id), "rect") &&
           set_id(supports[0].id, sizeof(supports[0].id), "fixed") &&
           set_id(supports[0].experiment_id,
                  sizeof(supports[0].experiment_id), experiment_id) &&
           set_id(supports[0].node_id, sizeof(supports[0].node_id), "a") &&
           set_id(supports[1].id, sizeof(supports[1].id), "end") &&
           set_id(supports[1].experiment_id,
                  sizeof(supports[1].experiment_id), experiment_id) &&
           set_id(supports[1].node_id, sizeof(supports[1].node_id), "b") &&
           set_id(load->id, sizeof(load->id), "tip_load") &&
           set_id(load->experiment_id,
                  sizeof(load->experiment_id), experiment_id) &&
           set_id(load->node_id, sizeof(load->node_id), "b") &&
           connected_mechanics_sim_model_validate(model);
}

static bool seed_center_loaded_span(ConnectedMechanicsModel *model) {
    ConnectedMechanicsNode *nodes;
    ConnectedMechanicsMember *members;
    ConnectedMechanicsSupport *supports;
    ConnectedMechanicsPointLoad *load;
    if (model == NULL) {
        return false;
    }
    connected_mechanics_sim_model_init(model);
    model->material_count = 1u;
    model->section_count = 1u;
    model->experiment_count = 1u;
    model->node_count = 3u;
    model->member_count = 2u;
    model->support_count = 2u;
    model->load_count = 1u;
    model->materials[0].youngs_modulus_pa = 200e9;
    model->materials[0].density_kg_per_m3 = 7800.0;
    model->materials[0].allowable_stress_pa = 250e6;
    model->sections[0].width_m = 0.1020620726;
    model->sections[0].height_m = 0.0979795897;
    nodes = model->nodes;
    members = model->members;
    supports = model->supports;
    load = &model->loads[0];
    nodes[1].x_m = 2.0;
    nodes[2].x_m = 4.0;
    supports[0].kind = CONNECTED_MECHANICS_SUPPORT_PIN;
    supports[1].kind = CONNECTED_MECHANICS_SUPPORT_ROLLER_Y;
    load->force_y_n = -10000.0;
    return set_id(model->materials[0].id, sizeof(model->materials[0].id), "steel") &&
           set_id(model->sections[0].id, sizeof(model->sections[0].id), "rect") &&
           set_id(model->experiments[0].id, sizeof(model->experiments[0].id), "centre") &&
           set_id(nodes[0].id, sizeof(nodes[0].id), "a") &&
           set_id(nodes[1].id, sizeof(nodes[1].id), "mid") &&
           set_id(nodes[2].id, sizeof(nodes[2].id), "b") &&
           set_id(nodes[0].experiment_id, sizeof(nodes[0].experiment_id), "centre") &&
           set_id(nodes[1].experiment_id, sizeof(nodes[1].experiment_id), "centre") &&
           set_id(nodes[2].experiment_id, sizeof(nodes[2].experiment_id), "centre") &&
           set_id(members[0].id, sizeof(members[0].id), "left") &&
           set_id(members[1].id, sizeof(members[1].id), "right") &&
           set_id(members[0].experiment_id, sizeof(members[0].experiment_id), "centre") &&
           set_id(members[1].experiment_id, sizeof(members[1].experiment_id), "centre") &&
           set_id(members[0].node_a_id, sizeof(members[0].node_a_id), "a") &&
           set_id(members[0].node_b_id, sizeof(members[0].node_b_id), "mid") &&
           set_id(members[1].node_a_id, sizeof(members[1].node_a_id), "mid") &&
           set_id(members[1].node_b_id, sizeof(members[1].node_b_id), "b") &&
           set_id(members[0].material_id, sizeof(members[0].material_id), "steel") &&
           set_id(members[1].material_id, sizeof(members[1].material_id), "steel") &&
           set_id(members[0].section_id, sizeof(members[0].section_id), "rect") &&
           set_id(members[1].section_id, sizeof(members[1].section_id), "rect") &&
           set_id(supports[0].id, sizeof(supports[0].id), "pin") &&
           set_id(supports[1].id, sizeof(supports[1].id), "roller") &&
           set_id(supports[0].experiment_id, sizeof(supports[0].experiment_id), "centre") &&
           set_id(supports[1].experiment_id, sizeof(supports[1].experiment_id), "centre") &&
           set_id(supports[0].node_id, sizeof(supports[0].node_id), "a") &&
           set_id(supports[1].node_id, sizeof(supports[1].node_id), "b") &&
           set_id(load->id, sizeof(load->id), "centre_load") &&
           set_id(load->experiment_id, sizeof(load->experiment_id), "centre") &&
           set_id(load->node_id, sizeof(load->node_id), "mid") &&
           connected_mechanics_sim_model_validate(model);
}

static void test_four_beam_fixture(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsComparison comparison;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_model_seed_four_beams(&model));
    CMS_TEST_CHECK_MSG(
        suite,
        model.material_count == 3u && model.section_count == 3u &&
            model.experiment_count == 4u && model.node_count == 12u &&
            model.member_count == 8u,
        "four-beam fixture separates materials, sections, members, and experiments");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_solve_comparison(&model, &comparison));
    CMS_TEST_CHECK_MSG(
        suite,
        comparison.result_count == 4u &&
            comparison.results[0].code == CONNECTED_MECHANICS_SOLVE_OK &&
            comparison.results[1].code == CONNECTED_MECHANICS_SOLVE_OK &&
            comparison.results[2].code == CONNECTED_MECHANICS_SOLVE_OK &&
            comparison.results[3].code == CONNECTED_MECHANICS_SOLVE_OK,
        "all four frozen variants solve successfully");
    CMS_TEST_CHECK_MSG(
        suite,
        comparison.results[0].maximum_displacement_m > comparison.results[2].maximum_displacement_m &&
            comparison.results[0].maximum_displacement_m > comparison.results[1].maximum_displacement_m &&
            comparison.results[3].maximum_displacement_m < comparison.results[0].maximum_displacement_m,
        "comparison reflects the expected E-times-I stiffness ordering");
    CMS_TEST_CHECK_MSG(
        suite,
        comparison.results[0].mass_kg > 0.0 && comparison.results[0].maximum_utilization > 0.0 &&
            comparison.results[0].members[0].maximum_stress_pa > 0.0,
        "comparison recovers mass, utilisation, and member forces");
}

static void test_underconstrained_diagnostic(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsExperimentResult result;
    connected_mechanics_sim_model_init(&model);
    model.material_count = 1u;
    CMS_TEST_REQUIRE(suite, set_id(model.materials[0].id, sizeof(model.materials[0].id), "steel"));
    model.materials[0].youngs_modulus_pa = 200e9;
    model.materials[0].density_kg_per_m3 = 7800.0;
    model.materials[0].allowable_stress_pa = 250e6;
    model.section_count = 1u;
    CMS_TEST_REQUIRE(suite, set_id(model.sections[0].id, sizeof(model.sections[0].id), "rect"));
    model.sections[0].width_m = 0.1;
    model.sections[0].height_m = 0.1;
    model.experiment_count = 1u;
    CMS_TEST_REQUIRE(suite, set_id(model.experiments[0].id, sizeof(model.experiments[0].id), "free"));
    model.node_count = 2u;
    CMS_TEST_REQUIRE(suite,
        set_id(model.nodes[0].id, sizeof(model.nodes[0].id), "a") &&
        set_id(model.nodes[0].experiment_id, sizeof(model.nodes[0].experiment_id), "free") &&
        set_id(model.nodes[1].id, sizeof(model.nodes[1].id), "b") &&
        set_id(model.nodes[1].experiment_id, sizeof(model.nodes[1].experiment_id), "free"));
    model.nodes[1].x_m = 2.0;
    model.member_count = 1u;
    CMS_TEST_REQUIRE(suite,
        set_id(model.members[0].id, sizeof(model.members[0].id), "beam") &&
        set_id(model.members[0].experiment_id, sizeof(model.members[0].experiment_id), "free") &&
        set_id(model.members[0].node_a_id, sizeof(model.members[0].node_a_id), "a") &&
        set_id(model.members[0].node_b_id, sizeof(model.members[0].node_b_id), "b") &&
        set_id(model.members[0].material_id, sizeof(model.members[0].material_id), "steel") &&
        set_id(model.members[0].section_id, sizeof(model.members[0].section_id), "rect"));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_model_validate(&model));
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_solve_experiment(&model, "free", &result) &&
            result.code == CONNECTED_MECHANICS_SOLVE_UNDERCONSTRAINED,
        "free frame returns a typed underconstrained diagnostic");
}

static void test_known_center_load(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsComparison comparison;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_model_seed_four_beams(&model));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_solve_comparison(&model, &comparison));
    CMS_TEST_CHECK_MSG(
        suite,
        close_to(comparison.results[0].displacement_y_m[1], -0.0474074074074074) &&
            close_to(comparison.results[0].reaction_y_n[0], 2500.0) &&
            close_to(comparison.results[0].reaction_y_n[2], 2500.0),
        "simply-supported centre load matches frozen Euler-Bernoulli values");
}

static void test_documented_center_load_oracle(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsExperimentResult result;
    CMS_TEST_REQUIRE(suite, seed_center_loaded_span(&model));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_solve_experiment(&model, "centre", &result));
    CMS_TEST_CHECK_MSG(
        suite,
        close_to(result.displacement_y_m[1], -0.00833333333333333) &&
            close_to(result.reaction_y_n[0], 5000.0) &&
            close_to(result.reaction_y_n[2], 5000.0) &&
            close_to(fabs(result.members[0].bending_moment_b_nm), 10000.0),
        "documented simply-supported centre-load oracle matches displacement, reactions, and moment");
}

static void test_axial_member_sanity(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsExperimentResult result;
    CMS_TEST_REQUIRE(
        suite,
        seed_single_member(
            &model,
            "axial",
            CONNECTED_MECHANICS_SUPPORT_ROLLER_Y,
            10000.0,
            0.0));
    model.sections[0].height_m = 0.1;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_solve_experiment(&model, "axial", &result));
    CMS_TEST_CHECK_MSG(
        suite,
        close_to(result.displacement_x_m[1], 1e-5) &&
            close_to(result.reaction_x_n[0], -10000.0) &&
            close_to(result.members[0].axial_force_a_n, -10000.0),
        "axial member displacement and reaction match the frozen EA/L oracle");
}

static void test_cantilever_tip_load(CmsTestSuite *suite) {
    ConnectedMechanicsModel model;
    ConnectedMechanicsExperimentResult result;
    CMS_TEST_REQUIRE(
        suite,
        seed_single_member(
            &model,
            "cantilever",
            CONNECTED_MECHANICS_SUPPORT_ROLLER_Y,
            0.0,
            -10000.0));
    model.nodes[1].x_m = 3.0;
    model.sections[0].width_m = 0.1020620726;
    model.sections[0].height_m = 0.0979795897;
    /* The end roller is replaced by the free cantilever end after validation. */
    model.support_count = 1u;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_model_validate(&model));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_solve_experiment(&model, "cantilever", &result));
    CMS_TEST_CHECK_MSG(
        suite,
        close_to(result.displacement_y_m[1], -0.05625) &&
            close_to(result.reaction_y_n[0], 10000.0) &&
            close_to(fabs(result.members[0].bending_moment_a_nm), 30000.0),
        "cantilever tip deflection and reaction match the frozen PL-cubed/3EI oracle");
}

static void test_dynamic_vertical_fixture(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsDynamicRuntime runtime;
    double initial_y;
    size_t step;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_runtime_reset(&assembly, &runtime));
    initial_y = runtime.nodes[1].position_y_m;
    for (step = 0u; step < 4u; ++step) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_runtime_advance(&assembly, &runtime, 1.0 / 480.0));
    }
    CMS_TEST_CHECK_MSG(
        suite,
        runtime.nodes[0].position_y_m == assembly.nodes[0].authored_y_m &&
            runtime.nodes[0].velocity_y_m_per_s == 0.0 &&
            runtime.nodes[1].position_y_m < initial_y,
        "fixed anchor remains fixed while gravity moves the weight downward");
    CMS_TEST_CHECK_MSG(
        suite,
        close_to(runtime.measurements.simulation_time_s, 1.0 / 120.0) &&
            isfinite(runtime.measurements.total_energy_j) &&
            runtime.constraints[0].length_m > 0.0 &&
            runtime.measurements.maximum_force_n > 0.0,
        "M2 emits finite extension, force, energy, and exact fixed-tick time");
}

static void test_dynamic_reset_replay_and_invalid_fixture(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsDynamicRuntime first;
    ConnectedMechanicsDynamicRuntime second;
    ConnectedMechanicsDynamicAssembly invalid;
    size_t step;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(&assembly, &first));
    for (step = 0u; step < 80u; ++step) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_runtime_advance(&assembly, &first, 1.0 / 480.0));
    }
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(&assembly, &second));
    for (step = 0u; step < 80u; ++step) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_runtime_advance(&assembly, &second, 1.0 / 480.0));
    }
    CMS_TEST_CHECK_MSG(
        suite,
        memcmp(&first, &second, sizeof(first)) == 0,
        "M2 reset/replay yields byte-identical runtime state");
    invalid = assembly;
    invalid.connectors[0].node_b_index = invalid.connectors[0].node_a_index;
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_dynamic_assembly_validate(&invalid) &&
            !connected_mechanics_sim_dynamic_runtime_advance(&invalid, &second, 1.0 / 480.0),
        "invalid connector is rejected without a dynamic solve");
}

static void test_dynamic_two_mass_chain_fixture(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsDynamicRuntime runtime;
    double upper_initial_y;
    double lower_initial_y;
    size_t step;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(&assembly));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_runtime_reset(&assembly, &runtime));
    upper_initial_y = runtime.nodes[1].position_y_m;
    lower_initial_y = runtime.nodes[2].position_y_m;
    for (step = 0u; step < 4u; ++step) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_runtime_advance(
                &assembly, &runtime, 1.0 / 480.0));
    }
    CMS_TEST_CHECK_MSG(suite,
        assembly.connector_count == 2u &&
            strcmp(assembly.connectors[0].id, "upper_spring") == 0 &&
            strcmp(assembly.connectors[1].id, "lower_spring") == 0 &&
            runtime.nodes[1].position_y_m < upper_initial_y &&
            runtime.nodes[2].position_y_m < lower_initial_y &&
            runtime.constraints[0].length_m > 0.0 &&
            runtime.constraints[1].length_m > 0.0 &&
            runtime.trail_count == 5u,
        "two-mass chain accumulates ordered connector state and a bounded trail");
}

static void test_dynamic_authoring_request_atomic_graph_edits(CmsTestSuite *suite) {
    const char *request =
        "CMS_AUTHORING_REQUEST 1.0\n"
        "set_load,weight,4.0,-12.0\n"
        "add_node,side_mass,0.8,0.65,0.5,0\n"
        "add_connector,side_spring,weight,side_mass,0.8,28.0,1.0,1.2\n";
    const char *bad_request =
        "CMS_AUTHORING_REQUEST 1.0\n"
        "add_connector,duplicate,weight,anchor,1.0,20.0,1.0,1.0\n";
    ConnectedMechanicsDynamicAssembly source;
    ConnectedMechanicsDynamicAssembly result;
    ConnectedMechanicsAuthoringResult authoring;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&source));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_authoring_apply_request(&source, request, &result, &authoring));
    CMS_TEST_CHECK_MSG(suite,
        authoring.code == CONNECTED_MECHANICS_AUTHORING_OK && authoring.operation_count == 3u &&
            result.node_count == 3u && result.connector_count == 2u &&
            strcmp(result.fixture_id, "authored_custom_v1") == 0 &&
            close_to(result.nodes[1].external_force_x_n, 4.0) &&
            connected_mechanics_sim_dynamic_assembly_validate(&result),
        "M4 request adds a bounded graph and load through one validated candidate");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_dynamic_authoring_apply_request(&source, bad_request, &result, &authoring) &&
            authoring.code == CONNECTED_MECHANICS_AUTHORING_VALIDATION_FAILED &&
            source.node_count == 2u && source.connector_count == 1u &&
            strcmp(source.fixture_id, "vertical_spring_weight_v1") == 0,
        "M4 rejects a duplicate connection without mutating the source assembly");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_contract");
    test_four_beam_fixture(&suite);
    test_underconstrained_diagnostic(&suite);
    test_known_center_load(&suite);
    test_documented_center_load_oracle(&suite);
    test_axial_member_sanity(&suite);
    test_cantilever_tip_load(&suite);
    test_dynamic_vertical_fixture(&suite);
    test_dynamic_reset_replay_and_invalid_fixture(&suite);
    test_dynamic_two_mass_chain_fixture(&suite);
    test_dynamic_authoring_request_atomic_graph_edits(&suite);
    return cms_test_suite_finish(&suite);
}
