#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>

static void test_topology_and_replay(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t index;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_strand_seed_hanging_rope(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
        &scratch, &published, &diagnostics));
    for (index = 0u; index < 32u; ++index) CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, world.particle_count == 8u && world.constraint_count == 13u &&
        fabs(state.particles[0].position_y_m) < 1e-12 &&
        state.constraint_diagnostics.maximum_residual_m < 0.02,
        "hanging rope compiles to bounded stretch constraints with a fixed root");
}

static void test_wind(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly hair;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    double a = connected_mechanics_sim_strand_wind_x_n("hair_tuft_wind_v1", 3u, 0.5, 0.15);
    double b = connected_mechanics_sim_strand_wind_x_n("hair_tuft_wind_v1", 3u, 0.5, 0.15);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_strand_seed_hair_wind(&hair));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(
        &hair, &world, &state, &scratch, &published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_accumulate_forces(
        &world, &state, 1.0 / 480.0, &scratch, &diagnostics));
    {
        double force_at_start = scratch.force_x_n[1];
        state.measurements.simulation_time_s = 0.5;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_accumulate_forces(
            &world, &state, 1.0 / 480.0, &scratch, &diagnostics));
        CMS_TEST_CHECK_MSG(suite, force_at_start != scratch.force_x_n[1] &&
            hair.linear_damping_n_s_per_m > 0.0 && hair.wind_amplitude_n == 0.15 &&
            hair.constraint_iterations == 12u,
            "hair wind is runtime-varying and has explicit damping and solver quality");
    }
    CMS_TEST_CHECK_MSG(suite, a == b && isfinite(a) && hair.nodes[1].external_force_x_n == 0.0 &&
        strcmp(hair.fixture_id, "hair_tuft_wind_v1") == 0,
        "wind sampling is deterministic while authored loads remain separate");
}

static void test_long_rope_fixed_support(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    const ConnectedMechanicsMechanicsPreset *preset =
        connected_mechanics_sim_mechanics_preset_find("rope_long_contact_v1");
    size_t index;
    size_t stretch_count = 0u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_mechanics_preset_seed(preset, &assembly));
    CMS_TEST_CHECK_MSG(suite, assembly.nodes[0].fixed && assembly.constraint_count == 29u,
        "long rope uses a fixed particle root and retains every stretch and bend link");
    for (index = 0u; index < assembly.constraint_count; ++index) {
        if (assembly.constraints[index].family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH) {
            stretch_count += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(suite, stretch_count == 15u,
        "long rope retains the root-to-first-particle stretch constraint");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
        &scratch, &published, &diagnostics));
    for (index = 0u; index < 480u; ++index) CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0,
            &published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        state.particles[0].position_x_m == assembly.nodes[0].authored_x_m &&
            state.particles[0].position_y_m == assembly.nodes[0].authored_y_m &&
            state.particles[0].velocity_x_m_per_s == 0.0 &&
            state.particles[0].velocity_y_m_per_s == 0.0,
        "long-rope support remains exactly immovable while the strand simulates");
}

int main(void) { CmsTestSuite suite; cms_test_suite_init(&suite, "mechanics_strand_contract"); test_topology_and_replay(&suite); test_wind(&suite); test_long_rope_fixed_support(&suite); return cms_test_suite_finish(&suite); }
