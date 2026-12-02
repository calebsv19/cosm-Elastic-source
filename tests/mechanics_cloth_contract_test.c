#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>

static void test_topology_and_replay(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch(&assembly));
    CMS_TEST_CHECK_MSG(suite, assembly.node_count == 9u && assembly.constraint_count == 32u &&
        assembly.constraint_iterations == 16u, "K4 compiler fits the fixed 3x3 topology in the protected capacity");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &left,
        &left_scratch, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
        &right_scratch, &right_published, &diagnostics));
    for (step = 0u; step < 576u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left, &left_scratch,
            1.0 / 480.0, &left_published, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right, &right_scratch,
            1.0 / 480.0, &right_published, &diagnostics));
        if (step == 63u) {
            CMS_TEST_CHECK_MSG(suite,
                memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
                "K4 cloth fixture replay is exact over the protected 64-substep horizon");
        }
    }
    CMS_TEST_CHECK_MSG(suite, left.constraint_diagnostics.executed_iterations == 16u &&
        left.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA].constraint_count == 4u &&
        left.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT].constraint_count == 2u &&
        left.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH].constraint_count == 12u &&
        left.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR].constraint_count == 8u &&
        left.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND].constraint_count == 6u,
        "K4 publishes grouped constraint diagnostics for the fixed cloth topology");
    CMS_TEST_CHECK_MSG(suite,
        fabs(left.particles[0].position_x_m + 0.22) < 1e-10 &&
            fabs(left.particles[0].position_y_m - 1.25) < 1e-10 &&
            fabs(left.particles[2].position_x_m - 0.22) < 1e-10 &&
            fabs(left.particles[2].position_y_m - 1.25) < 1e-10,
        "the two attachment-held corners remain fixed at their authored targets");
    CMS_TEST_CHECK_MSG(suite,
        left.particles[1].position_y_m < 1.16 &&
            left.particles[4].position_y_m < 0.96 &&
            left.particles[7].position_y_m < 0.72,
        "the compliant cloth forms an observable gravity-driven hanging profile by 1.2 seconds");
    CMS_TEST_CHECK_MSG(suite, memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
        "K4 cloth fixture replay remains exact through the visual-review horizon");
}

static void test_static_floor_contact(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch_on_floor(&assembly));
    CMS_TEST_CHECK_MSG(suite,
        assembly.static_collider_count == 1u && assembly.contact_iterations == 2u &&
        assembly.static_colliders[0].kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX,
        "K5 cloth fixture declares one explicit, bounded static floor collider");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &left,
        &left_scratch, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
        &right_scratch, &right_published, &diagnostics));
    for (step = 0u; step < 1440u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left, &left_scratch,
            1.0 / 480.0, &left_published, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right, &right_scratch,
            1.0 / 480.0, &right_published, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite,
        left.contact_diagnostics.candidate_count == 18u &&
        left.measurements.peak_contact_count > 0u &&
        left.measurements.peak_contact_impulse_kg_mps > 0.0,
        "K5 resolves cloth-floor candidates through the shared contact and rigid-body kernels");
    CMS_TEST_CHECK_MSG(suite,
        left.particles[6].position_y_m >= 0.655 - 1e-8 &&
        left.particles[7].position_y_m >= 0.655 - 1e-8 &&
        left.particles[8].position_y_m >= 0.655 - 1e-8 &&
        left.measurements.maximum_penetration_m <= 0.03,
        "the lower cloth row remains outside the static floor with a bounded discrete-time penetration");
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
        "K5 static cloth contact remains an exact deterministic replay");
}

static void test_kinematic_impact_contact(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_impact(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &left,
        &left_scratch, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
        &right_scratch, &right_published, &diagnostics));
    for (step = 0u; step < 480u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left, &left_scratch,
            1.0 / 480.0, &left_published, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right, &right_scratch,
            1.0 / 480.0, &right_published, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite,
        left_published.kinematic_bodies[0].position_x_m > -0.01 &&
        left.measurements.peak_contact_count > 0u &&
        left.measurements.peak_contact_impulse_kg_mps > 0.0,
        "K5 kinematic disc advances through the world and transfers shared rigid-contact impulse to the cloth");
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
        "K5 kinematic impact has exact deterministic replay evidence");
}

static void test_kinematic_anchor_blocking(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_anchor_block(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
        &scratch, &published, &diagnostics));
    for (step = 0u; step < 480u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &state, &scratch,
            1.0 / 480.0, &published, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite,
        fabs(state.particles[0].position_x_m + 0.22) < 1e-10 &&
        fabs(state.particles[0].position_y_m - 1.25) < 1e-10 &&
        state.kinematic_body_blocked[0] &&
        state.contact_diagnostics.kinematic_block_count == 1u &&
        published.kinematic_bodies[0].position_x_m <= -0.355 + 1e-10 &&
        fabs(published.kinematic_bodies[0].velocity_x_m_per_s) < 1e-12,
        "a swept K5 kinematic disc stops at an attachment-held anchor without displacing it");
}

static void test_k6_broadphase_self_contact(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_folded_strip_self_contact(&assembly));
    CMS_TEST_CHECK_MSG(suite,
        assembly.self_contact_enabled && assembly.particle_contact_radius_m == 0.08 &&
            assembly.contact_iterations == 4u && assembly.constraint_count == 4u,
        "K6 folded strip declares explicit self-contact thickness, quality, and bounded topology");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &left,
        &left_scratch, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
        &right_scratch, &right_published, &diagnostics));
    for (step = 0u; step < 480u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left, &left_scratch,
            1.0 / 480.0, &left_published, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right, &right_scratch,
            1.0 / 480.0, &right_published, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite,
        left.measurements.peak_contact_count > 0u,
        "K6 spatially culled candidates retain non-neighbour self contact and exclude structural pairs");
    CMS_TEST_CHECK_MSG(suite,
        hypot(left.particles[3].position_x_m - left.particles[2].position_x_m,
              left.particles[3].position_y_m - left.particles[2].position_y_m) >= 0.16 - 1e-7,
        "K6 keeps the folded free cloth layers outside their combined contact thickness");
    CMS_TEST_CHECK_MSG(suite, memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
        "K6 folded self-contact replay is exact over the deterministic proof horizon");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch_floor_box(&assembly));
    CMS_TEST_CHECK_MSG(suite, assembly.static_collider_count == 2u,
        "K6 external-contact proving fixture combines the floor and a raised box");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_strand_seed_hanging_pair_kinematic_push(&assembly));
    CMS_TEST_CHECK_MSG(suite, assembly.kinematic_body_count == 1u && assembly.self_contact_enabled,
        "K6 strand-pair push proving fixture combines prescribed impact and self-contact policy");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_cloth_contract");
    test_topology_and_replay(&suite);
    test_static_floor_contact(&suite);
    test_kinematic_impact_contact(&suite);
    test_kinematic_anchor_blocking(&suite);
    test_k6_broadphase_self_contact(&suite);
    return cms_test_suite_finish(&suite);
}
