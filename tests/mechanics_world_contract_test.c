#include "connected_mechanics_sim/mechanics/mechanics_fixture.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/project/project.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>
#include <stdio.h>

static void test_compile_identity_and_capacity(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsCompiledWorld world_before;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    size_t index = 99u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(&assembly));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_compile(&assembly, &world, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        world.compiled && strcmp(world.source_fixture_id, assembly.fixture_id) == 0 &&
        world.particle_count == 3u && world.connection_count == 2u &&
        world.connections[0].kind == CONNECTED_MECHANICS_WORLD_CONNECTION_SPRING_DAMPER &&
        diagnostics.code == CONNECTED_MECHANICS_WORLD_OK &&
        diagnostics.capacity.particle_count == 3u &&
        diagnostics.capacity.particle_capacity == CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY &&
        diagnostics.capacity.connection_count == 2u &&
        diagnostics.capacity.connection_capacity == CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY &&
        diagnostics.capacity.force_slot_count == 3u && diagnostics.capacity.within_capacity,
        "compiled world exposes typed connections and explicit bounded capacity readback");
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_world_find_particle(&world, "lower_mass", &index) && index == 2u &&
        connected_mechanics_sim_world_find_connection(&world, "upper_spring", &index) && index == 0u &&
        !connected_mechanics_sim_world_find_particle(&world, "missing", &index),
        "compiled-world stable IDs resolve independently of authored storage");
    assembly.nodes[2].mass_kg = 123.0;
    assembly.connectors[0].stiffness_n_per_m = 456.0;
    CMS_TEST_CHECK_MSG(suite,
        world.particles[2].mass_kg == 0.75 && world.connections[0].stiffness_n_per_m == 32.0,
        "runtime world is a distinct compile product rather than an authored alias");

    assembly.node_count = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY + 1u;
    world_before = world;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_world_compile(&assembly, &world, &diagnostics) &&
        diagnostics.code == CONNECTED_MECHANICS_WORLD_CAPACITY_EXCEEDED &&
        diagnostics.capacity.particle_count == CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY + 1u &&
        !diagnostics.capacity.within_capacity &&
        memcmp(&world, &world_before, sizeof(world)) == 0,
        "over-capacity authored counts fail without replacing the last compiled world");
}

static void test_separated_passes_and_publication(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime published;
    ConnectedMechanicsDynamicRuntime before;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly) &&
        connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state, &scratch,
            &published, &diagnostics));
    before = published;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_accumulate_forces(&world, &state, 1.0 / 480.0,
            &scratch, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        scratch.stage == CONNECTED_MECHANICS_WORLD_PASS_FORCES_ACCUMULATED &&
        scratch.force_y_n[1] == -9.81 && memcmp(&before, &published, sizeof(before)) == 0,
        "force accumulation is separate and does not publish partial state");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_evaluate_connections(&world, &state, &scratch, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        scratch.stage == CONNECTED_MECHANICS_WORLD_PASS_CONNECTIONS_EVALUATED &&
        state.connections[0].spring_force_n != 0.0 &&
        memcmp(&before, &published, sizeof(before)) == 0,
        "typed connection evaluation is separate from publication");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_integrate(&world, &state, &scratch, &diagnostics) &&
        connected_mechanics_sim_world_measure(&world, &state, &scratch, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        scratch.stage == CONNECTED_MECHANICS_WORLD_PASS_MEASURED &&
        state.measurements.simulation_time_s == 1.0 / 480.0 &&
        memcmp(&before, &published, sizeof(before)) == 0,
        "integration and measurement update only runtime-world state");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_world_publish(&world, &state, &scratch, &published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        scratch.stage == CONNECTED_MECHANICS_WORLD_PASS_PUBLISHED &&
        published.measurements.simulation_time_s == 1.0 / 480.0 &&
        published.nodes[1].position_y_m == state.particles[1].position_y_m,
        "publication is the sole compatibility-frame handoff");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_world_measure(&world, &state, &scratch, &diagnostics) &&
        diagnostics.code == CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER,
        "out-of-order solver passes fail closed with a typed diagnostic");
}

static void test_fixture_parity_and_rollback(CmsTestSuite *suite) {
    size_t case_index;
    for (case_index = 0u; case_index < connected_mechanics_sim_fixture_case_count(); ++case_index) {
        const ConnectedMechanicsFixtureCase *fixture_case =
            connected_mechanics_sim_fixture_case_at(case_index);
        ConnectedMechanicsFixtureParity parity;
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_fixture_run_parity(fixture_case, &parity));
        CMS_TEST_CHECK_MSG(suite,
            parity.legacy_accepted && parity.world_accepted &&
            parity.within_frozen_tolerance && parity.rollback_available &&
            parity.compared_tick_count == fixture_case->tick_count &&
            parity.mismatch_tick_index == 0u &&
            parity.world_diagnostics.code == CONNECTED_MECHANICS_WORLD_OK,
            "each K0 fixture cuts over only after full old-versus-new tick parity");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldState state_before;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsDynamicRuntime published_before;
        ConnectedMechanicsDynamicRuntime legacy;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly) &&
            connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state, &scratch,
                &published, &diagnostics));
        state_before = state;
        published_before = published;
        world.connections[0].kind = (ConnectedMechanicsWorldConnectionKind)99;
        CMS_TEST_CHECK_MSG(suite,
            !connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0,
                &published, &diagnostics) &&
            diagnostics.code == CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY &&
            strcmp(diagnostics.entity_id, "spring") == 0 &&
            memcmp(&state, &state_before, sizeof(state)) == 0 &&
            memcmp(&published, &published_before, sizeof(published)) == 0 &&
            connected_mechanics_sim_dynamic_runtime_reset(&assembly, &legacy) &&
            connected_mechanics_sim_dynamic_runtime_advance(&assembly, &legacy, 1.0 / 480.0),
            "failed world steps are atomic and the legacy oracle remains a callable rollback seam");
    }
}

static void test_project_authoring_only(CmsTestSuite *suite) {
    ConnectedMechanicsProjectDocument document;
    ConnectedMechanicsProjectDocument parsed;
    ConnectedMechanicsProjectResult result;
    char text[16384];
    size_t size = 0u;
    memset(&document, 0, sizeof(document));
    document.schema_major = CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR;
    document.schema_minor = CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
    (void)snprintf(document.project_id, sizeof(document.project_id), "%s", "k1-authoring-only");
    (void)snprintf(document.units, sizeof(document.units), "%s", "SI");
    (void)snprintf(document.theme, sizeof(document.theme), "%s", "default");
    document.world_scale = 1.0;
    document.camera_scale = 1.0;
    document.left_ratio = 0.2;
    document.right_ratio = 0.8;
    document.bottom_ratio = 0.75;
    document.import_policy = CONNECTED_MECHANICS_IMPORT_NONE;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_model_seed_four_beams(&document.mechanics_model) &&
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&document.dynamic_assembly));
    document.scene_count = (uint32_t)document.mechanics_model.node_count;
    document.experiment_count = (uint32_t)document.mechanics_model.experiment_count;
    result = connected_mechanics_sim_project_serialize(&document, text, sizeof(text), &size);
    CMS_TEST_REQUIRE(suite, result.code == CONNECTED_MECHANICS_PROJECT_OK);
    text[size] = '\0';
    CMS_TEST_CHECK_MSG(suite,
        strstr(text, "dynamic.fixture=vertical_spring_weight_v1") != NULL &&
        strstr(text, "compiled_world") == NULL && strstr(text, "solver_cache") == NULL &&
        strstr(text, "runtime_particle") == NULL && strstr(text, "runtime_connection") == NULL,
        "project text serializes authored dynamic inputs but no compiled world or solver cache");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_parse(text, size, &parsed).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_project_documents_equal(&document, &parsed),
        "authoring-only project payload preserves its existing round trip");
}

static void test_static_contact_dispatch(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    memset(&assembly, 0, sizeof(assembly));
    (void)snprintf(assembly.fixture_id, sizeof(assembly.fixture_id), "%s", "k5_static_contact_dispatch_v1");
    assembly.node_count = 2u;
    assembly.particle_contact_radius_m = 0.05;
    assembly.contact_iterations = 1u;
    (void)snprintf(assembly.nodes[0].id, sizeof(assembly.nodes[0].id), "%s", "box_proxy");
    assembly.nodes[0].authored_x_m = -0.6;
    assembly.nodes[0].authored_y_m = 0.02;
    assembly.nodes[0].mass_kg = 1.0;
    (void)snprintf(assembly.nodes[1].id, sizeof(assembly.nodes[1].id), "%s", "circle_proxy");
    assembly.nodes[1].authored_x_m = 0.6;
    assembly.nodes[1].authored_y_m = 0.12;
    assembly.nodes[1].mass_kg = 1.0;
    assembly.static_collider_count = 2u;
    (void)snprintf(assembly.static_colliders[0].id, sizeof(assembly.static_colliders[0].id), "%s", "test_box");
    assembly.static_colliders[0].kind = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;
    assembly.static_colliders[0].center_x_m = -0.6;
    assembly.static_colliders[0].center_y_m = -0.10;
    assembly.static_colliders[0].half_width_m = 0.2;
    assembly.static_colliders[0].half_height_m = 0.1;
    assembly.static_colliders[0].friction = 0.5;
    (void)snprintf(assembly.static_colliders[1].id, sizeof(assembly.static_colliders[1].id), "%s", "test_circle");
    assembly.static_colliders[1].kind = CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE;
    assembly.static_colliders[1].center_x_m = 0.6;
    assembly.static_colliders[1].center_y_m = 0.0;
    assembly.static_colliders[1].radius_m = 0.1;
    assembly.static_colliders[1].friction = 0.5;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_assembly_validate(&assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &left,
        &left_scratch, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
        &right_scratch, &right_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left, &left_scratch,
        1.0 / 480.0, &left_published, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right, &right_scratch,
        1.0 / 480.0, &right_published, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        left.contact_diagnostics.candidate_count == 4u && left.contact_diagnostics.contact_count == 2u &&
        left.measurements.contact_count == 2u,
        "K5 dispatches deterministic particle proxies to both shared box and circle contacts");
    CMS_TEST_CHECK_MSG(suite,
        left.particles[0].position_y_m >= 0.05 - 1e-10 &&
        left.particles[1].position_y_m >= 0.15 - 1e-10 &&
        left.measurements.maximum_penetration_m <= 0.05 + 1e-10,
        "shared rigid positional correction leaves particle proxies outside both static collider shapes");
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&left_published, &right_published, sizeof(left_published)) == 0,
        "the K5 static-contact pair order has exact replay evidence");
}

static void test_compliant_pin_axes(CmsTestSuite *suite) {
    const double starts[4][2]={{.2,0},{0,.2},{.2,-.3},{-.3,.2}};
    const double compliances[3]={0,.001,.1};
    for(unsigned axis=0;axis<4;++axis)for(unsigned material=0;material<3;++material)for(unsigned sweeps=0;sweeps<2;++sweeps)for(unsigned rate=0;rate<2;++rate){
        ConnectedMechanicsDynamicAssembly a={0};snprintf(a.fixture_id,sizeof(a.fixture_id),"compliant_pin_axes");
        a.node_count=1;a.constraint_count=1;a.constraint_iterations=sweeps?20:1;a.contact_iterations=1;
        snprintf(a.nodes[0].id,sizeof(a.nodes[0].id),"mass");a.nodes[0].mass_kg=2;a.nodes[0].authored_x_m=starts[axis][0];a.nodes[0].authored_y_m=starts[axis][1];
        snprintf(a.constraints[0].id,sizeof(a.constraints[0].id),"pin");a.constraints[0].kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
        a.constraints[0].compliance_m_per_n=compliances[material];
        ConnectedMechanicsCompiledWorld world;ConnectedMechanicsWorldState state;ConnectedMechanicsWorldScratch scratch;ConnectedMechanicsDynamicRuntime out;ConnectedMechanicsWorldDiagnostics diagnostics;
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_runtime_reset(&a,&world,&state,&scratch,&out,&diagnostics));
        double dt=1./(rate?480:120),alpha=compliances[material]/(dt*dt),x=starts[axis][0],y=starts[axis][1],vx=0,vy=0;
        for(unsigned step=0;step<10;++step){
            double next_x=(x+dt*vx)*alpha/(.5+alpha),next_y=(y+dt*vy)*alpha/(.5+alpha);
            vx=(next_x-x)/dt;vy=(next_y-y)/dt;x=next_x;y=next_y;
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_step(&world,&state,&scratch,dt,&out,&diagnostics));
            CMS_TEST_CHECK_MSG(suite,hypot(state.particles[0].position_x_m-x,state.particles[0].position_y_m-y)<1e-10&&
                hypot(state.particles[0].velocity_x_m_per_s-vx,state.particles[0].velocity_y_m_per_s-vy)<1e-8,
                "compliant pin matches independent Cartesian backward-Euler springs without cross-axis coupling");
        }
    }
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_world_contract");
    test_compliant_pin_axes(&suite);
    test_compile_identity_and_capacity(&suite);
    test_separated_passes_and_publication(&suite);
    test_fixture_parity_and_rollback(&suite);
    test_project_authoring_only(&suite);
    test_static_contact_dispatch(&suite);
    return cms_test_suite_finish(&suite);
}
