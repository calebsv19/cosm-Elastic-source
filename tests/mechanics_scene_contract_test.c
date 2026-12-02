#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_contact.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_matrix.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "test_support/test_harness.h"

#include <stdio.h>
#include <math.h>
#include <string.h>

static void test_proof_catalog(CmsTestSuite *suite) {
    size_t index;
    CMS_TEST_CHECK_MSG(suite, connected_mechanics_sim_mechanics_preset_count() >= 17u,
        "K7 catalogue includes foundational and larger bounded scenarios");
    for (index = 0u; index < connected_mechanics_sim_mechanics_preset_count(); ++index) {
        const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_at(index);
        const ConnectedMechanicsMechanicsProofSpec *spec = connected_mechanics_sim_mechanics_preset_proof_at(index);
        ConnectedMechanicsMechanicsProofResult first, second;
        CMS_TEST_REQUIRE(suite, preset != NULL && spec != NULL);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &first));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &second));
        CMS_TEST_CHECK_MSG(suite, first.accepted && first.finite && first.replay_digest == second.replay_digest,
            "each scenario has finite accepted exact replay proof");
    }
}

static void test_scene_contract(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly, rebuilt;
    ConnectedMechanicsScene2D scene;
    uint64_t first, second;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mechanics_preset_seed(
        connected_mechanics_sim_mechanics_preset_find("cloth_obstacle_push_v1"), &assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scene2d_from_assembly("scene_obstacle_push_v1", &assembly, &scene));
    CMS_TEST_CHECK_MSG(suite, scene.version == CONNECTED_MECHANICS_SCENE_2D_VERSION &&
        scene.particle_count == assembly.node_count && scene.constraint_count == assembly.constraint_count &&
        scene.collider_count == assembly.static_collider_count && scene.kinematic_actor_count == assembly.kinematic_body_count &&
        scene.field_count == 2u && scene.probe_count == 1u,
        "K8 typed scene contains particles constraints colliders actors fields and named probes");
    first = connected_mechanics_sim_scene2d_digest(&scene);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scene2d_compile(&scene, &rebuilt));
    CMS_TEST_CHECK_MSG(suite, strcmp(rebuilt.fixture_id, "scene_obstacle_push_v1") == 0 &&
        rebuilt.node_count == assembly.node_count && rebuilt.kinematic_body_count == assembly.kinematic_body_count &&
        rebuilt.static_collider_count == assembly.static_collider_count,
        "scene compile is a deterministic reset-ready assembly");
    second = connected_mechanics_sim_scene2d_digest(&scene);
    CMS_TEST_CHECK_MSG(suite, first != 0u && first == second, "scene digest is stable");
    scene.probes[0].source_index = 99u;
    CMS_TEST_CHECK_MSG(suite, !connected_mechanics_sim_scene2d_validate(&scene),
        "invalid observation target fails before compile");
    scene.probes[0].kind = CONNECTED_MECHANICS_SCENE_PROBE_CONSTRAINT;
    CMS_TEST_CHECK_MSG(suite, !connected_mechanics_sim_scene2d_validate(&scene),
        "invalid constraint observation target fails before compile");
    scene.probes[0].kind = CONNECTED_MECHANICS_SCENE_PROBE_CONTACT;
    CMS_TEST_CHECK_MSG(suite, !connected_mechanics_sim_scene2d_validate(&scene),
        "contact observation only permits the aggregate contact source");
}

static void test_k10_scenario_matrix(CmsTestSuite *suite) {
    ConnectedMechanicsScenarioMatrixResult result;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mechanics_run_scenario_matrix(&result));
    CMS_TEST_CHECK_MSG(suite, result.case_count == 8u &&
        result.accepted_count == result.case_count && result.invalid_scene_rejected && result.accepted,
        "K10 matrix has finite capacity-bounded replay cases and rejects an invalid scene");
}

static void test_k14_mixed_scene_contract(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly assembly, rebuilt, preserved;
    ConnectedMechanicsRigidWorld rigid, rebuilt_rigid, preserved_rigid;
    ConnectedMechanicsMixedScene2D scene;
    bool rigid_present = false;
    uint64_t first, second;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly) &&
        connected_mechanics_sim_rigid_seed_pulley_counterweight(&rigid) &&
        connected_mechanics_sim_mixed_scene2d_from_domains("k14_mixed_v1", "K14 Mixed", &assembly, &rigid, &scene));
    first = connected_mechanics_sim_mixed_scene2d_digest(&scene);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_compile(&scene, &rebuilt, &rebuilt_rigid, &rigid_present));
    second = connected_mechanics_sim_mixed_scene2d_digest(&scene);
    CMS_TEST_CHECK_MSG(suite, rigid_present && rebuilt.node_count == assembly.node_count &&
        rebuilt_rigid.body_count == rigid.body_count && first != 0u && first == second,
        "K14 compiles one deterministic mixed document into separate deformable and rigid domains");
    preserved = rebuilt; preserved_rigid = rebuilt_rigid;
    scene.rigid.joints[0].body_b_index = 99u;
    CMS_TEST_CHECK_MSG(suite, !connected_mechanics_sim_mixed_scene2d_compile(&scene, &rebuilt, &rebuilt_rigid, &rigid_present) &&
        memcmp(&rebuilt, &preserved, sizeof(rebuilt)) == 0 &&
        memcmp(&rebuilt_rigid, &preserved_rigid, sizeof(rebuilt_rigid)) == 0,
        "K14 invalid cross-domain candidate rejects without partial runtime-domain output mutation");
}

static void test_k16_cloth_grid_preset_contract(CmsTestSuite *suite) {
    ConnectedMechanicsClothGridPreset preset;
    ConnectedMechanicsMixedScene2D scene, preserved;
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsRigidWorld rigid;
    ConnectedMechanicsMixedSceneReadback readback;
    bool rigid_present = true;
    memset(&preset, 0, sizeof(preset));
    (void)snprintf(preset.scene_id, sizeof(preset.scene_id), "%s", "ai_cloth_grid_3x3_v1");
    (void)snprintf(preset.label, sizeof(preset.label), "%s", "AI cloth grid 3x3");
    preset.rows = 3u;
    preset.columns = 3u;
    preset.spacing_m = 0.20;
    preset.top_y_m = 1.20;
    preset.point_mass_kg = 0.075;
    preset.anchor_count = 2u;
    preset.anchors[0] = (ConnectedMechanicsClothGridAnchor){0u, 0u, -0.20, 1.20};
    preset.anchors[1] = (ConnectedMechanicsClothGridAnchor){0u, 2u, 0.20, 1.20};
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_grid_compile_preset(&preset, &scene));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_compile(
        &scene, &assembly, &rigid, &rigid_present));
    CMS_TEST_CHECK_MSG(suite,
        strcmp(scene.derived_from_preset_id, "ai_cloth_grid_3x3_v1") == 0 &&
        assembly.node_count == 9u && assembly.constraint_count == 14u && !rigid_present &&
        strcmp(assembly.nodes[0].id, "grid_r00_c00") == 0 &&
        strcmp(assembly.nodes[8].id, "grid_r02_c02") == 0 &&
        assembly.constraints[12].node_a_index == 0u &&
        assembly.constraints[13].node_a_index == 2u,
        "K16 cloth grid compiler produces stable topology IDs and explicit coordinate anchors");
    connected_mechanics_sim_mixed_scene2d_readback(&scene, true, false, &readback);
    CMS_TEST_CHECK_MSG(suite,
        readback.source_present && readback.source_valid && readback.candidate &&
        !readback.compiled_current && readback.source_digest ==
            connected_mechanics_sim_mixed_scene2d_digest(&scene) &&
        readback.point_count == 9u && readback.generated_connection_count == 12u &&
        readback.stretch_count == 12u && readback.attachment_count == 2u &&
        readback.area_count == 0u && readback.point_capacity == 16u &&
        readback.constraint_capacity == 32u,
        "K16-S3 source readback reports candidate topology, capacity, provenance digest, and attachments");
    connected_mechanics_sim_mixed_scene2d_readback(NULL, false, false, &readback);
    CMS_TEST_CHECK_MSG(suite,
        !readback.source_present && !readback.source_valid && readback.source_digest == 0u &&
        readback.point_capacity == 16u && readback.constraint_capacity == 32u,
        "K16-S3 absent source readback stays explicit without a synthetic digest");
    preserved = scene;
    preset.rows = 10u;
    preset.columns = 10u;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_cloth_grid_compile_preset(&preset, &scene) &&
        memcmp(&scene, &preserved, sizeof(scene)) == 0,
        "K16 cloth grid compiler rejects capacity-exceeding AI intent without source mutation");
}

static void test_k16_composable_cloth_request_contract(CmsTestSuite *suite) {
    static const char valid_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_cloth_grid_3x3_v1\n"
        "label,AI cloth grid 3x3\n"
        "grid,3,3,0.20,1.20,0.075\n"
        "anchor,0,0,-0.20,1.20\n"
        "anchor,0,2,0.20,1.20\n";
    static const char duplicate_anchor_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_cloth_grid_duplicate_v1\n"
        "label,duplicate anchor\n"
        "grid,3,3,0.20,1.20,0.075\n"
        "anchor,0,0,-0.20,1.20\n"
        "anchor,0,0,-0.20,1.20\n";
    static const char capacity_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_cloth_grid_10x10_v1\n"
        "label,AI cloth grid 10x10\n"
        "grid,10,10,0.20,1.20,0.075\n"
        "anchor,0,0,-0.90,1.20\n";
    ConnectedMechanicsMixedScene2D scene, preserved;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsRigidWorld rigid;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState left, right;
    ConnectedMechanicsWorldScratch left_scratch, right_scratch;
    ConnectedMechanicsDynamicRuntime left_published, right_published;
    ConnectedMechanicsWorldDiagnostics diagnostics;
    bool rigid_present;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_grid_apply_composable_request(
        valid_request, &scene, &result));
    CMS_TEST_CHECK_MSG(suite,
        result.code == CONNECTED_MECHANICS_COMPOSABLE_PRESET_OK &&
        result.anchor_count == 2u && result.candidate_digest ==
            connected_mechanics_sim_mixed_scene2d_digest(&scene),
        "K16 composable request has one complete deterministic candidate digest");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_compile(
        &scene, &assembly, &rigid, &rigid_present));
    CMS_TEST_REQUIRE(suite, !rigid_present && connected_mechanics_sim_world_runtime_reset(
        &assembly, &world, &left, &left_scratch, &left_published, &diagnostics) &&
        connected_mechanics_sim_world_runtime_reset(&assembly, &world, &right,
            &right_scratch, &right_published, &diagnostics));
    for (step = 0u; step < 120u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &left,
            &left_scratch, 1.0 / 480.0, &left_published, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_world_step(&world, &right,
            &right_scratch, 1.0 / 480.0, &right_published, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&left_published, &right_published, sizeof(left_published)) == 0 &&
        left.constraint_diagnostics.families[
            CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT].constraint_count == 2u,
        "K16 generated candidate has finite exact runtime replay and explicit pinned attachments");
    preserved = scene;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_cloth_grid_apply_composable_request(
            duplicate_anchor_request, &scene, &result) &&
        result.code == CONNECTED_MECHANICS_COMPOSABLE_PRESET_VALIDATION_FAILED &&
        memcmp(&scene, &preserved, sizeof(scene)) == 0,
        "K16 rejects duplicate anchor semantics without candidate output mutation");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_cloth_grid_apply_composable_request(
            capacity_request, &scene, &result) &&
        result.code == CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED &&
        memcmp(&scene, &preserved, sizeof(scene)) == 0,
        "K16 reports capacity rejection without candidate output mutation");
}

static void test_k17_scalable_cloth_source_contract(CmsTestSuite *suite) {
    static const char tier_a_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_32x32_v1\n"
        "label,AI cloth sheet 32x32\n"
        "tier,A\n"
        "quality,structural\n"
        "grid,32,32,0.05,1.20,0.01\n"
        "anchor,0,0,-0.775,1.20\n"
        "anchor,0,31,0.775,1.20\n";
    static const char tier_b_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_64x64_v1\n"
        "label,AI cloth sheet 64x64\n"
        "tier,B\n"
        "quality,standard\n"
        "grid,64,64,0.03,1.20,0.01\n"
        "anchor,0,0,-0.945,1.20\n"
        "anchor,0,63,0.945,1.20\n";
    static const char invalid_tier_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_bad_v1\n"
        "label,bad tier\n"
        "tier,A\n"
        "quality,structural\n"
        "grid,64,64,0.03,1.20,0.01\n"
        "anchor,0,0,-0.945,1.20\n";
    ConnectedMechanicsScalableClothSource source, preserved;
    ConnectedMechanicsScalableClothTopology topology;
    ConnectedMechanicsComposablePresetResult result;
    uint64_t digest;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_parse_composable_request(
        tier_a_request, &source, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_source_topology(&source, &topology));
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_scalable_cloth_preset_count() == 4u &&
        source.tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A &&
        source.version == CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION &&
        connected_mechanics_sim_scalable_cloth_solve_profile_validate(&source.solve_profile) &&
        strcmp(source.solve_profile.profile_id,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) == 0 &&
        source.solve_profile.substeps_per_core_tick == 4u &&
        source.solve_profile.projection_iterations_per_substep == 10u &&
        topology.point_count == 1024u && topology.stretch_count == 1984u &&
        topology.shear_count == 0u && topology.bend_count == 0u &&
        topology.attachment_count == 2u && topology.constraint_count == 1986u &&
        result.candidate_digest == topology.source_digest && topology.source_digest != 0u,
        "K17-S1 Tier A validates a compact 32x32 source without creating a fixed-capacity world");
    digest = topology.source_digest;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_source_topology(&source, &topology));
    CMS_TEST_CHECK_MSG(suite, topology.source_digest == digest,
        "K17-S1 source digest is deterministic across repeat readback");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_parse_composable_request(
        tier_b_request, &source, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_source_topology(&source, &topology));
    CMS_TEST_CHECK_MSG(suite,
        source.tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B &&
        topology.point_count == 4096u && topology.stretch_count == 8064u &&
        topology.shear_count == 7938u && topology.bend_count == 7936u &&
        topology.area_count == 0u && topology.constraint_count == 23940u,
        "K17-S1 Tier B standard topology records requested constraint families without claiming solver execution");
    preserved = source;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_scalable_cloth_parse_composable_request(
            invalid_tier_request, &source, &result) &&
        result.code == CONNECTED_MECHANICS_COMPOSABLE_PRESET_CAPACITY_EXCEEDED &&
        memcmp(&source, &preserved, sizeof(source)) == 0,
        "K17-S1 invalid tier admission rejects atomically without source output mutation");
}

static void test_k17_tier_a_scalable_world_contract(CmsTestSuite *suite) {
    static const char request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_32x32_runtime_v1\n"
        "label,AI cloth sheet runtime 32x32\n"
        "tier,A\n"
        "quality,standard\n"
        "grid,32,32,0.05,1.20,0.01\n"
        "anchor,0,0,-0.775,1.20\n"
        "anchor,0,31,0.775,1.20\n";
    ConnectedMechanicsScalableClothSource source, invalid_source;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsScalableClothWorld left, right;
    ConnectedMechanicsScalableClothPoint *points;
    ConnectedMechanicsScalableClothDistanceConstraint *constraints;
    uint64_t first, second;
    size_t step;
    connected_mechanics_sim_scalable_cloth_world_init(&left);
    connected_mechanics_sim_scalable_cloth_world_init(&right);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_parse_composable_request(
        request, &source, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &left) &&
        connected_mechanics_sim_scalable_cloth_world_compile(&source, &right));
    points = left.points; constraints = left.constraints;
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_scalable_cloth_world_validate(&left) &&
        left.point_count == 1024u && left.constraint_count == 5826u &&
        left.topology.stretch_count == 1984u && left.topology.shear_count == 1922u &&
        left.topology.bend_count == 1920u && left.topology.attachment_count == 2u &&
        left.points != NULL && left.constraints != NULL,
        "K17-S7 compiles Tier-A standard source into contiguous structural, shear, and bend link buffers");
    for (step = 0u; step < 480u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_step(&left, 1.0 / 480.0) &&
            connected_mechanics_sim_scalable_cloth_world_step(&right, 1.0 / 480.0));
    }
    first = connected_mechanics_sim_scalable_cloth_world_state_digest(&left);
    second = connected_mechanics_sim_scalable_cloth_world_state_digest(&right);
    CMS_TEST_CHECK_MSG(suite,
        left.points == points && left.constraints == constraints && first != 0u && first == second &&
        left.step_count == 480u && left.maximum_constraint_residual_m < 0.08 &&
        memcmp(&left.quality_diagnostics, &right.quality_diagnostics,
            sizeof(left.quality_diagnostics)) == 0 &&
        left.quality_diagnostics.version ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_DIAGNOSTICS_VERSION &&
        left.quality_diagnostics.source_digest == result.candidate_digest &&
        left.quality_diagnostics.step_count == 480u &&
        left.quality_diagnostics.requested_projection_iterations == 10u &&
        left.quality_diagnostics.executed_projection_iterations == 10u &&
        left.quality_diagnostics.constraint_evaluation_count == 58260u &&
        left.quality_diagnostics.overall.maximum_m == left.maximum_constraint_residual_m &&
        left.quality_diagnostics.structural.maximum_m >= 0.0 &&
        left.quality_diagnostics.shear.maximum_m >= 0.0 &&
        left.quality_diagnostics.bend.maximum_m >= 0.0 &&
        left.quality_diagnostics.maximum_anchor_position_error_m == 0.0 &&
        left.quality_diagnostics.maximum_anchor_previous_position_error_m == 0.0 &&
        left.quality_diagnostics.finite &&
        left.points[0].x_m == source.anchors[0].target_x_m &&
        left.points[31].y_m == source.anchors[1].target_y_m,
        "K17 integration replays exact XPBD state, family quality, work, and anchor diagnostics");
    left.quality_diagnostics.overall.maximum_m += 1.0;
    left.quality_diagnostics.total_signed_area_ratio += 1.0;
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_scalable_cloth_world_state_digest(&left) == first,
        "K17-S8.2 diagnostic observations are excluded from physical state identity");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_reset(&left));
    CMS_TEST_CHECK_MSG(suite,
        left.points == points && left.constraints == constraints && left.step_count == 0u &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&left) != first,
        "K17-S2 reset reuses compiled buffers and restores a fresh deterministic state");
    invalid_source = source;
    invalid_source.solve_profile.projection_iterations_per_substep = 11u;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_scalable_cloth_world_compile(&invalid_source, &left) &&
        left.points == points && left.constraints == constraints &&
        connected_mechanics_sim_scalable_cloth_world_validate(&left),
        "K17-S8.2 rejects an unbenchmarked solve profile without replacing a live world");
    connected_mechanics_sim_scalable_cloth_world_destroy(&right);
    connected_mechanics_sim_scalable_cloth_world_destroy(&left);
}

static void benchmark_k17_s8_2_candidates(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource baseline_source, selected_source;
    ConnectedMechanicsScalableClothWorld baseline_left, baseline_right;
    ConnectedMechanicsScalableClothWorld selected_left, selected_right;
    ConnectedMechanicsScalableClothQualityDiagnostics baseline_one_second;
    ConnectedMechanicsScalableClothQualityDiagnostics selected_one_second;
    uint64_t baseline_one_second_digest = 0u;
    size_t step;
    connected_mechanics_sim_scalable_cloth_world_init(&baseline_left);
    connected_mechanics_sim_scalable_cloth_world_init(&baseline_right);
    connected_mechanics_sim_scalable_cloth_world_init(&selected_left);
    connected_mechanics_sim_scalable_cloth_world_init(&selected_right);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_scalable_cloth_preset_at(0u, &selected_source));
    baseline_source = selected_source;
    connected_mechanics_sim_scalable_cloth_solve_profile_baseline(&baseline_source.solve_profile);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_scalable_cloth_world_compile(&baseline_source, &baseline_left) &&
        connected_mechanics_sim_scalable_cloth_world_compile(&baseline_source, &baseline_right) &&
        connected_mechanics_sim_scalable_cloth_world_compile(&selected_source, &selected_left) &&
        connected_mechanics_sim_scalable_cloth_world_compile(&selected_source, &selected_right));
    for (step = 1u; step <= 1920u; ++step) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_scalable_cloth_world_step(&baseline_left, 1.0 / 480.0) &&
            connected_mechanics_sim_scalable_cloth_world_step(&baseline_right, 1.0 / 480.0) &&
            connected_mechanics_sim_scalable_cloth_world_step(&selected_left, 1.0 / 480.0) &&
            connected_mechanics_sim_scalable_cloth_world_step(&selected_right, 1.0 / 480.0));
        if (step == 480u) {
            baseline_one_second = baseline_left.quality_diagnostics;
            selected_one_second = selected_left.quality_diagnostics;
            baseline_one_second_digest =
                connected_mechanics_sim_scalable_cloth_world_state_digest(&baseline_left);
        }
    }
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&baseline_left.quality_diagnostics, &baseline_right.quality_diagnostics,
            sizeof(baseline_left.quality_diagnostics)) == 0 &&
        memcmp(&selected_left.quality_diagnostics, &selected_right.quality_diagnostics,
            sizeof(selected_left.quality_diagnostics)) == 0 &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&baseline_left) ==
            connected_mechanics_sim_scalable_cloth_world_state_digest(&baseline_right) &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&selected_left) ==
            connected_mechanics_sim_scalable_cloth_world_state_digest(&selected_right),
        "K17-S8.2 baseline and selected profiles replay exactly through a four-second horizon");
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_scalable_cloth_source_digest(&baseline_source) != 0u &&
        baseline_one_second_digest != 0u && baseline_one_second.finite &&
        selected_one_second.finite &&
        baseline_one_second.maximum_anchor_position_error_m == 0.0 &&
        selected_one_second.maximum_anchor_position_error_m == 0.0,
        "K17 integration keeps both source-backed solver profiles finite, anchored, and observable");
    (void)printf("CMS_K17_S8_1_BASELINE source=%016llx state=%016llx max=%.17g rms=%.17g\n",
        (unsigned long long)connected_mechanics_sim_scalable_cloth_source_digest(&baseline_source),
        (unsigned long long)baseline_one_second_digest,
        baseline_one_second.overall.maximum_m, baseline_one_second.overall.rms_m);
    CMS_TEST_CHECK_MSG(suite,
        selected_one_second.constraint_evaluation_count ==
            baseline_one_second.constraint_evaluation_count &&
        selected_left.quality_diagnostics.constraint_evaluation_count ==
            baseline_left.quality_diagnostics.constraint_evaluation_count &&
        selected_left.quality_diagnostics.step_count == 1920u &&
        baseline_left.quality_diagnostics.step_count == 1920u &&
        selected_left.quality_diagnostics.physical_time_seconds ==
            baseline_left.quality_diagnostics.physical_time_seconds &&
        selected_left.quality_diagnostics.maximum_anchor_position_error_m == 0.0,
        "K17 integration compares baseline and XPBD profiles at equal deterministic work and physical horizons");
    (void)printf("CMS_K17_S8_2_BENCH 1.0 baseline=%s selected=%s horizon_s=4 work=%llu baseline_max=%.17g selected_max=%.17g baseline_rms=%.17g selected_rms=%.17g baseline_area_error=%.17g selected_area_error=%.17g replay=exact status=ok\n",
        baseline_source.solve_profile.profile_id, selected_source.solve_profile.profile_id,
        (unsigned long long)selected_left.quality_diagnostics.constraint_evaluation_count,
        baseline_left.quality_diagnostics.overall.maximum_m,
        selected_left.quality_diagnostics.overall.maximum_m,
        baseline_left.quality_diagnostics.overall.rms_m,
        selected_left.quality_diagnostics.overall.rms_m,
        baseline_left.quality_diagnostics.maximum_absolute_relative_area_error,
        selected_left.quality_diagnostics.maximum_absolute_relative_area_error);
    connected_mechanics_sim_scalable_cloth_world_destroy(&selected_right);
    connected_mechanics_sim_scalable_cloth_world_destroy(&selected_left);
    connected_mechanics_sim_scalable_cloth_world_destroy(&baseline_right);
    connected_mechanics_sim_scalable_cloth_world_destroy(&baseline_left);
}

static void test_k17_tier_a_spatial_contact_contract(CmsTestSuite *suite) {
    static const char request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_contact_4x4_v1\n"
        "label,AI cloth contact 4x4\n"
        "tier,A\n"
        "quality,structural\n"
        "grid,4,4,0.10,1.20,0.01\n"
        "anchor,0,0,-0.15,1.20\n"
        "anchor,0,3,0.15,1.20\n";
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsScalableClothWorld left, right;
    double separation;
    uint64_t first, second;
    connected_mechanics_sim_scalable_cloth_world_init(&left);
    connected_mechanics_sim_scalable_cloth_world_init(&right);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_parse_composable_request(
        request, &source, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &left) &&
        connected_mechanics_sim_scalable_cloth_world_compile(&source, &right));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_scalable_cloth_world_set_contact_quality(&left,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD) &&
        connected_mechanics_sim_scalable_cloth_world_set_contact_quality(&right,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD));
    left.points[5].x_m = left.points[10].x_m; left.points[5].y_m = left.points[10].y_m;
    left.points[5].previous_x_m = left.points[10].previous_x_m; left.points[5].previous_y_m = left.points[10].previous_y_m;
    left.points[6] = left.points[5];
    right.points[5] = left.points[5]; right.points[6] = left.points[6]; right.points[10] = left.points[10];
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_contact_resolve(&left) &&
        connected_mechanics_sim_scalable_cloth_contact_resolve(&right));
    first = connected_mechanics_sim_scalable_cloth_world_state_digest(&left);
    second = connected_mechanics_sim_scalable_cloth_world_state_digest(&right);
    separation = hypot(left.points[10].x_m - left.points[5].x_m,
        left.points[10].y_m - left.points[5].y_m);
    CMS_TEST_CHECK_MSG(suite,
        left.contact_diagnostics.cell_count > 0u && left.contact_diagnostics.candidate_count > 0u &&
        left.contact_diagnostics.excluded_pair_count > 0u,
        "K17-S3 canonical spatial cells enumerate candidates and exclude structural neighbors");
    CMS_TEST_CHECK_MSG(suite,
        left.contact_diagnostics.contact_count > 0u && left.contact_diagnostics.maximum_penetration_m > 0.0 && separation > 0.0,
        "K17-S3 resolves an unconnected overlap through the spatial contact pass");
    CMS_TEST_CHECK_MSG(suite, first != 0u && first == second,
        "K17-S3 spatial contact replay remains deterministic");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_scalable_cloth_world_set_contact_quality(&left,
            (ConnectedMechanicsScalableClothContactQuality)99) &&
        left.contact_quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD,
        "K17-S3 rejects an undefined contact quality without changing a live world policy");
    connected_mechanics_sim_scalable_cloth_world_destroy(&right);
    connected_mechanics_sim_scalable_cloth_world_destroy(&left);
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_scene_contract");
    test_proof_catalog(&suite);
    test_scene_contract(&suite);
    test_k10_scenario_matrix(&suite);
    test_k14_mixed_scene_contract(&suite);
    test_k16_cloth_grid_preset_contract(&suite);
    test_k16_composable_cloth_request_contract(&suite);
    test_k17_scalable_cloth_source_contract(&suite);
    benchmark_k17_s8_2_candidates(&suite);
    test_k17_tier_a_scalable_world_contract(&suite);
    test_k17_tier_a_spatial_contact_contract(&suite);
    return cms_test_suite_finish(&suite);
}
