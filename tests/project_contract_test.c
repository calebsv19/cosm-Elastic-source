#include "connected_mechanics_sim/input/input.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "test_support/test_harness.h"

#include "core_io.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

typedef struct ProjectTestPaths {
    char base[PATH_MAX];
    char runtime[PATH_MAX];
    char input[PATH_MAX];
    char output[PATH_MAX];
    char projects[PATH_MAX];
    char resources[PATH_MAX];
    char project_a[PATH_MAX];
    char project_b[PATH_MAX];
    char invalid_file[PATH_MAX];
} ProjectTestPaths;

static bool make_path(char *output, size_t capacity, const char *a, const char *b) {
    int written = snprintf(output, capacity, "%s/%s", a, b);
    return written >= 0 && (size_t)written < capacity;
}

static bool prepare_paths(ProjectTestPaths *paths) {
    char template_path[4096];
    const char *temporary_root = getenv("TMPDIR");
    if (temporary_root == NULL || temporary_root[0] == '\0') temporary_root = "/tmp";
    (void)snprintf(template_path, sizeof(template_path), "%s/cms-project-test.XXXXXX", temporary_root);
    const char *base = mkdtemp(template_path);
    if (paths == NULL || base == NULL ||
        snprintf(paths->base, sizeof(paths->base), "%s", base) < 0 ||
        !make_path(paths->runtime, sizeof(paths->runtime), base, "runtime") ||
        !make_path(paths->input, sizeof(paths->input), base, "input") ||
        !make_path(paths->output, sizeof(paths->output), base, "output") ||
        !make_path(paths->projects, sizeof(paths->projects), base, "projects") ||
        !make_path(paths->resources, sizeof(paths->resources), base, "resources") ||
        !make_path(paths->project_a, sizeof(paths->project_a), paths->projects, "a.cmsproj") ||
        !make_path(paths->project_b, sizeof(paths->project_b), paths->projects, "b.cmsproj") ||
        !make_path(paths->invalid_file, sizeof(paths->invalid_file), base, "not-a-directory")) {
        return false;
    }
    return mkdir(paths->runtime, 0700) == 0 &&
           mkdir(paths->input, 0700) == 0 &&
           mkdir(paths->output, 0700) == 0 &&
           mkdir(paths->projects, 0700) == 0 &&
           mkdir(paths->resources, 0700) == 0 &&
           core_io_write_all(paths->invalid_file, "x", 1u).code == CORE_OK;
}

static bool configure_roots(
    ConnectedMechanicsRootState *roots,
    const ProjectTestPaths *paths) {
    return connected_mechanics_sim_roots_initialize(roots, paths->resources) &&
           connected_mechanics_sim_root_set(
               roots, CONNECTED_MECHANICS_ROOT_RUNTIME, paths->runtime) &&
           connected_mechanics_sim_root_set(
               roots, CONNECTED_MECHANICS_ROOT_INPUT, paths->input) &&
           connected_mechanics_sim_root_set(
               roots, CONNECTED_MECHANICS_ROOT_OUTPUT, paths->output) &&
           connected_mechanics_sim_root_set(
               roots, CONNECTED_MECHANICS_ROOT_PROJECT, paths->projects);
}

static bool install_fixture(
    const char *fixture_name,
    const char *destination) {
    char cwd[PATH_MAX];
    char fixture_directory[PATH_MAX];
    char fixture_path[PATH_MAX];
    CoreBuffer fixture;
    CoreResult read_result;
    CoreResult write_result;
    memset(&fixture, 0, sizeof(fixture));
    if (getcwd(cwd, sizeof(cwd)) == NULL ||
        !make_path(
            fixture_directory,
            sizeof(fixture_directory),
            cwd,
            "tests/fixtures") ||
        !make_path(
            fixture_path,
            sizeof(fixture_path),
            fixture_directory,
            fixture_name)) {
        return false;
    }
    read_result = core_io_read_all(fixture_path, &fixture);
    if (read_result.code != CORE_OK) {
        return false;
    }
    write_result =
        core_io_write_all_atomic(destination, fixture.data, fixture.size);
    core_io_buffer_free(&fixture);
    return write_result.code == CORE_OK;
}

static void cleanup_paths(const ProjectTestPaths *paths) {
    (void)unlink(paths->project_a);
    (void)unlink(paths->project_b);
    (void)unlink(paths->invalid_file);
    (void)chmod(paths->output, 0700);
    (void)rmdir(paths->runtime);
    (void)rmdir(paths->input);
    (void)rmdir(paths->output);
    (void)rmdir(paths->projects);
    (void)rmdir(paths->resources);
    (void)rmdir(paths->base);
}

static void test_root_contract(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectResult result;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    result = connected_mechanics_sim_roots_validate(&roots, true);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_PROJECT_OK && roots.validated,
        "four existing writable roots validate");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &roots, CONNECTED_MECHANICS_ROOT_INPUT, ""));
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_roots_validate(&roots, false).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_EMPTY,
        "empty roots fail closed");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &roots, CONNECTED_MECHANICS_ROOT_INPUT, "relative/path"));
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_roots_validate(&roots, false).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_NOT_ABSOLUTE,
        "relative roots fail closed");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &roots, CONNECTED_MECHANICS_ROOT_INPUT, paths.invalid_file));
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_roots_validate(&roots, true).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_NOT_DIRECTORY,
        "non-directory roots fail strict validation");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &roots, CONNECTED_MECHANICS_ROOT_INPUT, paths.resources));
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_roots_validate(&roots, false).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES,
        "mutable roots cannot target immutable resources");
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(suite, chmod(paths.output, 0500) == 0);
    result = connected_mechanics_sim_roots_validate(&roots, true);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_PROJECT_ROOT_NOT_WRITABLE,
        "unwritable roots fail strict validation");
    CMS_TEST_REQUIRE(suite, chmod(paths.output, 0700) == 0);
    cleanup_paths(&paths);
}

static void test_schema_and_shared_config(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession session;
    ConnectedMechanicsProjectDocument parsed;
    ConnectedMechanicsProjectResult result;
    CoreConfigValue value;
    char text[4096];
    size_t text_size = 0u;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_session_initialize(&session, &roots));
    CMS_TEST_REQUIRE(
        suite,
        install_fixture("project_empty_v1.cmsproj", paths.project_a));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_open(
            &session, paths.project_a).code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        strcmp(session.document.project_id, "empty-fixture") == 0 &&
            session.document.scene_count == 0u &&
            session.document.experiment_count == 0u,
        "checked version-1 empty fixture opens through the session API");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_new(&session, "empty-fixture").code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        session.document.scene_count == 0u &&
            session.document.experiment_count == 0u,
        "foundation project collections are explicitly empty");
    CMS_TEST_CHECK_MSG(
        suite,
        session.document.left_ratio == 0.18 &&
            session.document.right_ratio == 0.78 &&
            session.document.bottom_ratio == 0.96,
        "new projects preserve the compact drawing-workspace layout");
    CMS_TEST_CHECK_MSG(
        suite,
        core_config_get(&session.display_config, "world.scale", &value) &&
            value.type == CORE_CONFIG_TYPE_DOUBLE &&
            value.data.as_double == 1.0,
        "core_config carries backend-independent project preferences");
    session.document.import_policy = CONNECTED_MECHANICS_IMPORT_COPY;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_model_seed_four_beams(
            &session.document.mechanics_model));
    session.document.scene_count =
        (uint32_t)session.document.mechanics_model.node_count;
    session.document.experiment_count =
        (uint32_t)session.document.mechanics_model.experiment_count;
    result = connected_mechanics_sim_project_serialize(
        &session.document, text, sizeof(text), &text_size);
    CMS_TEST_REQUIRE(
        suite,
        result.code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_parse(text, text_size, &parsed).code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_project_documents_equal(
            &session.document, &parsed),
        "schema v1.1 serialization round-trips mechanics records exactly");
    CMS_TEST_REQUIRE(
        suite,
        install_fixture("project_forward_v2.cmsproj", paths.project_b));
    result = connected_mechanics_sim_project_open(&session, paths.project_b);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_PROJECT_FORWARD_VERSION &&
            strcmp(session.document.project_id, "empty-fixture") == 0,
        "forward project versions fail explicitly");
    connected_mechanics_sim_project_session_shutdown(&session);
    cleanup_paths(&paths);
}

static void test_atomic_save_reopen(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession writer;
    ConnectedMechanicsProjectSession reader;
    CoreBuffer first;
    CoreBuffer second;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_session_initialize(&writer, &roots));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_new(&writer, "roundtrip").code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    writer.document.world_scale = 0.0254;
    writer.document.import_policy = CONNECTED_MECHANICS_IMPORT_REFERENCE;
    writer.document.camera_target_x = 4.5;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_model_seed_four_beams(
            &writer.document.mechanics_model));
    writer.document.scene_count =
        (uint32_t)writer.document.mechanics_model.node_count;
    writer.document.experiment_count =
        (uint32_t)writer.document.mechanics_model.experiment_count;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_strand_seed_hanging_pair_kinematic_push(&writer.document.dynamic_assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(
        &writer.document.rigid_world));
    writer.document.rigid_present = true;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_save_as(
            &writer, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        writer.diagnostics.atomic_write_count == 1u &&
            writer.diagnostics.save_as_count == 1u &&
            !writer.dirty && core_io_path_exists(paths.project_a),
        "save-as uses the atomic shared write and commits path state");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_open(
            &reader, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_project_documents_equal(
            &writer.document, &reader.document),
        "saved mechanics, K6 policy, and rigid world reopen with exact semantic parity");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_project_save_as(
            &reader, paths.project_b).code == CONNECTED_MECHANICS_PROJECT_OK);
    memset(&first, 0, sizeof(first));
    memset(&second, 0, sizeof(second));
    CMS_TEST_REQUIRE(
        suite,
        core_io_read_all(paths.project_a, &first).code == CORE_OK &&
            core_io_read_all(paths.project_b, &second).code == CORE_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        first.size == second.size &&
            memcmp(first.data, second.data, first.size) == 0,
        "reopen and save-as produce byte-stable project files");
    core_io_buffer_free(&first);
    core_io_buffer_free(&second);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_project_save_as(
            &reader, paths.resources).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES,
        "save-as cannot write into resource roots");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_project_save_as(
            &reader, paths.output).code ==
            CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES,
        "save-as is bounded to project_root");
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_project_session_shutdown(&writer);
    cleanup_paths(&paths);
}

static void test_k14_mixed_scene_persistence(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession writer, reader;
    ConnectedMechanicsDynamicAssembly compiled_dynamic;
    ConnectedMechanicsRigidWorld compiled_rigid;
    ConnectedMechanicsProjectDocument unchanged;
    ConnectedMechanicsProjectResult result;
    char text[65536];
    char *bad_probe;
    size_t text_size = 0u;
    bool rigid_present = false;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_session_initialize(&writer, &roots));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_new(&writer, "k14-roundtrip").code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(
        &writer.document.rigid_world));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_from_preset(
        "k14_scene", "K14 persisted scene", &writer.document.dynamic_assembly,
        &writer.document.rigid_world, &writer.document.mixed_scene));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_compile(
        &writer.document.mixed_scene, &compiled_dynamic, &compiled_rigid,
        &rigid_present));
    writer.document.dynamic_assembly = compiled_dynamic;
    writer.document.rigid_world = compiled_rigid;
    writer.document.rigid_present = rigid_present;
    writer.document.mixed_scene_present = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_as(&writer,
        paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reader,
        paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_project_documents_equal(&writer.document,
            &reader.document) &&
        connected_mechanics_sim_mixed_scene2d_digest(&reader.document.mixed_scene) != 0u &&
        strcmp(reader.document.mixed_scene.derived_from_preset_id, "k14_scene") == 0,
        "K16-S1 preset provenance persists with compiled mixed source and valid digest");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    unchanged = reader.document;
    bad_probe = strstr(text, "mixed.probe=primary_particle,1,0");
    CMS_TEST_REQUIRE(suite, bad_probe != NULL);
    bad_probe[strlen("mixed.probe=primary_particle,1,")] = '9';
    result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        result.code != CONNECTED_MECHANICS_PROJECT_OK &&
        memcmp(&reader.document, &unchanged, sizeof(unchanged)) == 0,
        "invalid K14 probe reference is rejected atomically without replacing a live document");
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_project_session_shutdown(&writer);
    cleanup_paths(&paths);
}

static void test_launch_restores_dynamic_authored_assembly(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession writer;
    ConnectedMechanicsAppContext context;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_session_initialize(&writer, &roots));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_new(&writer, "m2-restore").code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    writer.document.dynamic_assembly.nodes[1].authored_x_m = 0.37;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_save_as(&writer, paths.project_a).code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    connected_mechanics_sim_app_context_init(&context);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_session_initialize(
            &context.project_session, &roots));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
            &context.dynamic_assembly));
    context.dynamic_assembly.nodes[1].authored_x_m = -0.5;
    (void)snprintf(context.project_launch.open_path,
                   sizeof(context.project_launch.open_path), "%s", paths.project_a);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_project_execute_launch(&context).code ==
            CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_published &&
            context.dynamic_assembly.nodes[1].authored_x_m == 0.37 &&
            context.dynamic_runtime.nodes[1].position_x_m == 0.37,
        "opening a 1.2 project restores authored M2 data into the live runtime");
    connected_mechanics_sim_project_session_shutdown(&context.project_session);
    connected_mechanics_sim_project_session_shutdown(&writer);
    cleanup_paths(&paths);
}

static void test_draft_apply_save_reopen_acceptance(CmsTestSuite *suite) {
    static const char request[] = "CMS_AUTHORING_REQUEST 1.0\nset_load,weight,4.0,-12.0\n";
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsProjectSession reader;
    ConnectedMechanicsAuthoringResult authoring;
    ConnectedMechanicsResult runtime_result;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    connected_mechanics_sim_app_context_init(&context);
    runtime_result = connected_mechanics_sim_control_initialize(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&context.project_session, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(&context.project_session, "draft-acceptance").code == CONNECTED_MECHANICS_PROJECT_OK);
    context.dynamic_assembly = context.project_session.document.dynamic_assembly;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(&context.dynamic_assembly, &context.dynamic_runtime));
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_initialize(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_authoring_request(&context, request, &authoring));
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_edit_mode && context.dynamic_draft_dirty &&
            context.dynamic_assembly.nodes[1].external_force_x_n == 0.0 &&
            context.dynamic_draft_assembly.nodes[1].external_force_x_n == 4.0,
        "draft request cannot mutate the applied preset assembly");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_draft(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_as(&context.project_session, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    runtime_result = connected_mechanics_sim_control_advance(
        &context, context.sim_loop.policy.fixed_dt_seconds * 2.0);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_result_is_ok(runtime_result) &&
            !context.sim_loop.paused &&
            context.dynamic_runtime.code == CONNECTED_MECHANICS_DYNAMIC_OK,
        "Apply, Save, then Play advances the persisted draft without terminating the runtime");
    connected_mechanics_sim_control_pause(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reader, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        !context.dynamic_edit_mode && !context.dynamic_draft_dirty &&
            context.dynamic_assembly.nodes[1].external_force_x_n == 4.0 &&
            reader.document.dynamic_assembly.nodes[1].external_force_x_n == 4.0 &&
            strcmp(reader.document.dynamic_assembly.fixture_id, "authored_custom_v1") == 0,
        "Apply then Save persists the custom working assembly for reopen");
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_workspace_shutdown(&context);
    runtime_result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    connected_mechanics_sim_project_session_shutdown(&context.project_session);
    cleanup_paths(&paths);
}

static void test_k15_mixed_scene_authoring_acceptance(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsProjectSession reader;
    ConnectedMechanicsDynamicAssembly source_dynamic;
    ConnectedMechanicsRigidWorld source_rigid;
    ConnectedMechanicsRigidWorldState rigid_state;
    ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
    ConnectedMechanicsProjectDocument before_revert, stale_document;
    ConnectedMechanicsRigidBodyDefinition body;
    ConnectedMechanicsResult runtime_result;
    uint64_t before_digest, after_digest;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    connected_mechanics_sim_app_context_init(&context);
    runtime_result = connected_mechanics_sim_control_initialize(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(
        &context.project_session, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(
        &context.project_session, "k15-acceptance").code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(
        &source_rigid));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_from_domains(
        "k15_scene", "K15 canonical source", &context.project_session.document.dynamic_assembly,
        &source_rigid, &context.project_session.document.mixed_scene));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_compile(
        &context.project_session.document.mixed_scene, &source_dynamic, &source_rigid,
        &context.project_session.document.rigid_present));
    context.project_session.document.dynamic_assembly = source_dynamic;
    context.project_session.document.rigid_world = source_rigid;
    context.project_session.document.mixed_scene_present = true;
    context.rigid_world = source_rigid;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(
        &context.rigid_world, &rigid_state, &rigid_diagnostics));
    context.rigid_world_state = rigid_state;
    context.rigid_world_diagnostics = rigid_diagnostics;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_sync_visual_proxy(
        source_dynamic.fixture_id, &context.rigid_world, &context.rigid_world_state,
        &context.dynamic_assembly, &context.dynamic_runtime));
    context.rigid_published = true;
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_initialize(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_mixed_scene_document_current(
        &context.project_session.document, &before_digest));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    body = context.rigid_draft_world.bodies[1];
    body.mass_kg = 1.40;
    body.torque_nm = 0.55;
    body.angle_rad = 0.20;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_set_rigid_draft_body(
        &context, 1u, &body));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_draft(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_mixed_scene_document_current(
        &context.project_session.document, &after_digest));
    CMS_TEST_CHECK_MSG(suite,
        after_digest != before_digest &&
        context.project_session.document.mixed_scene.rigid.bodies[1].mass_kg == 1.40 &&
        context.project_session.document.rigid_world.bodies[1].torque_nm == 0.55 &&
        context.rigid_world.bodies[1].angle_rad == 0.20,
        "K15 Apply commits one K13 draft into canonical K14 source and compiled payload");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_as(
        &context.project_session, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reader,
        paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_project_documents_equal(&context.project_session.document,
            &reader.document) && connected_mechanics_sim_mixed_scene2d_digest(
                &reader.document.mixed_scene) == after_digest,
        "K15 source update survives save/open with its exact canonical digest");
    before_revert = context.project_session.document;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    body = context.rigid_draft_world.bodies[1]; body.mass_kg = 2.0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_set_rigid_draft_body(
        &context, 1u, &body));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&context.project_session.document, &before_revert,
            sizeof(before_revert)) == 0 && context.rigid_draft_world.bodies[1].mass_kg == 1.40,
        "K15 Revert restores the exact copied source snapshot without changing the project");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    body = context.rigid_draft_world.bodies[1]; body.mass_kg = 1.75;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_set_rigid_draft_body(
        &context, 1u, &body));
    context.project_session.document.rigid_world.bodies[1].mass_kg = 3.0;
    stale_document = context.project_session.document;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_workspace_apply_dynamic_draft(&context) &&
        memcmp(&context.project_session.document, &stale_document,
            sizeof(stale_document)) == 0,
        "K15 rejects stale source/compiled divergence before any draft commit");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_workspace_shutdown(&context);
    runtime_result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    connected_mechanics_sim_project_session_shutdown(&context.project_session);
    cleanup_paths(&paths);
}

static void test_k17_scalable_cloth_source_persistence(CmsTestSuite *suite) {
    static const char request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.1\n"
        "family,cloth_sheet\n"
        "scene_id,ai_cloth_sheet_64x64_v1\n"
        "label,AI cloth sheet 64x64\n"
        "tier,B\n"
        "quality,standard\n"
        "grid,64,64,0.03,1.20,0.01\n"
        "anchor,0,0,-0.945,1.20\n"
        "anchor,0,63,0.945,1.20\n";
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession writer, reader;
    ConnectedMechanicsProjectDocument preserved;
    ConnectedMechanicsScalableClothSource baseline_source;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsProjectResult parse_result;
    char text[65536];
    char *bad_grid;
    char *bad_profile;
    char *schema;
    char *source_version;
    char *solve_begin;
    char *grid_begin;
    size_t removed;
    size_t text_size = 0u;
    uint64_t baseline_digest;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&writer, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(&writer, "k17-source").code ==
        CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_parse_composable_request(
        request, &writer.document.scalable_cloth_source, &result));
    baseline_source = writer.document.scalable_cloth_source;
    connected_mechanics_sim_scalable_cloth_solve_profile_baseline(
        &baseline_source.solve_profile);
    baseline_digest = connected_mechanics_sim_scalable_cloth_source_digest(&baseline_source);
    writer.document.scalable_cloth_source_present = true;
    writer.document.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_as(&writer, paths.project_a).code ==
        CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reader, paths.project_a).code ==
        CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_project_documents_equal(&writer.document, &reader.document) &&
        reader.document.scalable_cloth_source_present &&
        reader.document.schema_minor == CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR &&
        reader.document.scalable_cloth_source.version ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION &&
        connected_mechanics_sim_scalable_cloth_solve_profile_validate(
            &reader.document.scalable_cloth_source.solve_profile) &&
        strcmp(reader.document.scalable_cloth_source.solve_profile.profile_id,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) == 0 &&
        connected_mechanics_sim_scalable_cloth_source_digest(
            &reader.document.scalable_cloth_source) == result.candidate_digest,
        "K17-S8.2 selected solve-profile source survives schema-1.13 Save/Open with exact identity");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    preserved = reader.document;
    bad_grid = strstr(text, "scalable_cloth.grid=64,64");
    CMS_TEST_REQUIRE(suite, bad_grid != NULL);
    bad_grid[strlen("scalable_cloth.grid=")] = '7';
    parse_result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        parse_result.code != CONNECTED_MECHANICS_PROJECT_OK &&
        memcmp(&reader.document, &preserved, sizeof(preserved)) == 0,
        "K17-S8.2 malformed persisted source rejects atomically without replacing a live document");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    bad_profile = strstr(text, CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID);
    CMS_TEST_REQUIRE(suite, bad_profile != NULL);
    bad_profile[0] = 'x';
    parse_result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        parse_result.code != CONNECTED_MECHANICS_PROJECT_OK &&
        memcmp(&reader.document, &preserved, sizeof(preserved)) == 0,
        "K17-S8.2 malformed solve-profile identity rejects without document mutation");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    schema = strstr(text, "CMS_PROJECT 1.24");
    CMS_TEST_REQUIRE(suite, schema != NULL);
    schema[14] = '1';
    schema[strlen("CMS_PROJECT 1.1")] = '2';
    parse_result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        parse_result.code != CONNECTED_MECHANICS_PROJECT_OK &&
        memcmp(&reader.document, &preserved, sizeof(preserved)) == 0,
        "K17-S8.2 rejects selected-profile bytes falsely labelled as schema 1.12");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    schema = strstr(text, "CMS_PROJECT 1.24");
    source_version = strstr(text, "scalable_cloth.version=2");
    solve_begin = strstr(text, "scalable_cloth.solve.version=");
    grid_begin = strstr(text, "scalable_cloth.grid=");
    CMS_TEST_REQUIRE(suite, schema != NULL && source_version != NULL &&
        solve_begin != NULL && grid_begin != NULL && grid_begin > solve_begin);
    schema[14] = '1';
    schema[strlen("CMS_PROJECT 1.1")] = '1';
    source_version[strlen("scalable_cloth.version=")] = '1';
    removed = (size_t)(grid_begin - solve_begin);
    memmove(solve_begin, grid_begin,
        text_size - (size_t)(grid_begin - text));
    text_size -= removed;
    text[text_size] = '\0';
    parse_result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        parse_result.code == CONNECTED_MECHANICS_PROJECT_OK &&
        reader.document.schema_minor == CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR &&
        reader.document.scalable_cloth_source.version ==
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION &&
        connected_mechanics_sim_scalable_cloth_solve_profile_validate(
            &reader.document.scalable_cloth_source.solve_profile) &&
        strcmp(reader.document.scalable_cloth_source.solve_profile.profile_id,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) == 0 &&
        connected_mechanics_sim_scalable_cloth_source_digest(
            &reader.document.scalable_cloth_source) == result.candidate_digest,
        "K17 integration retains schema-1.11/source-v1 identity as the selected S7B XPBD profile");
    writer.document.scalable_cloth_source = baseline_source;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_serialize(&writer.document,
        text, sizeof(text), &text_size).code == CONNECTED_MECHANICS_PROJECT_OK);
    schema = strstr(text, "CMS_PROJECT 1.24");
    CMS_TEST_REQUIRE(suite, schema != NULL);
    schema[14] = '1';
    schema[strlen("CMS_PROJECT 1.1")] = '2';
    parse_result = connected_mechanics_sim_project_parse(text, text_size, &reader.document);
    CMS_TEST_CHECK_MSG(suite,
        parse_result.code == CONNECTED_MECHANICS_PROJECT_OK &&
        reader.document.schema_minor == CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR &&
        strcmp(reader.document.scalable_cloth_source.solve_profile.profile_id,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_ID) == 0 &&
        connected_mechanics_sim_scalable_cloth_source_digest(
            &reader.document.scalable_cloth_source) == baseline_digest,
        "K17-S8.2 opens schema-1.12 baseline projects without changing S8.1 physical identity");
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_project_session_shutdown(&writer);
    cleanup_paths(&paths);
}

static void test_k16_composable_cloth_request_acceptance(CmsTestSuite *suite) {
    static const char request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_cloth_grid_3x3_v1\n"
        "label,AI cloth grid 3x3\n"
        "grid,3,3,0.20,1.20,0.075\n"
        "anchor,0,0,-0.20,1.20\n"
        "anchor,0,2,0.20,1.20\n";
    static const char malformed_request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_bad_v1\n"
        "label,bad\n"
        "grid,3,3,0.20,1.20,0.075\n"
        "anchor,0,0,-0.20,1.20\n"
        "unexpected,value\n";
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsProjectSession reader;
    ConnectedMechanicsProjectDocument before_request;
    ConnectedMechanicsProjectDocument before_revert;
    ConnectedMechanicsProjectDocument stale_document;
    ConnectedMechanicsComposablePresetResult result;
    ConnectedMechanicsResult runtime_result;
    uint64_t digest;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths));
    CMS_TEST_REQUIRE(suite, configure_roots(&roots, &paths));
    connected_mechanics_sim_app_context_init(&context);
    runtime_result = connected_mechanics_sim_control_initialize(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(
        &context.project_session, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(
        &context.project_session, "k16-composable").code == CONNECTED_MECHANICS_PROJECT_OK);
    context.dynamic_assembly = context.project_session.document.dynamic_assembly;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(
        &context.dynamic_assembly, &context.dynamic_runtime));
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_initialize(&context));
    before_request = context.project_session.document;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_workspace_apply_composable_cloth_request(
            &context, malformed_request, &result) &&
        result.code == CONNECTED_MECHANICS_COMPOSABLE_PRESET_INVALID_REQUEST &&
        memcmp(&context.project_session.document, &before_request,
            sizeof(before_request)) == 0,
        "K16 malformed candidate rejects before project or runtime mutation");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_composable_cloth_request(
        &context, request, &result));
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_edit_mode && context.dynamic_draft_dirty &&
        context.dynamic_draft_mixed_scene_present &&
        !context.project_session.document.mixed_scene_present &&
        context.dynamic_draft_assembly.node_count == 9u &&
        context.dynamic_assembly.node_count == before_request.dynamic_assembly.node_count,
        "K16 accepted family request remains an isolated paused full-source draft");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_draft(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_mixed_scene_document_current(
        &context.project_session.document, &digest));
    CMS_TEST_CHECK_MSG(suite,
        context.project_session.document.mixed_scene_present &&
        strcmp(context.project_session.document.mixed_scene.scene_id,
            "ai_cloth_grid_3x3_v1") == 0 &&
        context.dynamic_assembly.node_count == 9u &&
        context.dynamic_world.compiled && context.dynamic_world_state.initialized &&
        digest == result.candidate_digest,
        "K16 Apply atomically advances canonical source, compiled world, and candidate digest");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_as(
        &context.project_session, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&reader, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reader,
        paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_project_documents_equal(&context.project_session.document,
            &reader.document) && connected_mechanics_sim_mixed_scene2d_digest(
                &reader.document.mixed_scene) == digest,
        "K16 generated source survives Save/Open with exact digest equality");
    before_revert = context.project_session.document;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_composable_cloth_request(
        &context, request, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    CMS_TEST_CHECK_MSG(suite,
        memcmp(&context.project_session.document, &before_revert,
            sizeof(before_revert)) == 0 && !context.dynamic_draft_mixed_scene_present,
        "K16 Revert discards the candidate and restores the exact K14 source snapshot");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_composable_cloth_request(
        &context, request, &result));
    context.project_session.document.dynamic_assembly.nodes[1].mass_kg = 3.0;
    stale_document = context.project_session.document;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_workspace_apply_dynamic_draft(&context) &&
        memcmp(&context.project_session.document, &stale_document,
            sizeof(stale_document)) == 0,
        "K16 rejects stale source or compiled divergence without partial candidate commit");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    connected_mechanics_sim_project_session_shutdown(&reader);
    connected_mechanics_sim_workspace_shutdown(&context);
    runtime_result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(runtime_result));
    connected_mechanics_sim_project_session_shutdown(&context.project_session);
    cleanup_paths(&paths);
}

static void test_selected_save_transaction(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsAppContext c;
    ConnectedMechanicsProjectSession reopened;
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths) && configure_roots(&roots, &paths));
    connected_mechanics_sim_app_context_init(&c);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&c.project_session, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(&c.project_session, "named-experiment").code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_initialize(&c));
    c.dynamic_edit_mode = true;
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_project_save_selected(&c, paths.project_a));
    CMS_TEST_CHECK(suite, access(paths.project_a, F_OK) != 0);
    c.dynamic_edit_mode = false;
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_project_save_selected(&c, ""));
    CMS_TEST_CHECK(suite, c.project_session.current_path[0] == '\0');
    c.project_session.document.schema_minor = 16u;
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_project_save_selected(&c, paths.invalid_file));
    CMS_TEST_CHECK(suite, c.project_session.document.schema_minor == 16u);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_selected(&c, paths.project_a));
    CMS_TEST_CHECK(suite, c.project_session.document.schema_minor == CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR);
    CMS_TEST_CHECK(suite, !c.project_session.dirty && c.command_system.saved_revision == c.command_system.applied_revision);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&reopened, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reopened, paths.project_a).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite, connected_mechanics_sim_project_documents_equal(&reopened.document, &c.project_session.document));
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_project_save_selected(&c, paths.invalid_file));
    CMS_TEST_CHECK(suite, strcmp(c.project_session.current_path, paths.project_a) == 0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_selected(&c, paths.project_b));
    CMS_TEST_CHECK(suite, access(paths.project_a, F_OK) == 0 && access(paths.project_b, F_OK) == 0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_initialize(&c));
    (void)snprintf(c.project_session.document.project_id, sizeof(c.project_session.document.project_id), "keyboard-saved");
    c.project_session.dirty = true;
    ConnectedMechanicsRawInput save_key = {0};
    save_key.kind = CONNECTED_MECHANICS_INPUT_KEY;
    (void)snprintf(save_key.trigger, sizeof(save_key.trigger), "Cmd+S");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_intake(&c, &save_key));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_process(&c));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open(&reopened, paths.project_b).code == CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite, strcmp(reopened.document.project_id, "keyboard-saved") == 0 && !c.project_session.dirty);
    connected_mechanics_sim_project_session_shutdown(&reopened);
    connected_mechanics_sim_project_session_shutdown(&c.project_session);
}

static void test_interactive_open_transaction(CmsTestSuite *suite) {
    ProjectTestPaths paths;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsAppContext c;
    const size_t originals = connected_mechanics_sim_mechanics_preset_count();
    const size_t total = originals + connected_mechanics_sim_scalable_cloth_preset_count();
    CMS_TEST_REQUIRE(suite, prepare_paths(&paths) && configure_roots(&roots, &paths));
    connected_mechanics_sim_app_context_init(&c);
    c.roots = roots;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_control_initialize(&c).code == CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_session_initialize(&c.project_session, &roots));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_new(&c.project_session, "open-test").code == CONNECTED_MECHANICS_PROJECT_OK);
    c.project_session.document.dynamic_assembly = c.dynamic_assembly;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_initialize(&c));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&c, 1280u, 800u));
    c.workspace.dynamic_fixture_original_collapsed = false;
    c.workspace.dynamic_fixture_advanced_collapsed = false;
    c.workspace.dynamic_fixture_collapsed_groups = 0u;
    for (size_t family = 0u; family < total; ++family) {
        size_t selected = SIZE_MAX;
        for (size_t row = 0u; row < connected_mechanics_sim_preset_row_count(false, false, 0u); ++row) {
            ConnectedMechanicsFixtureListRowKind kind;
            size_t index;
            CMS_TEST_REQUIRE(suite, connected_mechanics_sim_preset_row_at(false, false, 0u, row, &kind, &index));
            if ((family < originals && kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET && index == family) ||
                (family >= originals && kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET && index == family - originals)) { selected = row; break; }
        }
        CMS_TEST_REQUIRE(suite, selected != SIZE_MAX);
        const CorePaneLeafRect *pane = connected_mechanics_sim_workspace_pane(&c, CONNECTED_MECHANICS_PANE_LEFT);
        (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&c, -10000.0f);
        (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&c, (float)selected * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX);
        float y = pane->rect.y + c.workspace.pane_style.header_height + CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX +
            ((float)selected + 0.5f) * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX - c.workspace.dynamic_fixture_scroll_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(&c, pane->rect.x + 24.0f, y));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_save_selected(&c, paths.project_a));
        ConnectedMechanicsProjectSession before = c.project_session;
        ConnectedMechanicsWorldState state_before = c.dynamic_world_state;
        CMS_TEST_CHECK(suite, connected_mechanics_sim_project_open_interactive(&c, paths.invalid_file, true).code != CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_CHECK(suite, memcmp(&before, &c.project_session, sizeof(before)) == 0);
        CMS_TEST_CHECK(suite, memcmp(&state_before, &c.dynamic_world_state, sizeof(state_before)) == 0);
        c.dynamic_edit_mode = true;
        CMS_TEST_CHECK(suite, connected_mechanics_sim_project_open_interactive(&c, paths.project_a, true).code != CONNECTED_MECHANICS_PROJECT_OK);
        c.dynamic_edit_mode = false;
        c.project_session.dirty = true;
        CMS_TEST_CHECK(suite, connected_mechanics_sim_project_open_interactive(&c, paths.project_a, false).code != CONNECTED_MECHANICS_PROJECT_OK);
        ConnectedMechanicsProjectResult opened = connected_mechanics_sim_project_open_interactive(&c, paths.project_a, true);
        if (opened.code != CONNECTED_MECHANICS_PROJECT_OK) printf("OPEN family=%zu code=%d message=%s\n", family, (int)opened.code, opened.message);
        CMS_TEST_REQUIRE(suite, opened.code == CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_CHECK(suite, connected_mechanics_sim_project_documents_equal(&before.document, &c.project_session.document));
        CMS_TEST_CHECK(suite, c.sim_loop.paused && c.sim_loop.tick_index == 0u && !c.project_session.dirty);
        CMS_TEST_CHECK(suite, c.scalable_cloth_active == (family >= originals));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_STEP));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
        CMS_TEST_CHECK(suite, c.sim_loop.tick_index == 1u);
        /* Repeat Open after stepping to exercise ownership replacement. */
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_project_open_interactive(&c, paths.project_a, false).code == CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_CHECK(suite, c.sim_loop.tick_index == 0u);
    }
    connected_mechanics_sim_scalable_cloth_session_shutdown(&c);
    connected_mechanics_sim_workspace_shutdown(&c);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_control_shutdown(&c).code == CONNECTED_MECHANICS_RESULT_OK);
    connected_mechanics_sim_project_session_shutdown(&c.project_session);
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "project_contract");
    test_interactive_open_transaction(&suite);
    test_selected_save_transaction(&suite);
    test_root_contract(&suite);
    test_schema_and_shared_config(&suite);
    test_atomic_save_reopen(&suite);
    test_k14_mixed_scene_persistence(&suite);
    test_launch_restores_dynamic_authored_assembly(&suite);
    test_draft_apply_save_reopen_acceptance(&suite);
    test_k15_mixed_scene_authoring_acceptance(&suite);
    test_k16_composable_cloth_request_acceptance(&suite);
    test_k17_scalable_cloth_source_persistence(&suite);
    return cms_test_suite_finish(&suite);
}
