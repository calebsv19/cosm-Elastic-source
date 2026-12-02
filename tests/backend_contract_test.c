#include "connected_mechanics_sim/render/backend.h"
#include "connected_mechanics_sim/render/mechanics_visual_assets.h"
#include "connected_mechanics_sim/render/mechanics_visual_style.h"
#include "test_support/test_harness.h"

#include <string.h>

#ifndef CONNECTED_MECHANICS_VK_RESOURCE_ROOT
#define CONNECTED_MECHANICS_VK_RESOURCE_ROOT "third_party/codework_shared/vk_renderer"
#endif

static void test_resource_root(CmsTestSuite *suite) {
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_backend_resource_root_valid(
            CONNECTED_MECHANICS_VK_RESOURCE_ROOT),
        "configured shader root contains every required SPIR-V asset");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_resource_root_valid(NULL),
        "null resource root rejected");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_resource_root_valid(""),
        "empty resource root rejected");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_resource_root_valid(
            "/definitely/not/a/cms/resource/root"),
        "missing resource root rejected");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_backend_font_root_valid(
            "third_party/codework_shared/assets/fonts"),
        "vendored core_font assets satisfy the required family closure");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_font_root_valid(
            "/definitely/not/a/cms/font/root"),
        "missing font root is rejected instead of using bitmap fallback");
}

static void test_mechanics_visual_resources(CmsTestSuite *suite) {
    const ConnectedMechanicsMechanicsVisualAssetManifest *manifest =
        connected_mechanics_sim_mechanics_visual_mass_material_manifest();
    CMS_TEST_CHECK_MSG(
        suite,
        manifest != NULL && strcmp(manifest->name, "mass.default.material") == 0 &&
            strcmp(manifest->relative_path, "mass_enamel.bmp") == 0 &&
            strlen(manifest->sha256) == 64u,
        "mass material has a stable packaged manifest identity");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_mechanics_visual_assets_root_valid("assets/mechanics"),
        "source mechanics asset root contains the validated material");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_mechanics_visual_assets_root_valid(
            "/definitely/not/a/cms/mechanics/root"),
        "invalid mechanics material root selects procedural fallback");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT)->line_thickness > 0.0f &&
            connected_mechanics_sim_mechanics_visual_style(
                CONNECTED_MECHANICS_MECHANICS_STYLE_MASS_DEFAULT)->accent.a == 255u,
        "style catalog exposes stable render-only defaults");
}

static void test_result_classification(CmsTestSuite *suite) {
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_backend_result_requires_recreate(
            VK_ERROR_OUT_OF_DATE_KHR),
        "out-of-date requests recreation");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_backend_result_requires_recreate(
            VK_SUBOPTIMAL_KHR),
        "suboptimal requests recreation");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_result_requires_recreate(VK_SUCCESS),
        "success does not recreate");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_result_requires_recreate(
            VK_ERROR_DEVICE_LOST),
        "device loss is a typed failure, not resize");
}

static void test_failure_names(CmsTestSuite *suite) {
    int failure;
    for (failure = CONNECTED_MECHANICS_BACKEND_OK;
         failure <= CONNECTED_MECHANICS_BACKEND_SWAPCHAIN_RECREATE_FAILED;
         ++failure) {
        const char *name = connected_mechanics_sim_backend_failure_name(
            (ConnectedMechanicsBackendFailure)failure);
        CMS_TEST_CHECK_MSG(suite, name != NULL && name[0] != '\0', "failure has stable name");
        CMS_TEST_CHECK_MSG(suite, strcmp(name, "unknown") != 0, "known failure is classified");
    }
    CMS_TEST_CHECK_MSG(
        suite,
        strcmp(
            connected_mechanics_sim_backend_failure_name(
                (ConnectedMechanicsBackendFailure)999),
            "unknown") == 0,
        "unknown failure is bounded");
}

static void test_invalid_lifecycle_requests(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    connected_mechanics_sim_app_context_init(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_initialize(
            NULL,
            960u,
            540u,
            true,
            true),
        "null context rejected before platform work");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_initialize(
            &context,
            0u,
            540u,
            true,
            true),
        "zero width rejected before platform work");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_present_clear(&context),
        "frame rejected before renderer init");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_backend_recreate(&context),
        "recreate rejected before renderer init");
    connected_mechanics_sim_backend_shutdown(&context);
    connected_mechanics_sim_backend_shutdown(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        context.backend.diagnostics.shutdown_count == 0u,
        "partial shutdown is idempotent");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "backend_contract");
    test_resource_root(&suite);
    test_mechanics_visual_resources(&suite);
    test_result_classification(&suite);
    test_failure_names(&suite);
    test_invalid_lifecycle_requests(&suite);
    return cms_test_suite_finish(&suite);
}
