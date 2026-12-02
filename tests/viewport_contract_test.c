#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "test_support/test_harness.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"

#include <math.h>

static bool start_headless(ConnectedMechanicsAppContext *context) {
    char *argv[] = {(char *)"connected_mechanics_sim", (char *)"--headless"};
    connected_mechanics_sim_app_context_init(context);
    return connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_bootstrap(context, 2, argv)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_config_load(context)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_state_seed(context)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_subsystems_init(context));
}

static void test_camera_and_projection(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    CoreViewport2D initial_2d;
    CoreViewport3DState initial_3d;
    const CorePaneLeafRect *center;
    float content_x_before;
    float content_y_before;
    float content_x_after;
    float content_y_after;
    double x;
    double y;
    double depth;
    double screen_y_before_pan;
    double screen_y_after_pan;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_layout(&context, 900u, 600u));
    center = connected_mechanics_sim_workspace_pane(
        &context, CONNECTED_MECHANICS_PANE_CENTER);
    CMS_TEST_REQUIRE(suite, center != NULL);
    initial_2d = context.viewport.mechanics_2d;
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_project(
            &context.viewport.camera,
            context.viewport.camera.target,
            400.0,
            300.0,
            &x,
            &y,
            &depth) &&
            fabs(x - 400.0) < 0.0001 && fabs(y - 300.0) < 0.0001,
        "camera target projects to viewport center");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_project(
            &context.viewport.camera,
            (CoreViewport3DVec3d){0.0, 1.1, 0.0},
            400.0,
            300.0,
            &x,
            &screen_y_before_pan,
            &depth) &&
            connected_mechanics_sim_viewport_pan(&context, 20.0, -10.0) &&
            fabs((double)context.viewport.mechanics_2d.pan_x -
                 ((double)initial_2d.pan_x + 20.0)) < 0.0001 &&
            fabs((double)context.viewport.mechanics_2d.pan_y -
                 ((double)initial_2d.pan_y - 10.0)) < 0.0001 &&
            connected_mechanics_sim_viewport_project(
                &context.viewport.camera,
                (CoreViewport3DVec3d){0.0, 1.1, 0.0},
                400.0,
                300.0,
                &x,
                &screen_y_after_pan,
                &depth) &&
            screen_y_after_pan < screen_y_before_pan,
        "2D screen-up pan moves rendered content up through the shared viewport state");
    CMS_TEST_REQUIRE(
        suite,
        core_viewport2d_screen_to_content(
            &context.viewport.mechanics_2d,
            44.0f,
            -28.0f,
            &content_x_before,
            &content_y_before).code == CORE_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_zoom_at(
            &context,
            center->rect.x + center->rect.width * 0.5 + 44.0,
            center->rect.y + center->rect.height * 0.52 - 28.0,
            1.25) &&
            core_viewport2d_screen_to_content(
                &context.viewport.mechanics_2d,
                44.0f,
                -28.0f,
                &content_x_after,
                &content_y_after).code == CORE_OK &&
            fabs((double)content_x_before - (double)content_x_after) < 0.0001 &&
            fabs((double)content_y_before - (double)content_y_after) < 0.0001,
        "2D zoom preserves the exact cursor-anchored content point");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_fit(&context, 900.0, 600.0),
        "2D fit resolves through the shared viewport state");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_reset(&context) &&
            fabs((double)context.viewport.mechanics_2d.zoom -
                 (double)initial_2d.zoom) < 0.0001,
        "2D reset restores its independent shared viewport state");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_toggle_3d(&context));
    initial_3d = context.viewport.camera;
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_orbit(&context, 0.2, 0.1) &&
            context.viewport.camera.orientation.azimuth_rad !=
                initial_3d.orientation.azimuth_rad,
        "3D orbit remains owned by core_viewport3d");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_begin_navigation(
            &context, 100.0, 100.0, false) &&
            connected_mechanics_sim_viewport_update_navigation(
                &context, 116.0, 92.0),
        "3D drag remains routed through its existing shared camera adapter");
    connected_mechanics_sim_viewport_end_navigation(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_toggle_3d(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        !context.viewport.inspection_3d_active &&
            fabs((double)context.viewport.mechanics_2d.zoom -
                 (double)initial_2d.zoom) < 0.0001,
        "2D state survives a 3D inspection round trip");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_viewport_set_device_scale(&context, 2.0) &&
            context.viewport.device_scale == 2.0,
        "high-DPI scale is explicit");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_update(&context, 800u, 600u));
    CMS_TEST_CHECK_MSG(
        suite,
        fabs(context.render_pipeline.snapshot.viewport.camera
                 .scale_px_per_world_unit -
             context.viewport.camera.scale_px_per_world_unit * 2.0) < 0.0001,
        "high-DPI scale is applied to the immutable render snapshot");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_viewport_set_device_scale(&context, 0.5),
        "invalid device scale rejected");
    (void)connected_mechanics_sim_app_shutdown(&context);
}

static void test_pick_ranking(CmsTestSuite *suite) {
    CoreScreenPickIndex index;
    CoreScreenPickConfig config = core_screen_pick_config_default();
    CoreScreenPickCandidate candidates[] = {
        {30u, 30, 100.0, 100.0, 2.0},
        {20u, 20, 100.0, 100.0, 1.0},
        {10u, 10, 101.0, 100.0, 0.0}
    };
    CoreScreenPickResult results[3];
    size_t count = 0u;
    CMS_TEST_REQUIRE(
        suite,
        core_screen_pick_index_init(&index, config).code == CORE_OK);
    CMS_TEST_REQUIRE(
        suite,
        core_screen_pick_index_rebuild(&index, candidates, 3u, 1u).code == CORE_OK);
    CMS_TEST_REQUIRE(
        suite,
        core_screen_pick_query_ranked(
            &index, 100.0, 100.0, results, 3u, &count).code == CORE_OK);
    CMS_TEST_CHECK_MSG(suite, count == 3u, "ranked query returns all captures");
    CMS_TEST_CHECK_MSG(
        suite,
        results[0].stable_key == 30u && results[1].stable_key == 20u,
        "equal-distance candidates rank by greater view depth");
    CMS_TEST_CHECK_MSG(
        suite,
        results[2].stable_key == 10u,
        "greater screen distance ranks after exact hits");
    core_screen_pick_index_destroy(&index);
}

static void test_reference_pick_and_size_matrix(CmsTestSuite *suite) {
    static const uint32_t sizes[][2] = {
        {480u, 320u}, {800u, 600u}, {1280u, 800u},
        {1600u, 900u}, {2560u, 1440u}
    };
    ConnectedMechanicsAppContext context;
    size_t index;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    for (index = 0u; index < sizeof(sizes) / sizeof(sizes[0]); ++index) {
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_render_update(
                &context, sizes[index][0], sizes[index][1]) &&
                connected_mechanics_sim_render_derive(&context));
        CMS_TEST_CHECK_MSG(
            suite,
            context.dynamic_published &&
                context.render_pipeline.diagnostics.last_command_count >= 30u,
            "five-size matrix retains the compact M2 assembly visual vocabulary");
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_render_submit(
                &context, CONNECTED_MECHANICS_RENDER_SUBMIT_NULL));
    }
    {
        const CorePaneLeafRect *center = connected_mechanics_sim_workspace_pane(
            &context, CONNECTED_MECHANICS_PANE_CENTER);
        double x;
        double y;
        double depth;
        CMS_TEST_REQUIRE(suite, center != NULL);
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_viewport_project(
                &context.viewport.camera,
                context.viewport.nodes[2],
                center->rect.x + center->rect.width * 0.5,
                center->rect.y + center->rect.height * 0.52,
                &x,
                &y,
                &depth));
        CMS_TEST_CHECK_MSG(
            suite,
            connected_mechanics_sim_viewport_pick(&context, center, x, y, true) &&
                context.viewport.selected_key == 3u,
            "projected reference node can be hovered and selected");
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_render_update(&context, 2560u, 1440u) &&
                connected_mechanics_sim_render_derive(&context));
        CMS_TEST_CHECK_MSG(
            suite,
            context.render_pipeline.snapshot.viewport.selected_key == 3u,
            "selection state crosses Update into the immutable frame snapshot");
    }
    (void)connected_mechanics_sim_app_shutdown(&context);
}

static void test_fit_runtime_cloth_bounds(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsScalableClothSource source;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(1, &source));
    /* Translate the sheet to prove Fit uses actual coordinates, not legacy origin. */
    source.top_y_m += 4;
    for (size_t i=0;i<source.anchor_count;++i) source.anchors[i].target_y_m += 4;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &context.scalable_cloth_world));
    context.scalable_cloth_active = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_set_device_scale(&context, 2.0));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_fit(&context, 600, 500));
    CMS_TEST_CHECK(suite, fabs(context.viewport.camera.target.y - (source.top_y_m - 0.5 * 31 * source.spacing_m)) < 1e-5);
    CoreViewport3DState rendered_camera = context.viewport.camera;
    rendered_camera.scale_px_per_world_unit *= context.viewport.device_scale;
    for (size_t i=0;i<context.scalable_cloth_world.point_count;++i) {
        double x,y,z;
        ConnectedMechanicsScalableClothPoint p=context.scalable_cloth_world.points[i];
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_project(&rendered_camera,
            (CoreViewport3DVec3d){p.x_m,p.y_m,0},300,250,&x,&y,&z));
        CMS_TEST_CHECK(suite,x>0 && x<600 && y>0 && y<500);
    }
    (void)connected_mechanics_sim_app_shutdown(&context);
}

static void test_fit_patch_reset_and_floor(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;ConnectedMechanicsDynamicAssembly a;
    CMS_TEST_REQUIRE(suite,start_headless(&context));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_soft_patch(&a));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_runtime_reset(&a,&context.dynamic_world,
        &context.dynamic_world_state,&context.dynamic_world_scratch,&context.dynamic_runtime,&context.dynamic_world_diagnostics));
    context.dynamic_published=true;context.scalable_cloth_active=false;context.rigid_published=false;
    for(size_t i=0;i<a.node_count;++i)context.dynamic_world_state.particles[i].position_y_m-=.85;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_viewport_set_device_scale(&context,2));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_viewport_fit(&context,600,500));
    CoreViewport3DState camera=context.viewport.camera;camera.scale_px_per_world_unit*=2;
    for(size_t i=0;i<a.node_count;++i) {double x,y,z;
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_viewport_project(&camera,(CoreViewport3DVec3d){a.nodes[i].authored_x_m,a.nodes[i].authored_y_m,0},300,250,&x,&y,&z));
        CMS_TEST_CHECK(suite,x>0 && x<600 && y>0 && y<500);
    }
    double x,y,z;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_viewport_project(&camera,(CoreViewport3DVec3d){2,-.24,0},300,250,&x,&y,&z));
    CMS_TEST_CHECK(suite,x>0 && x<600 && y>0 && y<500);
    (void)connected_mechanics_sim_app_shutdown(&context);
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "viewport_contract");
    test_camera_and_projection(&suite);
    test_fit_runtime_cloth_bounds(&suite);
    test_fit_patch_reset_and_floor(&suite);
    test_pick_ranking(&suite);
    test_reference_pick_and_size_matrix(&suite);
    return cms_test_suite_finish(&suite);
}
