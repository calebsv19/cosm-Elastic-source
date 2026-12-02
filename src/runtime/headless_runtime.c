#include "connected_mechanics_sim/runtime/runtime.h"
#include "connected_mechanics_sim/diagnostics/diagnostics.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_fixture.h"
#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"
#include "connected_mechanics_sim/mechanics/mechanics_matrix.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_analysis.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"

#include <math.h>
#include <inttypes.h>
#include "connected_mechanics_sim/session/session.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool run_k17_s8_3_offline_once(
    ConnectedMechanicsOfflineHorizonReceipt *receipt) {
    ConnectedMechanicsAppContext *context;
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsResult result;
    bool ok = false;
    context = calloc(1u, sizeof(*context));
    if (context == NULL || receipt == NULL) {
        free(context);
        return false;
    }
    connected_mechanics_sim_app_context_init(context);
    if (!connected_mechanics_sim_scalable_cloth_preset_at(0u, &source)) goto cleanup;
    context->project_session.document.active_system =
        CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    context->project_session.document.scalable_cloth_source_present = true;
    context->project_session.document.scalable_cloth_source = source;
    result = connected_mechanics_sim_control_initialize(context);
    if (!connected_mechanics_sim_result_is_ok(result) ||
        context->sim_loop.policy.drop_excess_accumulator_on_clamp) goto cleanup;
    ConnectedMechanicsSessionRequest request = {CMS_SESSION_HORIZON,
        connected_mechanics_sim_session_identity(context), 120u, NULL};
    ConnectedMechanicsSessionReceipt horizon = connected_mechanics_sim_session_execute(context, &request);
    *receipt = horizon.horizon;
    ok = horizon.code == CMS_SESSION_OK && receipt->exact &&
        receipt->requested_physical_time_seconds == 1.0 &&
        receipt->simulation_time_advanced_seconds == 1.0 &&
        context->scalable_cloth_world.step_count == 480u &&
        context->scalable_cloth_world.quality_diagnostics.finite &&
        context->time_diagnostics.dropped_physical_time_seconds == 0.0;
cleanup:
    if (context->sim_initialized) {
        (void)connected_mechanics_sim_control_shutdown(context);
    }
    connected_mechanics_sim_scalable_cloth_session_shutdown(context);
    free(context);
    return ok;
}

ConnectedMechanicsResult connected_mechanics_sim_runtime_run_headless(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->runtime_started) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_STAGE_ORDER,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "runtime must be started before the headless loop");
    }
    if (context->scalable_cloth_diagnostics_requested) {
        size_t preset_index;
        for (preset_index = 0u;
             preset_index < connected_mechanics_sim_scalable_cloth_preset_count();
             ++preset_index) {
            ConnectedMechanicsScalableClothDiagnosticResult diagnostic;
            char line[1024];
            if (!connected_mechanics_sim_scalable_cloth_analyze_preset(
                    preset_index, &diagnostic) ||
                !connected_mechanics_sim_scalable_cloth_format_diagnostic(
                    &diagnostic, line, sizeof(line))) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    "Tier-A cloth diagnostic matrix failed");
            }
            (void)printf("%s\n", line);
        }
    }
    {
        ConnectedMechanicsOfflineHorizonReceipt left;
        ConnectedMechanicsOfflineHorizonReceipt right;
        memset(&left, 0, sizeof(left));
        memset(&right, 0, sizeof(right));
        bool k17_s8_3_ok = run_k17_s8_3_offline_once(&left) &&
            run_k17_s8_3_offline_once(&right) &&
            left.final_state_digest != 0u &&
            left.final_state_digest == right.final_state_digest;
        (void)printf("CMS_K17_S8_3_RESULT 1.0 backlog=retained clamp_ticks=8 "
            "horizon_ticks=%llu physical_time_s=%.17g executed_ticks=%llu "
            "state=%016" PRIx64 " replay=%s dropped_time_s=0 status=%s\n",
            (unsigned long long)left.requested_ticks,
            left.requested_physical_time_seconds,
            (unsigned long long)left.executed_ticks,
            left.final_state_digest,
            k17_s8_3_ok ? "exact" : "failed",
            k17_s8_3_ok ? "ok" : "failed");
        if (!k17_s8_3_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K17-S8.3 retained-backlog/offline-horizon acceptance failed");
    }
    {
        ConnectedMechanicsScalableClothSource source;
        ConnectedMechanicsScalableClothWorld left, right;
        uint64_t left_digest = 0u, right_digest = 0u;
        size_t step;
        bool k17_s8_2_ok;
        memset(&source, 0, sizeof(source));
        connected_mechanics_sim_scalable_cloth_world_init(&left);
        connected_mechanics_sim_scalable_cloth_world_init(&right);
        k17_s8_2_ok = connected_mechanics_sim_scalable_cloth_preset_at(0u, &source) &&
            connected_mechanics_sim_scalable_cloth_world_compile(&source, &left) &&
            connected_mechanics_sim_scalable_cloth_world_compile(&source, &right);
        for (step = 0u; k17_s8_2_ok && step < 480u; ++step) {
            k17_s8_2_ok = connected_mechanics_sim_scalable_cloth_world_step(
                    &left, 1.0 / 480.0) &&
                connected_mechanics_sim_scalable_cloth_world_step(&right, 1.0 / 480.0);
        }
        if (k17_s8_2_ok) {
            left_digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&left);
            right_digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&right);
            k17_s8_2_ok = left_digest != 0u && left_digest == right_digest &&
                strcmp(source.solve_profile.profile_id,
                    CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) == 0 &&
                left.quality_diagnostics.finite && right.quality_diagnostics.finite &&
                left.quality_diagnostics.step_count == 480u &&
                left.quality_diagnostics.constraint_evaluation_count == 58260u &&
                left.quality_diagnostics.overall.maximum_m < 0.08 &&
                left.quality_diagnostics.overall.rms_m < 0.01 &&
                left.quality_diagnostics.maximum_absolute_relative_area_error < 0.20 &&
                left.quality_diagnostics.maximum_anchor_position_error_m == 0.0 &&
                left.quality_diagnostics.maximum_anchor_previous_position_error_m == 0.0 &&
                left.quality_diagnostics.inverted_triangle_count == 0u &&
                memcmp(&left.quality_diagnostics, &right.quality_diagnostics,
                    sizeof(left.quality_diagnostics)) == 0;
        }
        (void)printf("CMS_K17_S8_2_RESULT 1.0 profile=%s source=%016" PRIx64
            " state=%016" PRIx64 " steps=%llu physical_time_s=%.17g"
            " residual_max_m=%.17g residual_rms_m=%.17g area_ratio=%.17g"
            " area_min_ratio=%.17g area_error=%.17g inversions=%zu anchor_error_m=%.17g"
            " replay=%s finite=%u status=%s\n",
            source.solve_profile.profile_id,
            connected_mechanics_sim_scalable_cloth_source_digest(&source), left_digest,
            (unsigned long long)left.quality_diagnostics.step_count,
            left.quality_diagnostics.physical_time_seconds,
            left.quality_diagnostics.overall.maximum_m,
            left.quality_diagnostics.overall.rms_m,
            left.quality_diagnostics.total_signed_area_ratio,
            left.quality_diagnostics.minimum_signed_area_ratio,
            left.quality_diagnostics.maximum_absolute_relative_area_error,
            left.quality_diagnostics.inverted_triangle_count,
            left.quality_diagnostics.maximum_anchor_position_error_m,
            k17_s8_2_ok ? "exact" : "failed",
            left.quality_diagnostics.finite ? 1u : 0u,
            k17_s8_2_ok ? "ok" : "failed");
        connected_mechanics_sim_scalable_cloth_world_destroy(&right);
        connected_mechanics_sim_scalable_cloth_world_destroy(&left);
        if (!k17_s8_2_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K17-S8.2 scalable cloth solve-quality acceptance failed");
    }
    {
        ConnectedMechanicsRigidWorld world;
        ConnectedMechanicsRigidWorldState state;
        ConnectedMechanicsRigidWorldDiagnostics diagnostics;
        size_t step;
        bool k11_ok = connected_mechanics_sim_rigid_seed_rotor_contact(&world) &&
            connected_mechanics_sim_rigid_world_reset(&world, &state, &diagnostics);
        for (step = 0u; k11_ok && step < 240u; ++step) k11_ok =
            connected_mechanics_sim_rigid_world_step(&world, &state, 1.0 / 480.0, &diagnostics);
        k11_ok = k11_ok && diagnostics.finite && fabs(state.bodies[1].angle_rad) > 1e-5;
        (void)printf("CMS_K11_RESULT 1.0 bodies=%zu joints=%zu angle_rad=%.17g residual_m=%.17g finite=%u status=%s\n",
            diagnostics.body_count, diagnostics.joint_count, state.bodies[1].angle_rad,
            diagnostics.maximum_joint_residual_m, diagnostics.finite ? 1u : 0u, k11_ok ? "ok" : "failed");
        if (!k11_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K11 rigid-body acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly, compiled;
        ConnectedMechanicsRigidWorld rigid, compiled_rigid;
        ConnectedMechanicsMixedScene2D scene;
        ConnectedMechanicsDynamicRuntime dynamic_runtime;
        ConnectedMechanicsRigidWorldState rigid_state;
        ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
        bool rigid_present = false;
        uint64_t first, second;
        bool k14_ok = connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly) &&
            connected_mechanics_sim_rigid_seed_pulley_counterweight(&rigid) &&
            connected_mechanics_sim_mixed_scene2d_from_domains("k14_mixed_v1", "K14 Mixed", &assembly, &rigid, &scene);
        first = k14_ok ? connected_mechanics_sim_mixed_scene2d_digest(&scene) : 0u;
        k14_ok = k14_ok && connected_mechanics_sim_mixed_scene2d_compile(&scene, &compiled, &compiled_rigid, &rigid_present) &&
            rigid_present && connected_mechanics_sim_dynamic_runtime_reset(&compiled, &dynamic_runtime) &&
            connected_mechanics_sim_rigid_world_reset(&compiled_rigid, &rigid_state, &rigid_diagnostics);
        second = k14_ok ? connected_mechanics_sim_mixed_scene2d_digest(&scene) : 0u;
        k14_ok = k14_ok && first != 0u && first == second && rigid_diagnostics.finite;
        (void)printf("CMS_K14_RESULT 1.0 particles=%zu rigid_bodies=%zu joints=%zu digest=%016" PRIx64 " finite=%u status=%s\n",
            compiled.node_count, compiled_rigid.body_count, compiled_rigid.joint_count, first,
            k14_ok ? 1u : 0u, k14_ok ? "ok" : "failed");
        if (!k14_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K14 mixed scene acceptance failed");
    }
    {
        ConnectedMechanicsRigidWorld world;
        ConnectedMechanicsRigidWorldState state;
        ConnectedMechanicsRigidWorldDiagnostics diagnostics;
        size_t step;
        bool k12_ok = connected_mechanics_sim_rigid_seed_pulley_counterweight(&world) &&
            connected_mechanics_sim_rigid_world_reset(&world, &state, &diagnostics);
        for (step = 0u; k12_ok && step < 360u; ++step) k12_ok =
            connected_mechanics_sim_rigid_world_step(&world, &state, 1.0 / 480.0, &diagnostics);
        k12_ok = k12_ok && diagnostics.finite && diagnostics.maximum_joint_residual_m < 0.08 &&
            state.bodies[1].position_m.y < state.bodies[0].position_m.y;
        (void)printf("CMS_K12_RESULT 1.0 bodies=%zu joints=%zu wheel_static=%u residual_m=%.17g left_y_m=%.17g right_y_m=%.17g finite=%u status=%s\n",
            diagnostics.body_count, diagnostics.joint_count, state.bodies[2].is_static ? 1u : 0u,
            diagnostics.maximum_joint_residual_m, state.bodies[0].position_m.y, state.bodies[1].position_m.y,
            diagnostics.finite ? 1u : 0u, k12_ok ? "ok" : "failed");
        if (!k12_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K12 fixed-axis pulley acceptance failed");
    }
    {
        ConnectedMechanicsRigidWorld source, candidate, replay_a, replay_b;
        ConnectedMechanicsRigidWorldState state_a, state_b;
        ConnectedMechanicsRigidWorldDiagnostics diagnostics;
        ConnectedMechanicsRigidBodyDefinition body;
        char request[256];
        size_t step;
        memset(&candidate, 0, sizeof(candidate));
        memset(&replay_a, 0, sizeof(replay_a));
        memset(&replay_b, 0, sizeof(replay_b));
        memset(&state_a, 0, sizeof(state_a));
        memset(&state_b, 0, sizeof(state_b));
        bool k13_ok = connected_mechanics_sim_rigid_seed_rotor_contact(&source);
        body = source.bodies[1]; body.shape = core_collision2d_shape_circle(0.11);
        body.mode = CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC; body.mass_kg = 1.4;
        body.torque_nm = 0.55; body.angle_rad = 0.20;
        k13_ok = k13_ok && connected_mechanics_sim_rigid_authoring_build_body_request(&body, request, sizeof(request)) &&
            connected_mechanics_sim_rigid_authoring_apply_request(&source, request, &candidate) &&
            source.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_BOX &&
            connected_mechanics_sim_rigid_world_reset(&candidate, &state_a, &diagnostics) &&
            connected_mechanics_sim_rigid_world_reset(&candidate, &state_b, &diagnostics);
        replay_a = candidate; replay_b = candidate;
        for (step = 0u; k13_ok && step < 120u; ++step) k13_ok =
            connected_mechanics_sim_rigid_world_step(&replay_a, &state_a, 1.0 / 480.0, &diagnostics) &&
            connected_mechanics_sim_rigid_world_step(&replay_b, &state_b, 1.0 / 480.0, &diagnostics);
        k13_ok = k13_ok && memcmp(&state_a, &state_b, sizeof(state_a)) == 0 && diagnostics.finite;
        (void)printf("CMS_K13_RESULT 1.0 shape=circle mode=dynamic mass_kg=%.17g torque_nm=%.17g angle_rad=%.17g replay=%s status=%s\n",
            candidate.bodies[1].mass_kg, candidate.bodies[1].torque_nm, candidate.bodies[1].angle_rad,
            k13_ok ? "exact" : "failed", k13_ok ? "ok" : "failed");
        if (!k13_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K13 rigid authoring acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly, compiled;
        ConnectedMechanicsRigidWorld source, edited, compiled_rigid;
        ConnectedMechanicsMixedScene2D scene;
        ConnectedMechanicsRigidBodyDefinition body;
        ConnectedMechanicsRigidWorldState state_a, state_b;
        ConnectedMechanicsRigidWorldDiagnostics diagnostics;
        char request[256];
        uint64_t before, after;
        size_t step;
        bool rigid_present = false;
        memset(&edited, 0, sizeof(edited));
        bool k15_ok = connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly) &&
            connected_mechanics_sim_rigid_seed_pulley_counterweight(&source) &&
            connected_mechanics_sim_mixed_scene2d_from_domains("k15_mixed_v1", "K15 Mixed", &assembly,
                &source, &scene);
        before = k15_ok ? connected_mechanics_sim_mixed_scene2d_digest(&scene) : 0u;
        body = source.bodies[1]; body.mass_kg = 1.4; body.torque_nm = 0.55; body.angle_rad = 0.2;
        k15_ok = k15_ok && connected_mechanics_sim_rigid_authoring_build_body_request(&body,
            request, sizeof(request)) && connected_mechanics_sim_rigid_authoring_apply_request(
            &source, request, &edited);
        scene.rigid = edited;
        after = k15_ok ? connected_mechanics_sim_mixed_scene2d_digest(&scene) : 0u;
        k15_ok = k15_ok && after != 0u && after != before &&
            connected_mechanics_sim_mixed_scene2d_compile(&scene, &compiled, &compiled_rigid,
                &rigid_present) && rigid_present && compiled_rigid.bodies[1].mass_kg == 1.4 &&
            connected_mechanics_sim_rigid_world_reset(&compiled_rigid, &state_a, &diagnostics) &&
            connected_mechanics_sim_rigid_world_reset(&compiled_rigid, &state_b, &diagnostics);
        for (step = 0u; k15_ok && step < 120u; ++step) k15_ok =
            connected_mechanics_sim_rigid_world_step(&compiled_rigid, &state_a, 1.0 / 480.0,
                &diagnostics) && connected_mechanics_sim_rigid_world_step(&compiled_rigid,
                &state_b, 1.0 / 480.0, &diagnostics);
        k15_ok = k15_ok && memcmp(&state_a, &state_b, sizeof(state_a)) == 0 && diagnostics.finite;
        (void)printf("CMS_K15_RESULT 1.0 source_updated=1 digest=%016" PRIx64
            " replay=%s finite=%u status=%s\n", after, k15_ok ? "exact" : "failed",
            k15_ok ? 1u : 0u, k15_ok ? "ok" : "failed");
        if (!k15_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K15 mixed-scene authoring acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        size_t step;
        bool k4_ok = connected_mechanics_sim_cloth_seed_hanging_patch(&assembly);
        memset(&state, 0, sizeof(state)); memset(&diagnostics, 0, sizeof(diagnostics));
        if (k4_ok) k4_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        for (step = 0u; k4_ok && step < 64u; ++step) k4_ok = connected_mechanics_sim_world_step(
            &world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics);
        (void)printf("CMS_K4_RESULT 1.0 case=k4_hanging_cloth status=%s particles=%zu/%zu "
            "constraints=%zu/%zu iterations=%u/%u stretch=%zu shear=%zu bend=%zu area=%zu attachments=%zu "
            "max_residual=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code), diagnostics.capacity.particle_count,
            diagnostics.capacity.particle_capacity, diagnostics.capacity.constraint_count,
            diagnostics.capacity.constraint_capacity, state.constraint_diagnostics.executed_iterations,
            state.constraint_diagnostics.requested_iterations,
            state.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH].constraint_count,
            state.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR].constraint_count,
            state.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND].constraint_count,
            state.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA].constraint_count,
            state.constraint_diagnostics.families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT].constraint_count,
            state.constraint_diagnostics.maximum_residual_m, k4_ok ? 1u : 0u);
        if (!k4_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K4 deterministic cloth fixture acceptance failed");
    }
    {
        ConnectedMechanicsScenarioMatrixResult matrix;
        bool k10_ok = connected_mechanics_sim_mechanics_run_scenario_matrix(&matrix);
        (void)printf("CMS_K10_RESULT 1.0 cases=%zu accepted=%zu invalid_scene_rejected=%u status=%s\n",
            matrix.case_count, matrix.accepted_count, matrix.invalid_scene_rejected ? 1u : 0u,
            k10_ok ? "ok" : "failed");
        if (!k10_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K10 deterministic scenario matrix acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        size_t step;
        bool k5_ok = connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_impact(&assembly);
        memset(&state, 0, sizeof(state));
        memset(&diagnostics, 0, sizeof(diagnostics));
        if (k5_ok) k5_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        for (step = 0u; k5_ok && step < 480u; ++step) k5_ok = connected_mechanics_sim_world_step(
            &world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics);
        k5_ok = k5_ok && state.measurements.peak_contact_count > 0u &&
            state.measurements.peak_contact_impulse_kg_mps > 0.0;
        (void)printf("CMS_K5_RESULT 1.0 case=k5_cloth_kinematic_impact status=%s particles=%zu/%zu "
            "kinematic_bodies=%zu contacts_peak=%zu impulse_peak_kg_mps=%.17g disc_x_m=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code), diagnostics.capacity.particle_count,
            diagnostics.capacity.particle_capacity, world.kinematic_body_count,
            state.measurements.peak_contact_count, state.measurements.peak_contact_impulse_kg_mps,
            published.kinematic_bodies[0].position_x_m, k5_ok ? 1u : 0u);
        if (!k5_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K5 kinematic cloth-impact fixture acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        size_t step;
        bool k5_anchor_ok = connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_anchor_block(&assembly);
        memset(&state, 0, sizeof(state));
        memset(&diagnostics, 0, sizeof(diagnostics));
        if (k5_anchor_ok) k5_anchor_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        for (step = 0u; k5_anchor_ok && step < 480u; ++step) k5_anchor_ok = connected_mechanics_sim_world_step(
            &world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics);
        k5_anchor_ok = k5_anchor_ok &&
            fabs(state.particles[0].position_x_m + 0.22) <= 1.0e-10 &&
            fabs(state.particles[0].position_y_m - 1.25) <= 1.0e-10 &&
            state.kinematic_body_blocked[0] &&
            published.kinematic_bodies[0].position_x_m <= -0.355 + 1.0e-10 &&
            fabs(published.kinematic_bodies[0].velocity_x_m_per_s) <= 1.0e-12;
        (void)printf("CMS_K5_RESULT 1.0 case=k5_attachment_block status=%s blocked=%u "
            "anchor_x_m=%.17g anchor_y_m=%.17g disc_x_m=%.17g disc_y_m=%.17g disc_vx_mps=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code), state.kinematic_body_blocked[0] ? 1u : 0u,
            state.particles[0].position_x_m, state.particles[0].position_y_m,
            published.kinematic_bodies[0].position_x_m, published.kinematic_bodies[0].position_y_m,
            published.kinematic_bodies[0].velocity_x_m_per_s, k5_anchor_ok ? 1u : 0u);
        if (!k5_anchor_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K5 attachment-block fixture acceptance failed");
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        size_t step;
        size_t peak_broadphase = 0u;
        size_t peak_excluded = 0u;
        size_t peak_self_contacts = 0u;
        bool k6_ok = connected_mechanics_sim_cloth_seed_folded_strip_self_contact(&assembly);
        memset(&state, 0, sizeof(state));
        memset(&diagnostics, 0, sizeof(diagnostics));
        if (k6_ok) k6_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        peak_broadphase = state.contact_diagnostics.broadphase_pair_count;
        peak_excluded = state.contact_diagnostics.self_excluded_pair_count;
        peak_self_contacts = state.contact_diagnostics.self_contact_count;
        for (step = 0u; k6_ok && step < 480u; ++step) {
            k6_ok = connected_mechanics_sim_world_step(&world, &state, &scratch, 1.0 / 480.0,
                &published, &diagnostics);
            if (state.contact_diagnostics.broadphase_pair_count > peak_broadphase)
                peak_broadphase = state.contact_diagnostics.broadphase_pair_count;
            if (state.contact_diagnostics.self_excluded_pair_count > peak_excluded)
                peak_excluded = state.contact_diagnostics.self_excluded_pair_count;
            if (state.contact_diagnostics.self_contact_count > peak_self_contacts)
                peak_self_contacts = state.contact_diagnostics.self_contact_count;
        }
        k6_ok = k6_ok && peak_broadphase > 0u && peak_excluded > 0u && peak_self_contacts > 0u &&
            hypot(state.particles[3].position_x_m - state.particles[2].position_x_m,
                  state.particles[3].position_y_m - state.particles[2].position_y_m) >= 0.16 - 1.0e-7;
        (void)printf("CMS_K6_RESULT 1.0 case=k6_folded_self_contact status=%s pair_capacity=%zu "
            "broadphase_peak=%zu excluded_peak=%zu self_contacts_peak=%zu layer_distance_m=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code),
            diagnostics.capacity.self_contact_pair_capacity, peak_broadphase, peak_excluded,
            peak_self_contacts, hypot(state.particles[3].position_x_m - state.particles[2].position_x_m,
                state.particles[3].position_y_m - state.particles[2].position_y_m), k6_ok ? 1u : 0u);
        if (!k6_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K6 folded self-contact fixture acceptance failed");
    }
    {
        size_t index;
        for (index = 0u; index < connected_mechanics_sim_mechanics_preset_count(); ++index) {
            const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_at(index);
            const ConnectedMechanicsMechanicsProofSpec *spec = connected_mechanics_sim_mechanics_preset_proof_at(index);
            ConnectedMechanicsMechanicsProofResult first, second;
            bool k7_ok = preset != NULL && spec != NULL &&
                connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &first) &&
                connected_mechanics_sim_mechanics_preset_run_proof(preset, spec, &second) &&
                first.replay_digest == second.replay_digest;
            (void)printf("CMS_K7_RESULT 1.0 scenario=%s status=%s purpose=%s horizon=%u contacts_peak=%zu residual_m=%.17g digest=%016" PRIx64 "\n",
                preset == NULL ? "invalid" : preset->id, k7_ok ? "ok" : "failed",
                spec == NULL ? "invalid" : spec->purpose, spec == NULL ? 0u : spec->horizon_steps,
                first.peak_contacts, first.maximum_residual_m, first.replay_digest);
            if (!k7_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K7 proof catalogue acceptance failed");
        }
    }
    {
        ConnectedMechanicsDynamicAssembly assembly, rebuilt;
        ConnectedMechanicsScene2D scene;
        bool k8_ok = connected_mechanics_sim_mechanics_preset_seed(
            connected_mechanics_sim_mechanics_preset_find("cloth_obstacle_push_v1"), &assembly) &&
            connected_mechanics_sim_scene2d_from_assembly("k8_obstacle_push_v1", &assembly, &scene) &&
            connected_mechanics_sim_scene2d_compile(&scene, &rebuilt);
        (void)printf("CMS_K8_RESULT 1.0 scene=%s status=%s version=%u particles=%zu constraints=%zu colliders=%zu actors=%zu fields=%zu probes=%zu digest=%016" PRIx64 "\n",
            k8_ok ? scene.scene_id : "invalid", k8_ok ? "ok" : "failed", k8_ok ? scene.version : 0u,
            k8_ok ? scene.particle_count : 0u, k8_ok ? scene.constraint_count : 0u,
            k8_ok ? scene.collider_count : 0u, k8_ok ? scene.kinematic_actor_count : 0u,
            k8_ok ? scene.field_count : 0u, k8_ok ? scene.probe_count : 0u,
            k8_ok ? connected_mechanics_sim_scene2d_digest(&scene) : 0u);
        if (!k8_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K8 typed scene document acceptance failed");
    }

    if (!connected_mechanics_sim_command_enqueue_current_revision(
            context, CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE) ||
        !connected_mechanics_sim_command_drain(context)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "headless Play command failed");
    }
    {
        ConnectedMechanicsResult result =
            connected_mechanics_sim_control_advance(
                context,
                context->sim_loop.policy.fixed_dt_seconds);
        if (!connected_mechanics_sim_result_is_ok(result)) {
            return result;
        }
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        size_t step;
        bool k3_ok = connected_mechanics_sim_strand_seed_hanging_rope(&assembly);
        memset(&state, 0, sizeof(state)); memset(&diagnostics, 0, sizeof(diagnostics));
        if (k3_ok) k3_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        for (step = 0u; k3_ok && step < 32u; ++step) k3_ok = connected_mechanics_sim_world_step(
            &world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics);
        (void)printf("CMS_K3_RESULT 1.0 case=k3_hanging_rope status=%s particles=%zu/%zu "
            "constraints=%zu/%zu iterations=%u/%u max_residual_m=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code), diagnostics.capacity.particle_count,
            diagnostics.capacity.particle_capacity, diagnostics.capacity.constraint_count,
            diagnostics.capacity.constraint_capacity, state.constraint_diagnostics.executed_iterations,
            state.constraint_diagnostics.requested_iterations, state.constraint_diagnostics.maximum_residual_m,
            k3_ok ? 1u : 0u);
        if (!k3_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K3 deterministic strand fixture acceptance failed");
        k3_ok = connected_mechanics_sim_strand_seed_hair_wind(&assembly);
        memset(&state, 0, sizeof(state)); memset(&diagnostics, 0, sizeof(diagnostics));
        if (k3_ok) k3_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state,
            &scratch, &published, &diagnostics);
        for (step = 0u; k3_ok && step < 32u; ++step) k3_ok = connected_mechanics_sim_world_step(
            &world, &state, &scratch, 1.0 / 480.0, &published, &diagnostics);
        (void)printf("CMS_K3_RESULT 1.0 case=k3_wind_hair status=%s particles=%zu/%zu "
            "constraints=%zu/%zu iterations=%u/%u max_residual_m=%.17g finite=%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code), diagnostics.capacity.particle_count,
            diagnostics.capacity.particle_capacity, diagnostics.capacity.constraint_count,
            diagnostics.capacity.constraint_capacity, state.constraint_diagnostics.executed_iterations,
            state.constraint_diagnostics.requested_iterations, state.constraint_diagnostics.maximum_residual_m,
            k3_ok ? 1u : 0u);
        if (!k3_ok) return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP, "K3 wind hair fixture acceptance failed");
    }
    if (!connected_mechanics_sim_render_update(context, 1280u, 800u) ||
        !connected_mechanics_sim_render_derive(context) ||
        !connected_mechanics_sim_render_submit(
            context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_NULL)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "null workspace frame failed");
    }
    context->headless_iterations += 1U;
    {
        char summary[1024];
        if (!connected_mechanics_sim_diagnostics_format_headless_summary(
                context, summary, sizeof(summary))) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                "headless summary formatting failed");
        }
        (void)printf("%s\n", summary);
    }
    if (context->mechanics_published) {
        size_t index;
        for (index = 0u; index < context->mechanics_comparison.result_count;
             ++index) {
            const ConnectedMechanicsExperimentResult *result =
                &context->mechanics_comparison.results[index];
            (void)printf(
                "CMS_M1_RESULT 1.0 variant=%s status=%s mass_kg=%.9g "
                "max_displacement_m=%.9g utilization=%.9g\n",
                result->experiment_id,
                connected_mechanics_sim_solve_code_name(result->code),
                result->mass_kg,
                result->maximum_displacement_m,
                result->maximum_utilization);
        }
    }
    if (context->dynamic_published) {
        const ConnectedMechanicsRuntimeMeasurementState *measurement =
            &context->dynamic_runtime.measurements;
        (void)printf(
            "CMS_M2_RESULT 1.0 fixture=%s status=%s time_s=%.9g "
            "extension_m=%.9g force_n=%.9g energy_j=%.9g settled=%u\n",
            context->dynamic_assembly.fixture_id,
            connected_mechanics_sim_dynamic_solve_code_name(context->dynamic_runtime.code),
            measurement->simulation_time_s,
            measurement->maximum_extension_m,
            measurement->maximum_force_n,
            measurement->total_energy_j,
            measurement->settled ? 1u : 0u);
    }
    {
        bool fixtures_ok = true;
        size_t case_index;
        for (case_index = 0u;
             case_index < connected_mechanics_sim_fixture_case_count();
             ++case_index) {
            const ConnectedMechanicsFixtureCase *fixture_case =
                connected_mechanics_sim_fixture_case_at(case_index);
            ConnectedMechanicsFixtureRun run;
            ConnectedMechanicsFixtureParity parity;
            const ConnectedMechanicsFixtureTickEvidence *final_tick;
            bool run_ok = connected_mechanics_sim_fixture_run_repeat(fixture_case, &run);
            final_tick = run.evidence_count > 0u
                ? &run.evidence[run.evidence_count - 1u]
                : NULL;
            fixtures_ok = fixtures_ok && run_ok;
            (void)printf(
                "CMS_K0_RESULT 1.0 case=%s fixture=%s status=%s terminal=%s "
                "ticks=%zu/%zu nodes=%zu/%zu connectors=%zu/%zu finite=%u "
                "expected=%u replay=exact:%u digest=%016" PRIx64 " "
                "time_s=%.17g energy_j=%.17g extension_m=%.17g force_n=%.17g "
                "focus_y_m=%.17g focus_vy_mps=%.17g focus_extension_m=%.17g "
                "focus_force_n=%.17g\n",
                run.case_id,
                run.fixture_id,
                connected_mechanics_sim_fixture_run_code_name(run.code),
                connected_mechanics_sim_fixture_terminal_name(run.terminal),
                run.evidence_count,
                run.evidence_capacity,
                run.node_count,
                run.node_capacity,
                run.connector_count,
                run.connector_capacity,
                run.finite ? 1u : 0u,
                run.expected_match ? 1u : 0u,
                run.exact_replay ? 1u : 0u,
                run.digest,
                final_tick != NULL ? final_tick->measurements.simulation_time_s : 0.0,
                final_tick != NULL ? final_tick->measurements.total_energy_j : 0.0,
                final_tick != NULL ? final_tick->measurements.maximum_extension_m : 0.0,
                final_tick != NULL ? final_tick->measurements.maximum_force_n : 0.0,
                final_tick != NULL
                    ? final_tick->nodes[fixture_case->expected.focus_node_index].position_y_m
                    : 0.0,
                final_tick != NULL
                    ? final_tick->nodes[fixture_case->expected.focus_node_index].velocity_y_m_per_s
                    : 0.0,
                final_tick != NULL
                    ? final_tick->constraints[fixture_case->expected.focus_connector_index].extension_m
                    : 0.0,
                    final_tick != NULL
                        ? final_tick->constraints[fixture_case->expected.focus_connector_index].spring_force_n +
                        final_tick->constraints[fixture_case->expected.focus_connector_index].damping_force_n
                    : 0.0);
            {
                bool parity_ok = connected_mechanics_sim_fixture_run_parity(
                    fixture_case, &parity);
                fixtures_ok = fixtures_ok && parity_ok;
                (void)printf(
                    "CMS_K1_RESULT 1.0 case=%s status=%s parity=%u ticks=%zu/%u "
                    "max_delta=%.17g legacy_digest=%016" PRIx64 " world_digest=%016" PRIx64 " "
                    "particles=%zu/%zu connections=%zu/%zu force_slots=%zu/%zu "
                    "rollback=legacy:%u\n",
                    parity.case_id,
                    connected_mechanics_sim_world_code_name(parity.world_diagnostics.code),
                    parity.within_frozen_tolerance ? 1u : 0u,
                    parity.compared_tick_count,
                    fixture_case->tick_count,
                    parity.maximum_absolute_delta,
                    parity.legacy_digest,
                    parity.world_digest,
                    parity.world_diagnostics.capacity.particle_count,
                    parity.world_diagnostics.capacity.particle_capacity,
                    parity.world_diagnostics.capacity.connection_count,
                    parity.world_diagnostics.capacity.connection_capacity,
                    parity.world_diagnostics.capacity.force_slot_count,
                    parity.world_diagnostics.capacity.force_slot_capacity,
                    parity.rollback_available ? 1u : 0u);
            }
        }
        if (!fixtures_ok) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                "K0/K1 deterministic fixture acceptance failed");
        }
    }
    {
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsCompiledWorld world;
        ConnectedMechanicsWorldState state;
        ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;
        ConnectedMechanicsWorldDiagnostics diagnostics;
        memset(&state, 0, sizeof(state));
        memset(&diagnostics, 0, sizeof(diagnostics));
        bool k2_ok = connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&assembly);
        if (k2_ok) {
            assembly.constraint_count = 1u;
            (void)snprintf(assembly.constraints[0].id, sizeof(assembly.constraints[0].id), "%s", "k2_pin_weight");
            assembly.constraints[0].kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;
            assembly.constraints[0].node_a_index = 1u;
            assembly.constraints[0].target_x_m = assembly.nodes[1].authored_x_m;
            assembly.constraints[0].target_y_m = assembly.nodes[1].authored_y_m;
            k2_ok = connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state, &scratch,
                &published, &diagnostics) && connected_mechanics_sim_world_step(&world, &state, &scratch,
                1.0 / 480.0, &published, &diagnostics);
        }
        (void)printf("CMS_K2_RESULT 1.0 case=k2_pinned_weight status=%s constraints=%zu/%zu "
            "iterations=%u/%u max_residual_m=%.17g solved=%zu replay=deterministic:%u\n",
            connected_mechanics_sim_world_code_name(diagnostics.code),
            diagnostics.capacity.constraint_count, diagnostics.capacity.constraint_capacity,
            state.constraint_diagnostics.executed_iterations, state.constraint_diagnostics.requested_iterations,
            state.constraint_diagnostics.maximum_residual_m, state.constraint_diagnostics.solved_count,
            k2_ok ? 1u : 0u);
        if (!k2_ok) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "K2 deterministic constraint fixture acceptance failed");
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}
