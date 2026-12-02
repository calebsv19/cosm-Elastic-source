#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/runtime/sim_transaction.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/diagnostics/diagnostics.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"

#include "core_sim_trace.h"

#include "connected_mechanics_sim/session/session.h"
#include <stdio.h>
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include <string.h>

#define CONNECTED_MECHANICS_FIXED_DT_SECONDS \
    (1.0 / (double)CONNECTED_MECHANICS_FIXED_TICKS_PER_SECOND)
#define CONNECTED_MECHANICS_MAX_TICKS_PER_FRAME 8u
#define CONNECTED_MECHANICS_SUBSTEPS_PER_TICK \
    CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_SUBSTEPS_PER_TICK
#define CONNECTED_MECHANICS_TRACE_SAMPLE_CAPACITY 256u
#define CONNECTED_MECHANICS_TRACE_MARKER_CAPACITY 128u

static ConnectedMechanicsResult runtime_failure(
    ConnectedMechanicsLifecycleStage stage,
    const char *message) {
    return connected_mechanics_sim_result_error(
        CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
        stage,
        message);
}

static bool initialize_trace(ConnectedMechanicsAppContext *context) {
    CoreTraceConfig config = {
        CONNECTED_MECHANICS_TRACE_SAMPLE_CAPACITY,
        CONNECTED_MECHANICS_TRACE_MARKER_CAPACITY
    };
    CoreResult result = core_trace_session_init(&context->sim_trace, &config);
    context->trace_initialized = result.code == CORE_OK;
    context->trace_finalized = false;
    return context->trace_initialized;
}

ConnectedMechanicsResult connected_mechanics_sim_control_initialize(
    ConnectedMechanicsAppContext *context) {
    CoreSimStepPolicy policy;

    if (context == NULL) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "null runtime-control context");
    }
    core_sim_step_policy_defaults(&policy);
    policy.fixed_dt_seconds = CONNECTED_MECHANICS_FIXED_DT_SECONDS;
    policy.max_ticks_per_frame = CONNECTED_MECHANICS_MAX_TICKS_PER_FRAME;
    policy.drop_excess_accumulator_on_clamp = false;
    if (!core_sim_loop_init(&context->sim_loop, &policy)) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "core_sim loop initialization failed");
    }
    if (!initialize_trace(context)) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "core trace initialization failed");
    }
    context->mechanics_substeps_per_tick =
        CONNECTED_MECHANICS_SUBSTEPS_PER_TICK;
    if (!connected_mechanics_sim_dynamic_assembly_validate(
            &context->dynamic_assembly) &&
        !connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
            &context->dynamic_assembly)) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "default dynamic assembly initialization failed");
    }
    if ((context->project_session.document.active_system ==
            CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH &&
         (!connected_mechanics_sim_scalable_cloth_session_sync(context) ||
          !connected_mechanics_sim_scalable_cloth_world_reset(&context->scalable_cloth_world) ||
          !connected_mechanics_sim_scalable_cloth_session_publish(context))) ||
        (context->project_session.document.active_system ==
             CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL && (!context->rigid_published || connected_mechanics_sim_coupling_active(context)) &&
         !connected_mechanics_sim_world_runtime_reset(
            &context->dynamic_assembly,
            &context->dynamic_world,
            &context->dynamic_world_state,
            &context->dynamic_world_scratch,
            &context->dynamic_runtime,
            &context->dynamic_world_diagnostics)) ||
        (context->project_session.document.active_system ==
             CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL && context->rigid_published &&
         (!connected_mechanics_sim_rigid_world_reset(
            &context->rigid_world, &context->rigid_world_state, &context->rigid_world_diagnostics) ||
            (!connected_mechanics_sim_coupling_active(context) && !connected_mechanics_sim_rigid_sync_visual_proxy(context->dynamic_assembly.fixture_id,
                &context->rigid_world, &context->rigid_world_state, &context->dynamic_assembly,
                &context->dynamic_runtime))))) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "dynamic runtime initialization failed");
    }
    context->cloth3d_active=context->project_session.document.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D;
    if(context->cloth3d_active && (!context->project_session.document.cloth3d_source_present ||
        !cms_c3_compile(&context->project_session.document.cloth3d_source,&context->cloth3d_world)))
        return runtime_failure(CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,"3D cloth source compilation rejected");
    if(context->cloth3d_active)context->rigid_published=false;
    context->dynamic_published = true;
    if (!connected_mechanics_sim_command_initialize(context)) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "runtime command queue initialization failed");
    }
    context->mechanics_substeps_executed = 0U;
    context->pass_trace_count = 0U;
    memset(&context->time_diagnostics, 0, sizeof(context->time_diagnostics));
    memset(&context->advance_diagnostics, 0, sizeof(context->advance_diagnostics));
    context->time_diagnostics.backlog_preserved_on_clamp = true;
    context->sim_initialized = true;
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT);
}

void connected_mechanics_sim_control_play(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->sim_initialized) {
        core_sim_loop_set_paused(&context->sim_loop, false);
    }
}

void connected_mechanics_sim_control_pause(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->sim_initialized) {
        core_sim_loop_set_paused(&context->sim_loop, true);
    }
}

void connected_mechanics_sim_control_request_single_step(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->sim_initialized) {
        core_sim_loop_set_paused(&context->sim_loop, true);
        core_sim_loop_request_single_step(&context->sim_loop);
    }
}

ConnectedMechanicsResult connected_mechanics_sim_control_reset(
    ConnectedMechanicsAppContext *context) {
    if(context&&context->live3d)return cms_live3d_reset(context)?connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP):runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP,"Live3D Reset refused; state retained");
    return connected_mechanics_sim_session_reset_runtime(context);
}

static void note_time_outcome(
    ConnectedMechanicsAppContext *context,
    const CoreSimFrameOutcome *outcome) {
    double fixed_dt;
    if (context == NULL || outcome == NULL) return;
    fixed_dt = context->sim_loop.policy.fixed_dt_seconds;
    context->time_diagnostics.backlog_seconds =
        outcome->accumulator_remaining_seconds;
    context->time_diagnostics.backlog_whole_ticks = fixed_dt > 0.0
        ? (uint64_t)(outcome->accumulator_remaining_seconds / fixed_dt + 1e-9)
        : 0u;
    if (context->time_diagnostics.backlog_seconds >
        context->time_diagnostics.maximum_backlog_seconds) {
        context->time_diagnostics.maximum_backlog_seconds =
            context->time_diagnostics.backlog_seconds;
    }
    if (outcome->max_tick_clamp_hit) {
        context->time_diagnostics.clamp_count += UINT64_C(1);
    }
}

static ConnectedMechanicsResult control_advance_internal(
    ConnectedMechanicsAppContext *context,
    double frame_dt_seconds,
    bool emit_trace) {
    CoreSimFrameRequest request;
    CoreResult trace_result;
    char failure_message[128];

    if (context == NULL || !context->sim_initialized ||
        !context->trace_initialized) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "runtime control is not initialized");
    }
    request.frame_dt_seconds = frame_dt_seconds;
    request.user_context = context;
    request.pass_order = connected_mechanics_sim_pass_order();
    if (!connected_mechanics_sim_frame_advance(context, frame_dt_seconds, request.pass_order)) {
        (void)snprintf(failure_message, sizeof(failure_message),
            "%s rejected; tick %llu t %.6g s retained: %.40s",
            connected_mechanics_sim_advance_stage_name(context->advance_diagnostics.failed_stage),
            (unsigned long long)context->sim_loop.tick_index,
            context->sim_loop.simulation_time_seconds, context->advance_diagnostics.message);
        if(context->world2d_owner) (void)snprintf(failure_message,sizeof(failure_message),"%s",context->advance_diagnostics.message);
        if (context->advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_SOLVE) {
            context->dynamic_runtime.code = CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE;
            (void)snprintf(context->dynamic_runtime.message, sizeof(context->dynamic_runtime.message), "%s", failure_message);
        }
        connected_mechanics_sim_command_record_frame_failure(context, CONNECTED_MECHANICS_FRAME_STAGE_UPDATE, failure_message);
        (void)fprintf(stderr, "CMS_ADVANCE_FAILURE 1.0 stage=%s accepted_tick=%llu accepted_time=%.17g attempted_ticks=%u attempted_substeps=%llu published_cloth_step=%llu message=%s\n",
            connected_mechanics_sim_advance_stage_name(context->advance_diagnostics.failed_stage),
            (unsigned long long)context->advance_diagnostics.accepted_tick, context->advance_diagnostics.accepted_time_seconds,
            context->advance_diagnostics.attempted_ticks_completed,
            (unsigned long long)context->advance_diagnostics.attempted_substeps_completed,
            (unsigned long long)context->advance_diagnostics.published_cloth_step, context->advance_diagnostics.message);
        return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP, context->command_system.message);
    }
    note_time_outcome(context, &context->last_sim_outcome);
    if (!core_sim_frame_record_from_outcome(
            &context->last_sim_record,
            &context->sim_loop,
            &request,
            &context->last_sim_outcome)) {
        connected_mechanics_sim_advance_note_failure(context, CONNECTED_MECHANICS_ADVANCE_RECORD,
            "frame record derivation failed; physics frame accepted");
        connected_mechanics_sim_command_record_frame_failure(context, CONNECTED_MECHANICS_FRAME_STAGE_UPDATE,
            context->advance_diagnostics.message);
        return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP, context->advance_diagnostics.message);
    }
    if (emit_trace) {
        trace_result = core_sim_trace_emit_frame_record(
            &context->sim_trace,
            &context->last_sim_record,
            NULL);
        if (trace_result.code != CORE_OK) {
            connected_mechanics_sim_advance_note_failure(context, CONNECTED_MECHANICS_ADVANCE_TRACE, trace_result.message);
            connected_mechanics_sim_command_record_frame_failure(context, CONNECTED_MECHANICS_FRAME_STAGE_UPDATE,
                context->advance_diagnostics.message);
            return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP, context->advance_diagnostics.message);
        }
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}

ConnectedMechanicsResult connected_mechanics_sim_control_advance(
    ConnectedMechanicsAppContext *context,
    double frame_dt_seconds) {
    if(context && context->review.active) {
        cms_review_advance(context,frame_dt_seconds);
        return connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);
    }
    if(context&&context->live3d){cms_live3d_advance(context);return connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);}
    return control_advance_internal(context, frame_dt_seconds, true);
}

ConnectedMechanicsResult connected_mechanics_sim_control_run_offline_horizon(
    ConnectedMechanicsAppContext *context,
    uint64_t requested_ticks,
    ConnectedMechanicsOfflineHorizonReceipt *receipt) {
    ConnectedMechanicsOfflineHorizonReceipt candidate;
    ConnectedMechanicsResult result;
    uint64_t index;
    if (receipt != NULL) memset(receipt, 0, sizeof(*receipt));
    if (context == NULL || receipt == NULL || !context->sim_initialized ||
        !context->trace_initialized || requested_ticks == 0u ||
        requested_ticks > CONNECTED_MECHANICS_MAX_OFFLINE_HORIZON_TICKS) {
        return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "invalid bounded offline horizon request");
    }
    if (!context->sim_loop.paused || context->sim_loop.accumulator_seconds != 0.0) {
        return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "offline horizon requires paused zero-backlog state");
    }
    memset(&candidate, 0, sizeof(candidate));
    candidate.start_tick = context->sim_loop.tick_index;
    candidate.requested_ticks = requested_ticks;
    candidate.fixed_dt_seconds = context->sim_loop.policy.fixed_dt_seconds;
    candidate.requested_physical_time_seconds =
        (double)requested_ticks * candidate.fixed_dt_seconds;
    for (index = 0u; index < requested_ticks; ++index) {
        core_sim_loop_request_single_step(&context->sim_loop);
        result = control_advance_internal(context, 0.0, false);
        if (!connected_mechanics_sim_result_is_ok(result)) {
            candidate.end_tick = context->sim_loop.tick_index;
            candidate.executed_ticks = candidate.end_tick - candidate.start_tick;
            candidate.simulation_time_advanced_seconds =
                (double)candidate.executed_ticks * candidate.fixed_dt_seconds;
            candidate.final_state_digest = context->scalable_cloth_active
                ? connected_mechanics_sim_scalable_cloth_world_state_digest(&context->scalable_cloth_world) : 0u;
            context->time_diagnostics.offline_run_count += UINT64_C(1);
            context->time_diagnostics.last_offline_requested_ticks = requested_ticks;
            context->time_diagnostics.last_offline_executed_ticks = candidate.executed_ticks;
            context->time_diagnostics.last_offline_horizon_seconds = candidate.requested_physical_time_seconds;
            context->time_diagnostics.last_offline_exact = false;
            *receipt = candidate;
            return result;
        }
    }
    candidate.end_tick = context->sim_loop.tick_index;
    candidate.executed_ticks = candidate.end_tick - candidate.start_tick;
    candidate.simulation_time_advanced_seconds =
        (double)candidate.executed_ticks * candidate.fixed_dt_seconds;
    candidate.final_state_digest = context->scalable_cloth_active
        ? connected_mechanics_sim_scalable_cloth_world_state_digest(
            &context->scalable_cloth_world)
        : 0u;
    candidate.exact = candidate.executed_ticks == candidate.requested_ticks &&
        candidate.end_tick == candidate.start_tick + candidate.requested_ticks &&
        context->sim_loop.paused && context->sim_loop.accumulator_seconds == 0.0;
    context->time_diagnostics.offline_run_count += UINT64_C(1);
    context->time_diagnostics.last_offline_requested_ticks = requested_ticks;
    context->time_diagnostics.last_offline_executed_ticks = candidate.executed_ticks;
    context->time_diagnostics.last_offline_horizon_seconds =
        candidate.requested_physical_time_seconds;
    context->time_diagnostics.last_offline_exact = candidate.exact;
    *receipt = candidate;
    if (!candidate.exact) {
        return runtime_failure(CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "offline horizon did not execute its exact tick count");
    }
    return connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}

ConnectedMechanicsResult connected_mechanics_sim_control_shutdown(
    ConnectedMechanicsAppContext *context) {
    const CoreTraceStats *stats;
    CoreResult result;
    ConnectedMechanicsResult export_result =
        connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_SHUTDOWN);

    if (context == NULL) {
        return runtime_failure(
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            "null runtime-control context");
    }
    cms_live3d_close(context);
    cms_world2d_session_shutdown(context);
    if (!context->sim_initialized) {
        return connected_mechanics_sim_result_ok(
            CONNECTED_MECHANICS_STAGE_SHUTDOWN);
    }
    if (context->trace_initialized) {
        result = core_trace_finalize(&context->sim_trace);
        if (result.code != CORE_OK) {
            return runtime_failure(
                CONNECTED_MECHANICS_STAGE_SHUTDOWN,
                result.message);
        }
        stats = core_trace_stats(&context->sim_trace);
        if (stats != NULL) {
            context->finalized_trace_samples = stats->samples_emitted;
            context->finalized_trace_markers = stats->markers_emitted;
        }
        context->trace_finalized = true;
        export_result =
            connected_mechanics_sim_diagnostics_export_trace(context);
        core_trace_session_reset(&context->sim_trace);
        context->trace_initialized = false;
    }
    context->sim_initialized = false;
    if (!connected_mechanics_sim_result_is_ok(export_result)) {
        return export_result;
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SHUTDOWN);
}
