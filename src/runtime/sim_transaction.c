#include "connected_mechanics_sim/runtime/sim_transaction.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_transaction.h"
#include "connected_mechanics_sim/session/session.h"
#include "core_time.h"
#include <stdio.h>
#include <string.h>

typedef struct FrameCheckpoint {
    CoreSimLoopState loop;
    CmsCloth3dWorld cloth3d;
    uint64_t substeps;
    ConnectedMechanicsTimeDiagnostics time;
    ConnectedMechanicsComparison comparison;
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsDynamicRuntime runtime;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState world_state;
    ConnectedMechanicsWorldScratch world_scratch;
    ConnectedMechanicsWorldDiagnostics world_diagnostics;
    ConnectedMechanicsRigidWorld rigid;
    ConnectedMechanicsRigidWorldState rigid_state;
    ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
    bool mechanics_published;
    bool dynamic_published;
    bool rigid_published;
} FrameCheckpoint;

static void save_frame(const ConnectedMechanicsAppContext *c, FrameCheckpoint *s) {
    s->cloth3d=c->cloth3d_world;
    s->loop = c->sim_loop; s->substeps = c->mechanics_substeps_executed;
    s->time = c->time_diagnostics; s->comparison = c->mechanics_comparison;
    s->assembly = c->dynamic_assembly; s->runtime = c->dynamic_runtime;
    s->world = c->dynamic_world; s->world_state = c->dynamic_world_state;
    s->world_scratch = c->dynamic_world_scratch; s->world_diagnostics = c->dynamic_world_diagnostics;
    s->rigid = c->rigid_world; s->rigid_state = c->rigid_world_state;
    s->rigid_diagnostics = c->rigid_world_diagnostics;
    s->mechanics_published = c->mechanics_published; s->dynamic_published = c->dynamic_published;
    s->rigid_published = c->rigid_published;
}

static void restore_frame(ConnectedMechanicsAppContext *c, const FrameCheckpoint *s) {
    c->cloth3d_world=s->cloth3d;
    c->sim_loop = s->loop; c->mechanics_substeps_executed = s->substeps;
    c->time_diagnostics = s->time; c->mechanics_comparison = s->comparison;
    c->dynamic_assembly = s->assembly; c->dynamic_runtime = s->runtime;
    c->dynamic_world = s->world; c->dynamic_world_state = s->world_state;
    c->dynamic_world_scratch = s->world_scratch; c->dynamic_world_diagnostics = s->world_diagnostics;
    c->rigid_world = s->rigid; c->rigid_world_state = s->rigid_state;
    c->rigid_world_diagnostics = s->rigid_diagnostics;
    c->mechanics_published = s->mechanics_published; c->dynamic_published = s->dynamic_published;
    c->rigid_published = s->rigid_published;
}

const char *connected_mechanics_sim_advance_stage_name(ConnectedMechanicsAdvanceStage stage) {
    switch (stage) {
        case CONNECTED_MECHANICS_ADVANCE_NONE: return "none";
        case CONNECTED_MECHANICS_ADVANCE_CADENCE: return "cadence";
        case CONNECTED_MECHANICS_ADVANCE_PREPARE: return "prepare";
        case CONNECTED_MECHANICS_ADVANCE_SOLVE: return "solve";
        case CONNECTED_MECHANICS_ADVANCE_PUBLISH: return "publish";
        case CONNECTED_MECHANICS_ADVANCE_RECORD: return "record";
        case CONNECTED_MECHANICS_ADVANCE_TRACE: return "trace";
        default: return "unknown";
    }
}

void connected_mechanics_sim_advance_note_failure(ConnectedMechanicsAppContext *context,
    ConnectedMechanicsAdvanceStage stage, const char *message) {
    ConnectedMechanicsAdvanceDiagnostics *d = &context->advance_diagnostics;
    d->failed_stage = stage;
    d->accepted_tick = context->sim_loop.tick_index;
    d->accepted_time_seconds = context->sim_loop.simulation_time_seconds;
    d->published_cloth_step = context->cloth3d_active ? context->cloth3d_world.steps : context->scalable_cloth_active ? context->scalable_cloth_world.step_count : 0u;
    (void)snprintf(d->message, sizeof(d->message), "%s", message != NULL ? message : "frame rejected");
    /* A fault pause retains the restored backlog. Ordinary operator Pause
     * still uses core_sim's existing accumulator-clearing policy. */
    context->sim_loop.paused = true;
    context->sim_loop.single_step_requested = false;
}

static ConnectedMechanicsAdvanceStage failed_stage(uint32_t pass_id) {
    switch (pass_id) {
        case CONNECTED_MECHANICS_SIM_PASS_PREPARE: return CONNECTED_MECHANICS_ADVANCE_PREPARE;
        case CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS: return CONNECTED_MECHANICS_ADVANCE_SOLVE;
        case CONNECTED_MECHANICS_SIM_PASS_PUBLISH: return CONNECTED_MECHANICS_ADVANCE_PUBLISH;
        default: return CONNECTED_MECHANICS_ADVANCE_CADENCE;
    }
}

bool connected_mechanics_sim_frame_advance(ConnectedMechanicsAppContext *context,
    double frame_dt_seconds, const CoreSimPassOrder *pass_order) {
    FrameCheckpoint before;
    CoreSimFrameRequest request = {frame_dt_seconds, context, pass_order};
    ConnectedMechanicsAdvanceStage stage;
    char message[128];
    uint64_t rejected;
    if (context == NULL) return false;
    uint64_t cost_start = core_time_now_ns();
    rejected = context->advance_diagnostics.rejected_frame_count;
    memset(&context->advance_diagnostics, 0, sizeof(context->advance_diagnostics));
    context->advance_diagnostics.rejected_frame_count = rejected;
    /* A selected source becomes an accepted reset world before the frame.
     * In-frame prepare must not replace this allocation. */
    if ((context->world2d_owner&&!cms_world2d_frame_begin(context->world2d_owner)) ||
        (!context->world2d_owner&&!connected_mechanics_sim_scalable_cloth_session_sync(context)) ||
        (context->scalable_cloth_active && !connected_mechanics_sim_scalable_checkpoint_save(
            context->scalable_cloth_world.frame_checkpoint, &context->scalable_cloth_world))) {
        context->last_sim_outcome = core_sim_frame_outcome_make_invalid(CORE_SIM_STATUS_PASS_FAILED,
            "source preparation failed");
        context->last_sim_outcome.frame_index = context->sim_loop.frame_index;
        context->last_sim_outcome.accumulator_remaining_seconds = context->sim_loop.accumulator_seconds;
        context->last_sim_outcome.render_requested = true;
        context->last_sim_outcome.reason_bits = CORE_SIM_FRAME_REASON_PASS_FAILED | CORE_SIM_FRAME_REASON_RENDER_REQUESTED;
        context->advance_diagnostics.rejected_frame_count += 1u;
        connected_mechanics_sim_advance_note_failure(context, CONNECTED_MECHANICS_ADVANCE_PREPARE,
            "source preparation failed");
        return false;
    }
    save_frame(context, &before);
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_CHECKPOINT, cost_start);
    cost_start = core_time_now_ns();
    context->pass_trace_count = 0u;
    context->last_sim_outcome = core_sim_loop_advance(&context->sim_loop, &request);
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_SOLVE, cost_start);
    cost_start = core_time_now_ns();
    stage = failed_stage(context->last_sim_outcome.failed_pass_id);
    (void)snprintf(message, sizeof(message), "%s", context->last_sim_outcome.message != NULL
        ? context->last_sim_outcome.message : "simulation frame rejected");
    if (context->last_sim_outcome.status == CORE_SIM_STATUS_OK &&
        context->last_sim_outcome.ticks_executed > 0u &&
        !connected_mechanics_sim_scalable_cloth_session_publish(context)) {
        stage = CONNECTED_MECHANICS_ADVANCE_PUBLISH;
        context->last_sim_outcome.status = CORE_SIM_STATUS_PASS_FAILED;
        context->last_sim_outcome.failed_pass_id = CONNECTED_MECHANICS_SIM_PASS_PUBLISH;
        context->last_sim_outcome.failed_pass_name = "publish";
        (void)snprintf(message, sizeof(message), "cloth snapshot publication rejected");
    }
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_PUBLICATION, cost_start);
    context->advance_diagnostics.attempted_ticks_completed = context->last_sim_outcome.ticks_executed;
    context->advance_diagnostics.attempted_passes_completed = context->last_sim_outcome.passes_executed;
    context->advance_diagnostics.attempted_substeps_completed = context->mechanics_substeps_executed - before.substeps;
    if (context->last_sim_outcome.status != CORE_SIM_STATUS_OK) {
        if(context->world2d_owner)(void)cms_world2d_frame_rollback(context->world2d_owner);
        restore_frame(context, &before);
        if (context->scalable_cloth_active) {
            (void)connected_mechanics_sim_scalable_checkpoint_restore(
                context->scalable_cloth_world.frame_checkpoint, &context->scalable_cloth_world);
        }
        context->advance_diagnostics.rejected_frame_count += 1u;
        connected_mechanics_sim_advance_note_failure(context, stage, message);
        /* The outcome reports accepted work. Attempt prefix counters live in
         * advance_diagnostics and must never count toward an offline horizon. */
        context->last_sim_outcome.frame_index = context->sim_loop.frame_index;
        context->last_sim_outcome.ticks_executed = 0u;
        context->last_sim_outcome.passes_executed = 0u;
        context->last_sim_outcome.simulation_time_advanced_seconds = 0.0;
        context->last_sim_outcome.accumulator_remaining_seconds = context->sim_loop.accumulator_seconds;
        context->last_sim_outcome.max_tick_clamp_hit = false;
        context->last_sim_outcome.single_step_consumed = false;
        context->last_sim_outcome.render_requested = true;
        context->last_sim_outcome.reason_bits = CORE_SIM_FRAME_REASON_PASS_FAILED | CORE_SIM_FRAME_REASON_RENDER_REQUESTED;
        context->last_sim_outcome.message = context->advance_diagnostics.message;
        return false;
    }
    if(context->world2d_owner)(void)cms_world2d_frame_commit(context->world2d_owner);
    if (context->last_sim_outcome.ticks_executed > 0u) connected_mechanics_sim_session_note_accepted(context);
    context->advance_diagnostics.accepted_tick = context->sim_loop.tick_index;
    context->advance_diagnostics.accepted_time_seconds = context->sim_loop.simulation_time_seconds;
    context->advance_diagnostics.published_cloth_step = context->cloth3d_active ? context->cloth3d_world.steps : context->scalable_cloth_active ? context->scalable_cloth_world.step_count : 0u;
    return true;
}
