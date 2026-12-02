#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/diagnostics/session_log.h"
#include "connected_mechanics_sim/runtime/commands.h"

#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/workspace/workspace.h"

#include <stdio.h>
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/control/control.h"

static void set_message(
    ConnectedMechanicsCommandSystem *system,
    ConnectedMechanicsCommandResultCode result,
    const char *message) {
    if (system == NULL) return;
    system->last_result = result;
    (void)snprintf(
        system->message,
        sizeof(system->message),
        "%s",
        message == NULL ? "command result unavailable" : message);
}

static bool revision_matches(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsCommand *command) {
    if (command->kind == CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS) {
        return true;
    }
    if (command->guard_run && (command->expected_session_id != context->session.session_id ||
        command->expected_run_id != context->session.run_id)) return false;
    return command->payload.expected_applied_revision ==
        context->command_system.applied_revision;
}

static bool save_applied_project(ConnectedMechanicsAppContext *context) {
    if(context->live3d){if(context->project_session.current_path[0])return connected_mechanics_sim_project_save_selected(context,context->project_session.current_path);connected_mechanics_sim_project_save_dialog(context);return !context->project_session.dirty;}
    if(context->world2d_owner)return false;
    ConnectedMechanicsProjectResult result;
    if (context->project_session.current_path[0] == '\0') {
        char path[CONNECTED_MECHANICS_PATH_CAPACITY];
        int written = snprintf(
            path,
            sizeof(path),
            "%s/%s",
            context->project_session.project_root,
            "untitled.cms");
        if (written < 0 || (size_t)written >= sizeof(path)) return false;
        result = connected_mechanics_sim_project_save_as(
            &context->project_session, path);
    } else {
        result = connected_mechanics_sim_project_save(&context->project_session);
    }
    if (result.code != CONNECTED_MECHANICS_PROJECT_OK) return false;
    connected_mechanics_sim_command_note_saved(context);
    return true;
}

bool connected_mechanics_sim_command_initialize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsCommandSystem *system;
    if (context == NULL) return false;
    system = &context->command_system;
    if (!core_queue_ring_init_ex(
            &system->queue,
            system->queue_backing,
            CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY,
            CORE_QUEUE_OVERFLOW_REJECT)) {
        return false;
    }
    connected_mechanics_sim_session_initialize(context);
    if (!system->initialized) {
    system->next_sequence = 1u;
    system->applied_revision = 1u;
    system->saved_revision = 0u;
    system->running_revision = 0u;
    system->rejected_count = 0u;
    }
    system->run_state = CONNECTED_MECHANICS_RUN_PAUSED;
    system->frame_stage = CONNECTED_MECHANICS_FRAME_STAGE_NONE;
    system->initialized = true;
    set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_NONE, "ready");
    return true;
}

bool connected_mechanics_sim_command_enqueue(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsCommandKind kind,
    ConnectedMechanicsCommandPayload payload) {
    ConnectedMechanicsCommandSystem *system;
    ConnectedMechanicsCommand *slot;
    size_t slot_index;
    if (context == NULL || !context->command_system.initialized) return false;
    system = &context->command_system;
    /* Do not write into the fixed command backing store until the ring has
     * accepted capacity for it.  With reject-on-full, writing first would
     * overwrite an older queued payload even though the new command is
     * rejected. */
    if (core_queue_ring_size(&system->queue) >=
        CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY) {
        set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_QUEUE_FULL,
                    "command queue is full");
        return false;
    }
    slot_index = (size_t)(system->next_sequence %
        CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY);
    slot = &system->commands[slot_index];
    slot->guard_run = false;
    slot->kind = kind;
    slot->payload = payload;
    slot->sequence = system->next_sequence++;
    if (!core_queue_ring_push(&system->queue, slot)) {
        set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_QUEUE_FULL,
                    "command queue is full");
        return false;
    }
    return true;
}

bool connected_mechanics_sim_command_enqueue_current_revision(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsCommandKind kind) {
    ConnectedMechanicsCommandPayload payload;
    if (context == NULL) return false;
    payload.expected_applied_revision = context->command_system.applied_revision;
    if (!connected_mechanics_sim_command_enqueue(context, kind, payload)) return false;
    ConnectedMechanicsCommand *slot = &context->command_system.commands[
        (context->command_system.next_sequence - 1u) % CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY];
    slot->guard_run = true; slot->expected_session_id = context->session.session_id;
    slot->expected_run_id = context->session.run_id;
    return true;
}

void connected_mechanics_sim_command_note_applied(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsCommandSystem *system;
    if (context == NULL || !context->command_system.initialized) return;
    system = &context->command_system;
    connected_mechanics_sim_control_pause(context);
    system->applied_revision += 1u;
    connected_mechanics_sim_session_note_source(context);
    system->running_revision = 0u;
    system->run_state = CONNECTED_MECHANICS_RUN_PAUSED;
    system->frame_stage = CONNECTED_MECHANICS_FRAME_STAGE_NONE;
}

void connected_mechanics_sim_command_note_saved(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->command_system.initialized) return;
    context->command_system.saved_revision =
        context->command_system.applied_revision;
}

static bool execute_command(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsCommand *command) {
    ConnectedMechanicsCommandSystem *system = &context->command_system;
    if (!revision_matches(context, command)) {
        system->rejected_count += 1u;
        set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                    "command targets a stale applied scene revision");
        return true;
    }
    if (system->run_state == CONNECTED_MECHANICS_RUN_FAULTED &&
        command->kind != CONNECTED_MECHANICS_COMMAND_RESET &&
        command->kind != CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS) {
        system->rejected_count += 1u;
        set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                    "reset is required after a frame failure");
        return true;
    }
    if(cms_control_busy(context) && command->kind!=CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS) {
        cms_control_cancel_ui(context);
        if(command->kind==CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE) {
            set_message(system,CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,"agent job stopped at an accepted boundary");
            return true;
        }
    }
    switch (command->kind) {
        case CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE:
        case CONNECTED_MECHANICS_COMMAND_STEP:
        case CONNECTED_MECHANICS_COMMAND_RESET: {
            ConnectedMechanicsSessionOperation op = command->kind == CONNECTED_MECHANICS_COMMAND_RESET ? CMS_SESSION_RESET :
                command->kind == CONNECTED_MECHANICS_COMMAND_STEP ? CMS_SESSION_STEP :
                context->sim_loop.paused ? CMS_SESSION_PLAY : CMS_SESSION_PAUSE;
            ConnectedMechanicsSessionRequest request = {op, connected_mechanics_sim_session_identity(context), 0, NULL};
            ConnectedMechanicsSessionReceipt receipt = connected_mechanics_sim_session_execute(context, &request);
            if (receipt.code != CMS_SESSION_OK) {
                system->rejected_count++;
                if (system->run_state != CONNECTED_MECHANICS_RUN_FAULTED)
                    set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED, receipt.message);
            } else set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                op == CMS_SESSION_PLAY ? "running applied scene" : op == CMS_SESSION_PAUSE ? "run paused" :
                op == CMS_SESSION_RESET ? "applied scene reset" : "applied scene advanced one tick");
            return true;
        }
        case CONNECTED_MECHANICS_COMMAND_BEGIN_EDIT:
            if (!connected_mechanics_sim_workspace_begin_dynamic_edit(context)) {
                system->rejected_count += 1u;
                set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                            "Edit requires a paused applied scene");
                return true;
            }
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                        "draft opened from applied scene");
            return true;
        case CONNECTED_MECHANICS_COMMAND_APPLY_DRAFT: {
            if(cms_control_world_candidate_pending(context)){
                bool applied=cms_control_world_candidate_action(context,true);
                if(!applied)system->rejected_count++;
                set_message(system,applied?CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED:CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                    applied?"agent world variation applied paused at tick zero":"Agent Apply needs current validated candidate and paused scene");
                return true;
            }
            ConnectedMechanicsSessionRequest apply = {CMS_SESSION_APPLY_DRAFT,
                connected_mechanics_sim_session_identity(context), 0, NULL};
            if (connected_mechanics_sim_session_execute(context, &apply).code != CMS_SESSION_OK) {
                system->rejected_count += 1u;
                set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                            "draft Apply validation failed");
                return true;
            }
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                        "draft applied as a new scene revision");
            return true;
        }
        case CONNECTED_MECHANICS_COMMAND_REVERT_DRAFT:
            if(cms_control_world_candidate_pending(context)){
                (void)cms_control_world_candidate_action(context,false);
                set_message(system,CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,"agent world candidate discarded; accepted scene retained");
                return true;
            }
            if (!connected_mechanics_sim_workspace_revert_dynamic_draft(context)) {
                system->rejected_count += 1u;
                set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                            "draft Revert validation failed");
                return true;
            }
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                        "draft reverted to applied scene");
            return true;
        case CONNECTED_MECHANICS_COMMAND_SAVE_APPLIED:
            if (!save_applied_project(context)) {
                system->rejected_count += 1u;
                set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                            "Save failed for the applied scene");
                return true;
            }
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                        "applied scene saved");
            return true;
        case CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS:
            context->workspace.diagnostics_overlay_mode =
                (ConnectedMechanicsDiagnosticsOverlayMode)(
                    (context->workspace.diagnostics_overlay_mode + 1u) %
                    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MODE_COUNT);
            context->workspace.diagnostics_visible =
                context->workspace.diagnostics_overlay_mode !=
                CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_OFF;
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED,
                        "diagnostic overlay mode changed");
            return true;
        default:
            system->rejected_count += 1u;
            set_message(system, CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
                        "unknown command");
            return true;
    }
}

bool connected_mechanics_sim_command_drain(
    ConnectedMechanicsAppContext *context) {
    void *item;
    if (context == NULL || !context->command_system.initialized) return false;
    while (core_queue_ring_pop(&context->command_system.queue, &item)) {
        ConnectedMechanicsCommand command;
        if (item == NULL) return false;
        command = *(const ConnectedMechanicsCommand *)item;
        if (!execute_command(context, &command)) return false;
    }
    return true;
}

void connected_mechanics_sim_command_record_frame_failure(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsFrameStage stage,
    const char *message) {
    if (context == NULL || !context->command_system.initialized) return;
    /* Faulting preserves the accepted accumulator; operator Pause may clear
     * it, but a rejected frame must not silently consume retained backlog. */
    double backlog = context->sim_loop.accumulator_seconds;
    connected_mechanics_sim_control_pause(context);
    context->sim_loop.accumulator_seconds = backlog;
    context->sim_loop.single_step_requested = false;
    if (context->command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED)
        (void)snprintf(context->session.fault, sizeof(context->session.fault), "%s",
            context->advance_diagnostics.failed_stage != CONNECTED_MECHANICS_ADVANCE_NONE ?
            context->advance_diagnostics.message : message);
    context->command_system.run_state = CONNECTED_MECHANICS_RUN_FAULTED;
    context->command_system.frame_stage = stage;
    context->workspace.diagnostics_visible = true;
    context->workspace.diagnostics_overlay_mode =
        CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_SOLVER;
    set_message(
        &context->command_system,
        CONNECTED_MECHANICS_COMMAND_RESULT_FRAME_FAILURE,
        message);
    connected_mechanics_sim_session_log(context,"recoverable_fault",context->command_system.message,(int)stage);
}

const char *connected_mechanics_sim_command_run_state_name(
    ConnectedMechanicsRunState state) {
    switch (state) {
        case CONNECTED_MECHANICS_RUN_PAUSED: return "Paused";
        case CONNECTED_MECHANICS_RUN_RUNNING: return "Running";
        case CONNECTED_MECHANICS_RUN_FAULTED: return "Faulted";
        default: return "Unknown";
    }
}

const char *connected_mechanics_sim_command_frame_stage_name(
    ConnectedMechanicsFrameStage stage) {
    switch (stage) {
        case CONNECTED_MECHANICS_FRAME_STAGE_UPDATE: return "Update";
        case CONNECTED_MECHANICS_FRAME_STAGE_DERIVE: return "Derive";
        case CONNECTED_MECHANICS_FRAME_STAGE_SUBMIT: return "Submit";
        case CONNECTED_MECHANICS_FRAME_STAGE_NONE: return "None";
        default: return "Unknown";
    }
}
