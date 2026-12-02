#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_COMMANDS_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_COMMANDS_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_command_initialize(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_command_enqueue(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsCommandKind kind,
    ConnectedMechanicsCommandPayload payload);
bool connected_mechanics_sim_command_enqueue_current_revision(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsCommandKind kind);
bool connected_mechanics_sim_command_drain(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_command_note_applied(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_command_note_saved(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_command_record_frame_failure(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsFrameStage stage,
    const char *message);
const char *connected_mechanics_sim_command_run_state_name(
    ConnectedMechanicsRunState state);
const char *connected_mechanics_sim_command_frame_stage_name(
    ConnectedMechanicsFrameStage stage);

#endif
