#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_COMMAND_TYPES_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_COMMAND_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "core_queue.h"

#define CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY 8u
#define CONNECTED_MECHANICS_COMMAND_MESSAGE_CAPACITY 128u

typedef enum ConnectedMechanicsCommandKind {
    CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE = 0,
    CONNECTED_MECHANICS_COMMAND_STEP = 1,
    CONNECTED_MECHANICS_COMMAND_RESET = 2,
    CONNECTED_MECHANICS_COMMAND_BEGIN_EDIT = 3,
    CONNECTED_MECHANICS_COMMAND_APPLY_DRAFT = 4,
    CONNECTED_MECHANICS_COMMAND_REVERT_DRAFT = 5,
    CONNECTED_MECHANICS_COMMAND_SAVE_APPLIED = 6,
    CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS = 7
} ConnectedMechanicsCommandKind;

typedef enum ConnectedMechanicsCommandResultCode {
    CONNECTED_MECHANICS_COMMAND_RESULT_NONE = 0,
    CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED = 1,
    CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED = 2,
    CONNECTED_MECHANICS_COMMAND_RESULT_QUEUE_FULL = 3,
    CONNECTED_MECHANICS_COMMAND_RESULT_FRAME_FAILURE = 4
} ConnectedMechanicsCommandResultCode;

typedef enum ConnectedMechanicsRunState {
    CONNECTED_MECHANICS_RUN_PAUSED = 0,
    CONNECTED_MECHANICS_RUN_RUNNING = 1,
    CONNECTED_MECHANICS_RUN_FAULTED = 2
} ConnectedMechanicsRunState;

typedef enum ConnectedMechanicsFrameStage {
    CONNECTED_MECHANICS_FRAME_STAGE_NONE = 0,
    CONNECTED_MECHANICS_FRAME_STAGE_UPDATE = 1,
    CONNECTED_MECHANICS_FRAME_STAGE_DERIVE = 2,
    CONNECTED_MECHANICS_FRAME_STAGE_SUBMIT = 3
} ConnectedMechanicsFrameStage;

typedef struct ConnectedMechanicsCommandPayload {
    uint64_t expected_applied_revision;
} ConnectedMechanicsCommandPayload;

typedef struct ConnectedMechanicsCommand {
    ConnectedMechanicsCommandKind kind;
    ConnectedMechanicsCommandPayload payload;
    uint64_t sequence;
    uint64_t expected_session_id, expected_run_id;
    bool guard_run;
} ConnectedMechanicsCommand;

typedef struct ConnectedMechanicsCommandSystem {
    ConnectedMechanicsCommand commands[CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY];
    void *queue_backing[CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY];
    CoreQueueRing queue;
    uint64_t next_sequence;
    uint64_t applied_revision;
    uint64_t saved_revision;
    uint64_t running_revision;
    uint64_t rejected_count;
    ConnectedMechanicsRunState run_state;
    ConnectedMechanicsCommandResultCode last_result;
    ConnectedMechanicsFrameStage frame_stage;
    char message[CONNECTED_MECHANICS_COMMAND_MESSAGE_CAPACITY];
    bool initialized;
} ConnectedMechanicsCommandSystem;

#endif
