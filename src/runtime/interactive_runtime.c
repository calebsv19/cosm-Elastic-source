#include "connected_mechanics_sim/runtime/runtime.h"

#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/runtime/interactive_input.h"
#include "connected_mechanics_sim/runtime/runtime_policy.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include <SDL2/SDL.h>
#include <SDL2/SDL_vulkan.h>

#include "connected_mechanics_sim/session/session.h"
#include "core_time.h"
#include "connected_mechanics_sim/control/control.h"
#include <math.h>
#include <stdio.h>

static bool draw_interactive_frame(
    ConnectedMechanicsAppContext *context) {
    if (!cms_window_refresh(context)) return false;
    int width = context->interactive_window.native.logical_width;
    int height = context->interactive_window.native.logical_height;
    uint64_t cost_start = core_time_now_ns();
    if (!connected_mechanics_sim_render_update(
            context, (uint32_t)width, (uint32_t)height)) {
        connected_mechanics_sim_command_record_frame_failure(
            context, CONNECTED_MECHANICS_FRAME_STAGE_UPDATE,
            "RS1 update failed");
        return false;
    }
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_UPDATE, cost_start);
    cost_start = core_time_now_ns();
    if (!connected_mechanics_sim_render_derive(context)) {
        connected_mechanics_sim_command_record_frame_failure(
            context, CONNECTED_MECHANICS_FRAME_STAGE_DERIVE,
            context->render_pipeline.diagnostics.last_derive_message);
        return false;
    }
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_DERIVE, cost_start);
    cost_start = core_time_now_ns();
    if (!connected_mechanics_sim_render_submit(
            context, CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN)) {
        connected_mechanics_sim_command_record_frame_failure(
            context, CONNECTED_MECHANICS_FRAME_STAGE_SUBMIT,
            context->backend.diagnostics.message);
        return false;
    }
    connected_mechanics_sim_session_profile_note(context, CMS_PROFILE_PRESENT, cost_start);
    return true;
}

static bool process_event(
    ConnectedMechanicsAppContext *context,
    const SDL_Event *event,
    bool *running,
    bool *redraw) {
    ConnectedMechanicsInteractiveEventOutcome outcome;
    if (!connected_mechanics_sim_interactive_handle_event(
            context,
            event,
            &outcome)) {
        return false;
    }
    if (outcome.close_requested) {
        *running = false;
    }
    if (outcome.redraw_requested) {
        *redraw = true;
    }
    return true;
}

static void pause_after_frame_failure(ConnectedMechanicsAppContext *context) {
    const char *stage = connected_mechanics_sim_command_frame_stage_name(
        context->command_system.frame_stage);
    const char *message = context->command_system.message;

    (void)fprintf(
        stderr,
        "connected_mechanics_sim recoverable frame failure stage=%s message=%s; session paused\n",
        stage,
        message[0] == '\0' ? "frame submission failed" : message);
}

ConnectedMechanicsResult connected_mechanics_sim_runtime_run_interactive(
    ConnectedMechanicsAppContext *context) {
    bool running = true;
    bool redraw = true;
    Uint64 last_counter;
    const Uint64 frequency = SDL_GetPerformanceFrequency();

    if (context == NULL || !context->runtime_started ||
        !context->backend.window_initialized ||
        !context->render_pipeline.vulkan_attached ||
        frequency == 0u) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_STAGE_ORDER,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "interactive Vulkan runtime is not initialized");
    }

    if(!cms_control_start(context))return connected_mechanics_sim_result_error(
        CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"local control initialization failed");
    SDL_SetWindowMinimumSize(context->backend.window, 480, 320);
    SDL_ShowWindow(context->backend.window);
    SDL_RaiseWindow(context->backend.window);
    last_counter = SDL_GetPerformanceCounter();
    while (running) {
        SDL_Event event;
        bool previously_paused=context->review.active?!context->review.playing:context->sim_loop.paused;
        if (!connected_mechanics_sim_command_drain(context)) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                "runtime command queue drain failed");
        }
        /* Native queued commands are applied before admitting agent work. */
        if(cms_control_poll(context))redraw=true;
        if(previously_paused)last_counter=SDL_GetPerformanceCounter();
        if (!cms_window_refresh(context)) return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "native window observation failed");
        int proof = cms_window_proof_tick(context);
        if (proof != 0) {
            if (proof < 0) return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE, CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                "native window lifecycle proof failed");
            break;
        }
        if (context->interactive_window.proof.directory) redraw = true;
        if (redraw && context->interactive_window.native.presentable) {
            if (!draw_interactive_frame(context)) {
                /* A presentation failure must not discard a valid project or
                 * turn an editable simulation state into a silent Desktop
                 * shutdown.  The next event can request a redraw after the
                 * diagnostic has been recorded. */
                pause_after_frame_failure(context);
                redraw = false;
                continue;
            }
            context->interactive_window.presented_frames += 1u;
            redraw = false;
        }
        if (context->review.active?context->review.playing:!context->sim_loop.paused) {
            Uint64 now = SDL_GetPerformanceCounter();
            double elapsed =
                (double)(now - last_counter) / (double)frequency;
            ConnectedMechanicsResult advance =
                connected_mechanics_sim_control_advance(context, elapsed);
            if (!connected_mechanics_sim_result_is_ok(advance)) {
                /* A user-authored dynamic state may still expose a numeric
                 * limit.  Preserve the Desktop session, stop it safely, and
                 * let the Inspector expose the solver message instead of
                 * converting the recoverable simulation failure into an app
                 * shutdown. */
                /* Control recorded the typed frame fault and retained time. */
                pause_after_frame_failure(context);
                last_counter = now;
                redraw = true;
                continue;
            }
            last_counter = now;
            redraw = true;
            (void)connected_mechanics_sim_runtime_mode_refresh(
                context,
                false,
                false);
            if (SDL_WaitEventTimeout(&event, 8) != 0) {
                if (!process_event(context, &event, &running, &redraw)) {
                    return connected_mechanics_sim_result_error(
                        CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                        CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                        "interactive input routing failed");
                }
            }
        } else {
            (void)connected_mechanics_sim_runtime_mode_refresh(
                context,
                false,
                false);
            if (SDL_WaitEventTimeout(&event,cms_control_busy(context)?1:50) == 0) {
                last_counter=SDL_GetPerformanceCounter();
                continue;
            }
            if (!process_event(context, &event, &running, &redraw)) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    "interactive input routing failed");
            }
        }
        /* Commands enqueued during the paused wait are drained next loop.
         * Sample AFTER waiting/polling to exclude paused idle from Play. */
        bool waited_paused = context->sim_loop.paused;
        if (running) {
            while (SDL_PollEvent(&event) != 0) {
                if (!process_event(context, &event, &running, &redraw)) {
                    return connected_mechanics_sim_result_error(
                        CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                        CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                        "interactive input routing failed");
                }
                if (!running) {
                    break;
                }
            }
        }
        if (waited_paused) last_counter = SDL_GetPerformanceCounter();
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}

bool connected_mechanics_sim_runtime_hold_visual_review(
    ConnectedMechanicsAppContext *context) {
    uint32_t start_ms;
    if (context == NULL || !context->backend.window_initialized) {
        return false;
    }
    start_ms = SDL_GetTicks();
    while (SDL_GetTicks() - start_ms < context->viewport_review_hold_ms) {
        SDL_Event event;
        while (SDL_PollEvent(&event) != 0) {
            ConnectedMechanicsInteractiveEventOutcome outcome;
            if (!connected_mechanics_sim_interactive_handle_event(
                    context,
                    &event,
                    &outcome)) {
                return false;
            }
            if (outcome.close_requested) {
                return true;
            }
        }
        SDL_Delay(16u);
    }
    return true;
}
