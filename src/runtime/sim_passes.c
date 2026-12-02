#include "connected_mechanics_sim/mechanics/mechanics_coupled.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <stdio.h>
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/session/session.h"
#include <string.h>
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"

static bool record_pass(
    ConnectedMechanicsAppContext *context,
    uint32_t pass_id,
    CoreSimPassOutcome *outcome) {
    if (context == NULL || outcome == NULL) {
        return false;
    }
    core_sim_pass_outcome_init(outcome, pass_id);
    if (context->pass_trace_count < CONNECTED_MECHANICS_PASS_TRACE_CAPACITY) {
        context->pass_trace[context->pass_trace_count++] = pass_id;
    }
    return true;
}

static bool run_prepare(
    void *user_context,
    const CoreSimTickContext *tick,
    CoreSimPassOutcome *outcome) {
    ConnectedMechanicsAppContext *context =
        (ConnectedMechanicsAppContext *)user_context;
    (void)tick;
    if(context&&context->world2d_owner){context->mechanics_published=true;return record_pass(context,CONNECTED_MECHANICS_SIM_PASS_PREPARE,outcome);}
    if (context == NULL ||
        (!context->mechanics_published &&
         !connected_mechanics_sim_solve_comparison(
             &context->project_session.document.mechanics_model,
             &context->mechanics_comparison)) ||
        (context->project_session.document.active_system == CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL &&
         (!context->dynamic_runtime.initialized || !context->dynamic_world.compiled ||
          !context->dynamic_world_state.initialized ||
          !connected_mechanics_sim_world_matches_assembly(
              &context->dynamic_world, &context->dynamic_assembly)) &&
         !connected_mechanics_sim_world_runtime_reset(
             &context->dynamic_assembly,
             &context->dynamic_world,
             &context->dynamic_world_state,
             &context->dynamic_world_scratch,
             &context->dynamic_runtime,
            &context->dynamic_world_diagnostics))) {
        return false;
    }
    /* Source allocation is synchronized before the frame checkpoint. */
    /* A rigid state is reset only on preset selection, explicit Reset, or
     * project load. Resetting it here would erase every preceding tick before
     * the next substep, which makes an interactive rigid preset appear inert. */
    if (context->rigid_published && !connected_mechanics_sim_coupling_active(context) &&
        ((!context->rigid_world_state.initialized &&
          !connected_mechanics_sim_rigid_world_reset(&context->rigid_world,
              &context->rigid_world_state, &context->rigid_world_diagnostics)) ||
         !connected_mechanics_sim_rigid_sync_visual_proxy(context->dynamic_assembly.fixture_id,
             &context->rigid_world, &context->rigid_world_state,
             &context->dynamic_assembly, &context->dynamic_runtime))) return false;
    context->mechanics_published = true;
    return record_pass(
        context,
        CONNECTED_MECHANICS_SIM_PASS_PREPARE,
        outcome);
}

static bool run_substeps(
    void *user_context,
    const CoreSimTickContext *tick,
    CoreSimPassOutcome *outcome) {
    ConnectedMechanicsAppContext *context =
        (ConnectedMechanicsAppContext *)user_context;
    uint32_t substep;

    if (!record_pass(
            context,
            CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS,
            outcome)) {
        return false;
    }
    if(context->world2d_owner){if(!cms_world2d_session_tick(context,tick->dt_seconds)){outcome->message=cms_world2d_failure_notice(context->world2d_attempt.result);return false;}return true;}
    if(context->cloth3d_active) {
        if(memcmp(&context->cloth3d_world.source,&context->project_session.document.cloth3d_source,sizeof(CmsCloth3dSource)) ||
            !cms_c3_tick(&context->cloth3d_world,tick->dt_seconds)){outcome->message="3D cloth bounded solve rejected";return false;}
        context->mechanics_substeps_executed+=context->cloth3d_world.source.substeps;return true;
    }
    for (substep = 0U; substep < context->mechanics_substeps_per_tick;
         ++substep) {
        if (context->project_session.document.active_system ==
                CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH) {
            if (!connected_mechanics_sim_scalable_cloth_session_step(context,
                    tick->dt_seconds / (double)context->mechanics_substeps_per_tick)) {
                outcome->message = "scalable cloth substep rejected"; return false;
            }
        } else if (connected_mechanics_sim_coupling_active(context)) {
            bool solved;
            if(context->project_session.document.mixed_scene.version==6u){
                context->coupled_attempt_identity=connected_mechanics_sim_session_identity(context);
                context->coupled_attempt_tick=context->sim_loop.tick_index;
                solved=cms_coupled_step(&context->project_session.document.mixed_scene,
                &context->dynamic_world,&context->dynamic_world_state,&context->dynamic_world_scratch,
                &context->dynamic_runtime,&context->rigid_world_state,
                tick->dt_seconds/(double)context->mechanics_substeps_per_tick,&context->coupled_attempt);}

            else solved=connected_mechanics_sim_coupled_step(&context->project_session.document.mixed_scene,
                &context->dynamic_world,&context->dynamic_world_state,&context->dynamic_world_scratch,
                &context->dynamic_runtime,&context->rigid_world_state,
                tick->dt_seconds/(double)context->mechanics_substeps_per_tick);
            if(!solved) {
                double required=connected_mechanics_sim_mixed_contact_required_microsteps(
                    &context->project_session.document.mixed_scene,&context->dynamic_world,
                    &context->dynamic_world_state,&context->rigid_world_state,
                    tick->dt_seconds/(double)context->mechanics_substeps_per_tick);
                if(context->project_session.document.mixed_scene.contact_mode && required>32.0)
                    (void)snprintf(context->dynamic_runtime.message,sizeof(context->dynamic_runtime.message),
                        "Motion limit: %.0f microsteps needed (maximum 32). Reset or reduce speed.",required);
                else (void)snprintf(context->dynamic_runtime.message,sizeof(context->dynamic_runtime.message),
                    "Coupled step rejected; last accepted frame retained.");
                outcome->message = context->dynamic_runtime.message;
                return false;
            }
        } else if (context->rigid_published) {
            if (!connected_mechanics_sim_rigid_world_step(&context->rigid_world,
                    &context->rigid_world_state,
                    tick->dt_seconds / (double)context->mechanics_substeps_per_tick,
                    &context->rigid_world_diagnostics) ||
                !connected_mechanics_sim_rigid_sync_visual_proxy(context->dynamic_assembly.fixture_id,
                    &context->rigid_world, &context->rigid_world_state, &context->dynamic_assembly,
                    &context->dynamic_runtime)) {
                outcome->message = "rigid substep or visual proxy rejected"; return false;
            }
        } else if (!connected_mechanics_sim_world_step(
                &context->dynamic_world,
                &context->dynamic_world_state,
                &context->dynamic_world_scratch,
                tick->dt_seconds / (double)context->mechanics_substeps_per_tick,
                &context->dynamic_runtime,
                &context->dynamic_world_diagnostics)) {
            outcome->message = context->dynamic_world_diagnostics.message[0] != '\0' &&
                strcmp(context->dynamic_world_diagnostics.message, "ok") != 0
                ? context->dynamic_world_diagnostics.message : "small-world substep rejected";
            return false;
        }
        context->mechanics_substeps_executed += UINT64_C(1);
    }
    context->dynamic_published = true;
    return true;
}

static bool run_publish(
    void *user_context,
    const CoreSimTickContext *tick,
    CoreSimPassOutcome *outcome) {
    ConnectedMechanicsAppContext *context = (ConnectedMechanicsAppContext *)user_context;
    (void)tick;
    /* Geometry publishes once at the application frame commit boundary. */
    return record_pass(
        context,
        CONNECTED_MECHANICS_SIM_PASS_PUBLISH,
        outcome);
}

const CoreSimPassOrder *connected_mechanics_sim_pass_order(void) {
    static const CoreSimPassDescriptor passes[] = {
        {
            CONNECTED_MECHANICS_SIM_PASS_PREPARE,
            "prepare",
            run_prepare
        },
        {
            CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS,
            "dynamic_mechanics_substeps",
            run_substeps
        },
        {
            CONNECTED_MECHANICS_SIM_PASS_PUBLISH,
            "publish",
            run_publish
        }
    };
    static const CoreSimPassOrder order = {
        passes,
        sizeof(passes) / sizeof(passes[0])
    };
    return &order;
}
