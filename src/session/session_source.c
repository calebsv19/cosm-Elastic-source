#include "connected_mechanics_sim/live3d/live3d.h"
#include "session_internal.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include <stdlib.h>
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include <string.h>
/* Compile/reset on an isolated owner. This is preparation, never a fallback. */
bool connected_mechanics_sim_session_prepare_source(ConnectedMechanicsAppContext *c, const ConnectedMechanicsProjectDocument *doc) {
    if(!c || !doc) return false;
    c->project_session.document=*doc;
    if(doc->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH) {
        if(!doc->scalable_cloth_source_present ||
            (!connected_mechanics_sim_scalable_cloth_source_validate(&doc->scalable_cloth_source) ||
             doc->scalable_cloth_source.tier!=CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A ||
             (doc->scalable_cloth_source.quality!=CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL &&
              doc->scalable_cloth_source.quality!=CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD)))return false;
    } else if(doc->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D) {
        char source[65536];size_t bytes=0;
        if(!doc->cloth3d_source_present || doc->schema_minor!=25u || !cms_c3_source_valid(&doc->cloth3d_source) ||
            connected_mechanics_sim_project_serialize(doc,source,sizeof(source),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK)return false;
    } else if(doc->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL) {
        if(doc->mixed_scene_present) {
            if(doc->mixed_scene.version==6u && (doc->schema_minor!=26u || doc->world_scale!=1.0 || strcmp(doc->units,"SI")!=0))return false;
            if(!connected_mechanics_sim_mixed_scene2d_compile(&doc->mixed_scene,
                &c->dynamic_assembly,&c->rigid_world,&c->rigid_published))return false;
            /* The complete source is authoritative; compiled payloads are regenerated. */
            c->project_session.document.dynamic_assembly=c->dynamic_assembly;
            c->project_session.document.rigid_world=c->rigid_world;
            c->project_session.document.rigid_present=c->rigid_published;
        } else {
            c->dynamic_assembly=doc->dynamic_assembly;
            c->rigid_world=doc->rigid_world; c->rigid_published=doc->rigid_present;
            if(!connected_mechanics_sim_dynamic_assembly_validate(&c->dynamic_assembly) ||
                (c->rigid_published && !connected_mechanics_sim_rigid_world_validate(&c->rigid_world)))return false;
        }
    } else return false;
    return connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(c));
}
void connected_mechanics_sim_session_commit_runtime(ConnectedMechanicsAppContext *c, ConnectedMechanicsAppContext *prepared) {
    /* Source replacement/reset changes initial state, not cadence or the
     * application's existing substep policy. Candidate preparation has not
     * advanced, so carrying these settings preserves the prior owner contract. */
    cms_live3d_close(c);
    if(c->sim_initialized) {
        prepared->sim_loop.policy=c->sim_loop.policy;
        prepared->mechanics_substeps_per_tick=c->mechanics_substeps_per_tick;
    }
    cms_world2d_session_shutdown(c);
    connected_mechanics_sim_scalable_cloth_session_shutdown(c);
    core_trace_session_reset(&c->sim_trace);
#define MOVE(field) c->field=prepared->field
    MOVE(cloth3d_world); MOVE(cloth3d_active);
    MOVE(dynamic_assembly); MOVE(dynamic_runtime); MOVE(dynamic_world);
    MOVE(dynamic_world_state); MOVE(dynamic_world_scratch); MOVE(dynamic_world_diagnostics);
    MOVE(rigid_world); MOVE(rigid_world_state); MOVE(rigid_world_diagnostics);
    MOVE(dynamic_published); MOVE(rigid_published); MOVE(scalable_cloth_world);
    MOVE(scalable_cloth_publisher); MOVE(scalable_cloth_active); MOVE(scalable_cloth_source_digest);
    MOVE(sim_loop); MOVE(sim_trace); MOVE(trace_initialized); MOVE(trace_finalized);
    MOVE(mechanics_substeps_per_tick); MOVE(time_diagnostics);
#undef MOVE
    memset(&c->coupled_attempt,0,sizeof(c->coupled_attempt));memset(&c->coupled_attempt_identity,0,sizeof(c->coupled_attempt_identity));c->coupled_attempt_tick=0;
    c->mechanics_published=false;
    c->mechanics_substeps_executed=0; c->pass_trace_count=0;
    c->finalized_trace_samples=c->finalized_trace_markers=0;
    memset(&c->mechanics_comparison,0,sizeof(c->mechanics_comparison));
    memset(&c->last_sim_record,0,sizeof(c->last_sim_record));
    memset(&c->last_sim_outcome,0,sizeof(c->last_sim_outcome));
    memset(&c->advance_diagnostics,0,sizeof(c->advance_diagnostics));
    c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
    c->command_system.running_revision=0;
    c->command_system.frame_stage=CONNECTED_MECHANICS_FRAME_STAGE_NONE;
    if(c->viewport.initialized) {
        c->viewport.inspection_3d_active=c->cloth3d_active;
        if(c->cloth3d_active) {
            c->viewport.inspection_camera.max_scale_px_per_world_unit=5000;
            c->viewport.inspection_camera.target=(CoreViewport3DVec3d){0,c->cloth3d_world.source.top_y_m-c->cloth3d_world.source.span_m*.5,0};
            c->viewport.inspection_camera.orientation=(CoreViewport3DOrientation){.72,.52};
            c->viewport.inspection_camera.scale_px_per_world_unit=600;
            c->viewport.camera=c->viewport.inspection_camera;
            const CorePaneLeafRect *pane=connected_mechanics_sim_workspace_pane(c,CONNECTED_MECHANICS_PANE_CENTER);
            if(pane)(void)connected_mechanics_sim_viewport_fit(c,pane->rect.width,pane->rect.height);
            c->viewport.reset_camera=c->viewport.camera;
        } else (void)connected_mechanics_sim_viewport_2d_activate(c);
    }
    c->session.fault[0]='\0';
    c->command_system.message[0]='\0';
}
ConnectedMechanicsResult connected_mechanics_sim_session_reset_runtime(ConnectedMechanicsAppContext *c) {
    if(!c || !c->sim_initialized) return connected_mechanics_sim_result_error(
        CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"runtime control is not initialized");
    if(c->world2d_owner)return cms_world2d_session_reset(c)?connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP):connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"BE2 reset rejected; accepted state retained");
    ConnectedMechanicsAppContext *p=calloc(1,sizeof(*p));
    if(!p)return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
        CONNECTED_MECHANICS_STAGE_RUN_LOOP,"reset candidate allocation failed");
    connected_mechanics_sim_app_context_init(p);
    ConnectedMechanicsProjectDocument doc=c->project_session.document;
    /* Low-level fixtures can initialize a runtime without a persisted document. */
    doc.dynamic_assembly=c->dynamic_assembly; doc.rigid_world=c->rigid_world;
    doc.rigid_present=c->rigid_published;
    if(!connected_mechanics_sim_session_prepare_source(p,&doc)) {
        connected_mechanics_sim_scalable_cloth_session_shutdown(p);
        core_trace_session_reset(&p->sim_trace); free(p);
        return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,"reset source preparation rejected; accepted state retained");
    }
    connected_mechanics_sim_session_commit_runtime(c,p); free(p);
    c->session.run_id++; connected_mechanics_sim_session_note_accepted(c);
    memset(c->session.timings,0,sizeof(c->session.timings));
    return connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}
