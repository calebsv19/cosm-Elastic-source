#include <math.h>
#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/mechanics/mechanics_energy.h"
#include "connected_mechanics_sim/runtime/sim_transaction.h"
#include <stdio.h>
#include <string.h>
static ConnectedMechanicsSessionMetric metric(double value, const char *units, bool available, const char *reason) {
    ConnectedMechanicsSessionMetric m={0}; m.available=available; if(available)m.value=value;
    (void)snprintf(m.units,sizeof(m.units),"%s",units);
    if(!available)(void)snprintf(m.reason,sizeof(m.reason),"%s",reason);
    return m;
}
/* An ephemeral draft token is separate from accepted/source revisions.
 * It is session-local, not a portable serialization hash or solver checkpoint. */
static uint64_t draft_token(const void *data,size_t size) {
    const unsigned char *bytes=data;uint64_t value=UINT64_C(14695981039346656037);
    for(size_t i=0;i<size;i++){value^=bytes[i];value*=UINT64_C(1099511628211);}
    return value;
}
bool connected_mechanics_sim_session_read(const ConnectedMechanicsAppContext *c, ConnectedMechanicsSessionReadback *r) {
    if(!c || !r || !c->session.initialized) return false;
    memset(r,0,sizeof(*r)); r->identity=connected_mechanics_sim_session_identity(c); r->capability=connected_mechanics_sim_session_capability(c);
    r->accepted_tick=c->sim_loop.tick_index; r->accepted_time_seconds=c->sim_loop.simulation_time_seconds;
    r->render_sequence=c->render_pipeline.snapshot.sequence;
    r->published_cloth_step=c->cloth3d_active?c->cloth3d_world.steps:c->scalable_cloth_active?c->scalable_cloth_world.step_count:0;
    r->paused=c->sim_loop.paused; r->draft_active=c->dynamic_edit_mode || c->rigid_edit_mode;
    if(c->experiment_ui.draft)r->draft_token=draft_token(&c->experiment_ui.candidate,sizeof(c->experiment_ui.candidate));
    else if(c->rigid_edit_mode)r->draft_token=draft_token(&c->rigid_draft_world,sizeof(c->rigid_draft_world));
    else if(c->dynamic_edit_mode)r->draft_token=draft_token(&c->dynamic_draft_assembly,sizeof(c->dynamic_draft_assembly));
    r->run_state=c->command_system.run_state; r->presentation_fault=c->command_system.frame_stage;
    r->advance=c->advance_diagnostics; r->time=c->time_diagnostics;
    memcpy(r->timings,c->session.timings,sizeof(r->timings));
    r->energy=metric(0,"J",false,"No complete stored-energy model for this backend");
    r->maximum_residual=metric(0,"m",false,"No homogeneous residual aggregation available");
    r->maximum_penetration=metric(0,"m",false,"Contact diagnostics not evaluated");
    r->active_contacts=metric(0,"count",false,"Contact diagnostics not evaluated");
    for(size_t i=0;i<6;i++) r->family_residuals[i]=metric(0,"m",false,"Family absent or not evaluated");
    if(c->live3d){CmsLive3dView v;cms_live3d_view(c->live3d,&v);r->published_cloth_step=v.windows*16;r->energy=metric(v.sample.energy,"J",true,"");r->active_contacts=metric(v.sample.applied?1:0,"count",v.sample.recorded,"");r->maximum_penetration=metric(v.sample.geometry?fmax(0,-v.sample.gap):0,"m",v.sample.geometry,"");}
    else if(r->capability.backend==CMS_SESSION_WORLD2D) {
        CmsWorld2DReport report;if(!cms_world2d_report(c->world2d_owner,&report))return false;
        r->energy=metric(report.mechanical_j,"J",report.energy_available,"World energy unavailable");
        r->maximum_residual=metric(report.exact_residual_m,"m",true,"");
        r->active_contacts=metric((double)report.contact_count,"count",true,"");
    } else if(r->capability.backend==CMS_SESSION_SURFACE3D) {
        const CmsCloth3dDiagnostics *d=&c->cloth3d_world.diagnostics;
        r->energy=metric(d->total_j,"J",true,"");
        r->family_residuals[0]=metric(d->warp_strain,"strain",true,"");
        r->family_residuals[1]=metric(d->weft_strain,"strain",true,"");
        r->family_residuals[2]=metric(d->shear_strain,"strain",true,"");
        r->family_residuals[3]=metric(d->bend_rad,"rad",true,"");
        bool plane=c->cloth3d_world.source.plane_enabled;
        r->maximum_penetration=metric(d->penetration_m,"m",plane,"Plane absent");
        r->active_contacts=metric(d->contacts,"count",plane,"Plane absent");
    } else if(r->capability.backend==CMS_SESSION_CLOTH) {
        const ConnectedMechanicsScalableClothWorld *w=&c->scalable_cloth_world;
        bool evaluated=w->step_count>0;
        r->maximum_residual=metric(w->maximum_constraint_residual_m,"m",evaluated,"No accepted substep yet");
        r->family_residuals[0]=metric(w->solver_diagnostics.structural_maximum_residual_m,"m",evaluated,"No accepted substep yet");
        r->family_residuals[1]=metric(w->solver_diagnostics.shear_maximum_residual_m,"m",evaluated && w->topology.shear_count>0,"Shear absent or no accepted substep");
        r->family_residuals[2]=metric(w->solver_diagnostics.bend_maximum_residual_m,"m",evaluated && w->topology.bend_count>0,"Bend absent or no accepted substep");
        bool contacts=evaluated && w->contact_quality!=CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_DISABLED;
        r->maximum_penetration=metric(w->contact_diagnostics.maximum_penetration_m,"m",contacts,"Contact disabled or not evaluated");
        r->active_contacts=metric((double)w->contact_diagnostics.contact_count,"count",contacts,"Contact disabled or not evaluated");
    } else if(r->capability.backend==CMS_SESSION_SMALL) {
        ConnectedMechanicsEnergyReadback e={0};
        bool valid=connected_mechanics_sim_energy_measure(&c->dynamic_assembly,c->dynamic_runtime.nodes,
            c->dynamic_assembly.node_count,&e);
        r->energy=metric(e.total_j,"J",valid && e.valid && e.complete,"Hard constraints lack stored energy; total is incomplete");
        bool evaluated=c->sim_loop.tick_index>0;
        r->active_contacts=metric((double)c->dynamic_world_state.contact_diagnostics.contact_count,"count",evaluated,"No accepted tick yet");
        r->maximum_penetration=metric(c->dynamic_world_state.contact_diagnostics.maximum_penetration_m,"m",evaluated,"No accepted tick yet");
        /* Kind groups avoid combining angle (rad), area (m2), length (m). */
        for(size_t i=0;i<c->dynamic_world.constraint_count;i++) {
            const ConnectedMechanicsWorldConstraint *k=&c->dynamic_world.constraints[i];
            const ConnectedMechanicsWorldConstraintState *s=&c->dynamic_world_state.constraints[i];
            size_t index=(size_t)k->kind-1u;
            if(index>=5 || !s->solved)continue;
            const char *units=k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE?"rad":
                k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA?"m2":"m";
            if(!r->family_residuals[index].available || s->residual_m>r->family_residuals[index].value)
                r->family_residuals[index]=metric(s->residual_m,units,true,"");
        }
    } else if(r->capability.backend==CMS_SESSION_RIGID || r->capability.backend==CMS_SESSION_MIXED) {
        bool evaluated=c->sim_loop.tick_index>0;
        bool homogeneous=true;
        for(size_t i=0;i<c->rigid_world.joint_count;i++)
            if(c->rigid_world.joints[i].kind==CONNECTED_MECHANICS_RIGID_JOINT_MOTOR)homogeneous=false;
        r->maximum_residual=metric(c->rigid_world_diagnostics.maximum_joint_residual_m,"m",
            evaluated && homogeneous && c->rigid_world.joint_count>0,"Joint aggregate absent or mixes motor speed and length units");
        r->active_contacts=metric((double)c->rigid_world_state.contact_count,"count",evaluated,"No accepted tick yet");
        if(r->capability.backend==CMS_SESSION_MIXED) {
            const ConnectedMechanicsMixedContactReadback *m=&c->rigid_world_state.mixed_contact;
            if(r->capability.source_version==6u)r->energy=metric(m->coupled.kinetic_j+m->coupled.elastic_j+m->coupled.gravity_j,"J",m->coupled.accepted,"No accepted coupled substep yet");
            r->maximum_penetration=metric(m->maximum_penetration_m,"m",m->microsteps>0,"Mixed contact not evaluated");
            r->active_contacts=metric((double)(m->point_contacts+m->edge_contacts+m->rigid_contacts),"count",m->microsteps>0,"Mixed contact not evaluated");
        }
    }
    if(r->run_state==CONNECTED_MECHANICS_RUN_FAULTED) {
        (void)snprintf(r->fault,sizeof(r->fault),"%s",c->session.fault[0]?c->session.fault:c->command_system.message);
        (void)snprintf(r->recovery,sizeof(r->recovery),"Reset the applied source to recover; accepted physics is retained");
    } else (void)snprintf(r->recovery,sizeof(r->recovery),"Pause before Edit or an exact horizon");
    return true;
}
