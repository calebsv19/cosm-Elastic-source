#include "connected_mechanics_sim/session/session.h"
#include "core_time.h"
#include <stdatomic.h>
#include <string.h>
static atomic_uint_fast64_t next_session = 1;
void connected_mechanics_sim_session_initialize(ConnectedMechanicsAppContext *c) {
    if (!c || c->session.initialized) return;
    c->session.session_id = atomic_fetch_add(&next_session, 1);
    c->session.run_id = 1; c->session.accepted_revision = 1;
    c->session.initialized = true;
}
ConnectedMechanicsSessionIdentity connected_mechanics_sim_session_identity(const ConnectedMechanicsAppContext *c) {
    ConnectedMechanicsSessionIdentity id = {0};
    if(c) { id.session_id=c->session.session_id; id.run_id=c->session.run_id;
        id.source_revision=c->command_system.applied_revision;
        id.accepted_revision=c->session.accepted_revision; }
    return id;
}
bool connected_mechanics_sim_session_identity_equal(ConnectedMechanicsSessionIdentity a, ConnectedMechanicsSessionIdentity b) {
    return a.session_id==b.session_id && a.run_id==b.run_id &&
        a.source_revision==b.source_revision && a.accepted_revision==b.accepted_revision;
}
void connected_mechanics_sim_session_note_accepted(ConnectedMechanicsAppContext *c) {
    if(c && c->session.initialized) c->session.accepted_revision++;
}
void connected_mechanics_sim_session_note_source(ConnectedMechanicsAppContext *c) {
    if(!c || !c->session.initialized) return;
    c->session.fault[0]='\0';
    c->session.run_id++; connected_mechanics_sim_session_note_accepted(c);
    core_sim_loop_reset(&c->sim_loop);
    c->mechanics_substeps_executed=0;
    memset(&c->time_diagnostics,0,sizeof(c->time_diagnostics));
    memset(&c->advance_diagnostics,0,sizeof(c->advance_diagnostics));
    memset(&c->last_sim_outcome,0,sizeof(c->last_sim_outcome));
    memset(&c->last_sim_record,0,sizeof(c->last_sim_record));
    memset(c->session.timings,0,sizeof(c->session.timings));
    c->time_diagnostics.backlog_preserved_on_clamp=true;
}
void connected_mechanics_sim_session_profile_note(ConnectedMechanicsAppContext *c, ConnectedMechanicsSessionProfileStage stage, uint64_t start) {
    if(!c || (unsigned)stage >= (unsigned)CMS_PROFILE_STAGE_COUNT || start==0) return;
    uint64_t now=core_time_now_ns();
    if(now<start) return;
    ConnectedMechanicsSessionTiming *t=&c->session.timings[stage];
    t->last_ns=now-start; t->total_ns+=t->last_ns; t->samples++;
    if(t->last_ns>t->maximum_ns)t->maximum_ns=t->last_ns;
}
const char *connected_mechanics_sim_session_profile_name(ConnectedMechanicsSessionProfileStage stage) {
    static const char *const names[]={"frame_checkpoint","solve_with_substep_backup",
        "publication","render_update","render_derive","vulkan_present"};
    return (unsigned)stage<(unsigned)CMS_PROFILE_STAGE_COUNT?names[stage]:"unavailable";
}
