#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_scene.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include <math.h>
#include <string.h>

static bool eligible(const ConnectedMechanicsDynamicAssembly *a,size_t n) {
    if(a->nodes[n].fixed)return false;
    for(size_t i=0;i<a->constraint_count;++i)
        if(a->constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT &&
           a->constraints[i].node_a_index==n)return false;
    return true;
}
size_t connected_mechanics_sim_mixed_load_totals(const ConnectedMechanicsDynamicAssembly *a,double *x,double *y) {
    size_t count=0;*x=0;*y=0;
    for(size_t i=0;i<a->node_count;++i)if(eligible(a,i)) {
        *x+=a->nodes[i].external_force_x_n;*y+=a->nodes[i].external_force_y_n;++count;
    }
    return count;
}
bool connected_mechanics_sim_mixed_edit_supported(const ConnectedMechanicsAppContext *c) {
    if(!c || !c->dynamic_published || !c->rigid_published || c->scalable_cloth_active ||
       !c->project_session.document.mixed_scene_present)return false;
    const ConnectedMechanicsMixedScene2D *s=&c->project_session.document.mixed_scene;
    return s->boundary_edge_count>0 && ((s->version==3 && s->contact_mode==2) || ((s->version==4 || s->version==5 || s->version==6) && s->contact_mode==3));
}
bool connected_mechanics_sim_mixed_edit_active(const ConnectedMechanicsAppContext *c) {
    return c && c->rigid_published && c->dynamic_edit_mode && c->dynamic_draft_mixed_scene_present;
}
static bool base_current(const ConnectedMechanicsAppContext *c,uint64_t *digest) {
    return connected_mechanics_sim_mixed_edit_supported(c) && c->sim_initialized && c->sim_loop.paused &&
        !c->rigid_edit_mode && c->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED &&
        connected_mechanics_sim_workspace_mixed_scene_document_current(&c->project_session.document,digest) &&
        memcmp(&c->dynamic_assembly,&c->project_session.document.dynamic_assembly,sizeof(c->dynamic_assembly))==0 &&
        memcmp(&c->rigid_world,&c->project_session.document.rigid_world,sizeof(c->rigid_world))==0;
}
bool connected_mechanics_sim_mixed_edit_begin(ConnectedMechanicsAppContext *c) {
    uint64_t digest;ConnectedMechanicsDynamicRuntime preview;
    if(!base_current(c,&digest) || c->dynamic_edit_mode ||
        !connected_mechanics_sim_dynamic_runtime_reset(&c->dynamic_assembly,&preview))return false;
    c->dynamic_draft_mixed_scene=c->project_session.document.mixed_scene;
    c->dynamic_draft_base_mixed_scene_digest=digest;
    c->dynamic_draft_assembly=c->dynamic_assembly;c->dynamic_draft_runtime=preview;
    c->dynamic_draft_mixed_scene_present=true;c->dynamic_edit_mode=true;c->dynamic_draft_dirty=false;
    return true;
}
static bool draft_current(const ConnectedMechanicsAppContext *c) {
    uint64_t digest;ConnectedMechanicsDynamicAssembly a;ConnectedMechanicsRigidWorld r;bool present;
    return connected_mechanics_sim_mixed_edit_active(c) && base_current(c,&digest) &&
        digest==c->dynamic_draft_base_mixed_scene_digest &&
        connected_mechanics_sim_mixed_scene2d_compile(&c->dynamic_draft_mixed_scene,&a,&r,&present) && present &&
        memcmp(&a,&c->dynamic_draft_assembly,sizeof(a))==0;
}
bool connected_mechanics_sim_mixed_set_property(ConnectedMechanicsAppContext *c,CmsMixedProperty property,double value) {
    ConnectedMechanicsMixedScene2D s;ConnectedMechanicsDynamicAssembly a;ConnectedMechanicsRigidWorld r;
    ConnectedMechanicsDynamicRuntime preview;bool present;
    if(!isfinite(value) || !draft_current(c))return false;
    s=c->dynamic_draft_mixed_scene;
    if(property==CMS_MIXED_RESPONSE) {
        if(value!=0 && value!=1)return false;
        if(s.version>=5)return value==1; /* Material scenes retain their explicit boundary policy. */
        if(value==0){s.version=3;s.contact_mode=2;s.edge_friction=0;}
        else {if(s.contact_mode!=3)s.edge_friction=.4;s.version=4;s.contact_mode=3;}
    } else if(property==CMS_MIXED_FRICTION) {
        if(s.contact_mode!=3 || value<0 || value>2)return false;
        s.edge_friction=value;
    } else if(property==CMS_MIXED_LOAD_X || property==CMS_MIXED_LOAD_Y) {
        double x,y;size_t count=connected_mechanics_sim_mixed_load_totals(&c->dynamic_draft_assembly,&x,&y);
        if(!count || fabs(value)>1000)return false;
        double delta=(value-(property==CMS_MIXED_LOAD_X?x:y))/(double)count;
        for(size_t i=0;i<s.deformable.particle_count;++i)if(eligible(&c->dynamic_draft_assembly,i)) {
            if(property==CMS_MIXED_LOAD_X)s.deformable.particles[i].external_force_x_n+=delta;
            else s.deformable.particles[i].external_force_y_n+=delta;
        }
    } else return false;
    if(!connected_mechanics_sim_mixed_scene2d_compile(&s,&a,&r,&present) || !present ||
       !connected_mechanics_sim_dynamic_runtime_reset(&a,&preview))return false;
    c->dynamic_draft_mixed_scene=s;c->dynamic_draft_assembly=a;c->dynamic_draft_runtime=preview;
    c->dynamic_draft_dirty=connected_mechanics_sim_mixed_scene2d_digest(&s)!=c->dynamic_draft_base_mixed_scene_digest;
    return true;
}
bool connected_mechanics_sim_mixed_edit_apply(ConnectedMechanicsAppContext *c) {
    ConnectedMechanicsCompiledWorld world;ConnectedMechanicsWorldState state;
    ConnectedMechanicsWorldScratch scratch;ConnectedMechanicsWorldDiagnostics diagnostics;
    ConnectedMechanicsDynamicRuntime runtime;ConnectedMechanicsRigidWorldState rigid_state;
    ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
    if(!draft_current(c) || !c->dynamic_draft_dirty ||
       !connected_mechanics_sim_world_runtime_reset(&c->dynamic_draft_assembly,&world,&state,&scratch,&runtime,&diagnostics) ||
       !connected_mechanics_sim_rigid_world_reset(&c->dynamic_draft_mixed_scene.rigid,&rigid_state,&rigid_diagnostics))return false;
    CoreTraceSession trace={0};
    CoreTraceConfig trace_config={256u,128u};
    if(c->trace_initialized)trace_config=c->sim_trace.config;
    if(core_trace_session_init(&trace,&trace_config).code!=CORE_OK)return false;
    if(c->trace_initialized)core_trace_session_reset(&c->sim_trace);
    c->sim_trace=trace;c->trace_initialized=true;c->trace_finalized=false;
    core_sim_loop_reset(&c->sim_loop);
    c->mechanics_substeps_executed=0;c->pass_trace_count=0;
    c->finalized_trace_samples=0;c->finalized_trace_markers=0;
    memset(&c->time_diagnostics,0,sizeof(c->time_diagnostics));
    c->time_diagnostics.backlog_preserved_on_clamp=true;
    c->project_session.document.mixed_scene=c->dynamic_draft_mixed_scene;
    c->project_session.document.schema_minor=c->project_session.document.mixed_scene.version==6?CONNECTED_MECHANICS_PROJECT_COUPLED_SCHEMA_MINOR:CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
    c->project_session.document.dynamic_assembly=c->dynamic_draft_assembly;
    c->project_session.document.rigid_world=c->dynamic_draft_mixed_scene.rigid;
    c->dynamic_assembly=c->dynamic_draft_assembly;c->dynamic_runtime=runtime;
    c->dynamic_world=world;c->dynamic_world_state=state;c->dynamic_world_scratch=scratch;c->dynamic_world_diagnostics=diagnostics;
    c->rigid_world=c->dynamic_draft_mixed_scene.rigid;c->rigid_world_state=rigid_state;c->rigid_world_diagnostics=rigid_diagnostics;
    c->project_session.dirty=true;c->dynamic_edit_mode=false;c->dynamic_draft_dirty=false;
    c->dynamic_draft_mixed_scene_present=false;c->dynamic_draft_base_mixed_scene_digest=0;
    connected_mechanics_sim_command_note_applied(c);
    return true;
}
bool connected_mechanics_sim_mixed_property_pointer(ConnectedMechanicsAppContext *c,float x,float y) {
    if(!connected_mechanics_sim_mixed_edit_active(c) || !isfinite(x) || !isfinite(y))return false;
    const CorePaneLeafRect *p=connected_mechanics_sim_workspace_pane(c,CONNECTED_MECHANICS_PANE_RIGHT);
    if(!p)return false;
    float left=p->rect.x+12,half=p->rect.x+p->rect.width*.5f+2,width=(p->rect.width-28)*.5f;
    bool plus=x>=half && x<half+width;
    if(!plus && !(x>=left && x<left+width))return false;
    for(int row=0;row<CMS_MIXED_PROPERTY_COUNT;++row) {
        float top=p->rect.y+c->workspace.pane_style.header_height+CMS_MIXED_EDITOR_TOP_PX+(float)row*CMS_MIXED_EDITOR_ROW_PX;
        if(top+26>p->rect.y+p->rect.height-8 || y<top || y>=top+26)continue;
        double value,fx,fy;connected_mechanics_sim_mixed_load_totals(&c->dynamic_draft_assembly,&fx,&fy);
        if(row==CMS_MIXED_RESPONSE)value=plus?1:0;
        else if(row==CMS_MIXED_FRICTION)value=fmin(2,fmax(0,c->dynamic_draft_mixed_scene.edge_friction+(plus?.1:-.1)));
        else value=(row==CMS_MIXED_LOAD_X?fx:fy)+(plus?1:-1);
        (void)connected_mechanics_sim_mixed_set_property(c,(CmsMixedProperty)row,value);return true;
    }
    return false;
}
