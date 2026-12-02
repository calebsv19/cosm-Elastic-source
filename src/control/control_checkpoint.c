#include "control_internal.h"
#include "../session/session_internal.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "core_pack.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#ifndef CMS_CHECKPOINT_ABI
#define CMS_CHECKPOINT_ABI "unconfigured"
#endif
/* A same-source/ABI trusted-local carrier. Explicit field inventory prevents
 * transport/window/queue and live world/trace/publisher pointers persisting. */
#define STATE_FIELDS(F) \
 F(CoreSimLoopState,loop,sim_loop) \
 F(ConnectedMechanicsDynamicAssembly,assembly,dynamic_assembly) \
 F(ConnectedMechanicsDynamicRuntime,runtime,dynamic_runtime) \
 F(ConnectedMechanicsCompiledWorld,world,dynamic_world) \
 F(ConnectedMechanicsWorldState,world_state,dynamic_world_state) \
 F(ConnectedMechanicsWorldScratch,scratch,dynamic_world_scratch) \
 F(ConnectedMechanicsWorldDiagnostics,world_diagnostics,dynamic_world_diagnostics) \
 F(ConnectedMechanicsRigidWorld,rigid,rigid_world) \
 F(ConnectedMechanicsRigidWorldState,rigid_state,rigid_world_state) \
 F(ConnectedMechanicsRigidWorldDiagnostics,rigid_diagnostics,rigid_world_diagnostics) \
 F(ConnectedMechanicsComparison,comparison,mechanics_comparison) \
 F(ConnectedMechanicsTimeDiagnostics,time,time_diagnostics) \
 F(ConnectedMechanicsAdvanceDiagnostics,advance,advance_diagnostics) \
 F(uint64_t,substeps,mechanics_substeps_executed) \
 F(uint32_t,substeps_per_tick,mechanics_substeps_per_tick) \
 F(bool,mechanics_published,mechanics_published) \
 F(bool,dynamic_published,dynamic_published) \
 F(bool,rigid_published,rigid_published) \
 F(bool,owner_trace_finalized,trace_finalized) \
 F(size_t,finalized_samples,finalized_trace_samples) \
 F(size_t,finalized_markers,finalized_trace_markers)
typedef struct CmsCheckpoint {
    char abi[65],compiler[128];uint32_t version,endian,size;
    ConnectedMechanicsSessionIdentity origin;
    ConnectedMechanicsProjectDocument source;
#define DECL(type,name,field) type name;
    STATE_FIELDS(DECL)
#undef DECL
    uint32_t run_state;
    char fault[CMS_SESSION_TEXT_CAPACITY];
    CoreTraceConfig trace_config;CoreTraceStats trace_stats;
    size_t trace_samples,trace_markers;bool trace_finalized;
    CoreTraceSampleF32 samples[256];CoreTraceMarker markers[128];
    size_t points,constraints,excluded;
    ConnectedMechanicsScalableClothContactQuality contact_quality;
    ConnectedMechanicsScalableClothContactDiagnostics contact;
    ConnectedMechanicsScalableClothQualityDiagnostics quality;
    ConnectedMechanicsScalableClothSolverDiagnostics solver;
    uint64_t cloth_steps;double residual;
} CmsCheckpoint;
static size_t cloth_bytes(const ConnectedMechanicsScalableClothWorld *w) {
    return w->point_count*(sizeof(*w->points)+3*sizeof(double)+2*sizeof(*w->cell_entries)+sizeof(*w->cell_runs))+
        w->constraint_count*(sizeof(*w->constraints)+sizeof(*w->excluded_pair_keys));
}
static void cloth_copy(ConnectedMechanicsScalableClothWorld *w,unsigned char *data,bool restore) {
    size_t at=0;
#define COPY(p,n) do{size_t bytes=(n)*sizeof(*(p));if(restore)memcpy(p,data+at,bytes);else memcpy(data+at,p,bytes);at+=bytes;}while(0)
    COPY(w->points,w->point_count);COPY(w->inverse_masses_per_kg,w->point_count);
    COPY(w->solver_delta_x_m,w->point_count);COPY(w->solver_delta_y_m,w->point_count);
    COPY(w->constraints,w->constraint_count);COPY(w->excluded_pair_keys,w->constraint_count);
    COPY(w->cell_entries,w->point_count);COPY(w->cell_sort_scratch,w->point_count);COPY(w->cell_runs,w->point_count);
#undef COPY
}
bool cms_checkpoint_write(const ConnectedMechanicsAppContext *c,const char *path) {
    if(c&&c->world2d_owner)return cms_world2d_checkpoint_file_write(c,path);
    if(!c || !path || !c->sim_initialized || !c->trace_initialized || !c->sim_loop.paused || c->sim_loop.single_step_requested || c->dynamic_edit_mode || c->rigid_edit_mode ||
        c->sim_trace.sample_count>256 || c->sim_trace.marker_count>128)return false;
    if(c->scalable_cloth_active && !connected_mechanics_sim_scalable_cloth_world_validate(&c->scalable_cloth_world))return false;
    CmsCheckpoint *s=calloc(1,sizeof(*s));if(!s)return false;
    (void)snprintf(s->abi,sizeof(s->abi),"%s",CMS_CHECKPOINT_ABI);(void)snprintf(s->compiler,sizeof(s->compiler),"%s",__VERSION__);s->version=1;s->endian=UINT32_C(0x12345678);s->size=(uint32_t)sizeof(*s);
    s->origin=connected_mechanics_sim_session_identity(c);s->source=c->project_session.document;
#define SAVE(type,name,field) s->name=c->field;
    STATE_FIELDS(SAVE)
#undef SAVE
    s->run_state=(uint32_t)c->command_system.run_state;memcpy(s->fault,c->session.fault,sizeof(s->fault));
    s->trace_config=c->sim_trace.config;s->trace_stats=c->sim_trace.stats;s->trace_samples=c->sim_trace.sample_count;s->trace_markers=c->sim_trace.marker_count;s->trace_finalized=c->sim_trace.finalized;
    if(s->trace_samples)memcpy(s->samples,c->sim_trace.samples,s->trace_samples*sizeof(*s->samples));
    if(s->trace_markers)memcpy(s->markers,c->sim_trace.markers,s->trace_markers*sizeof(*s->markers));
    unsigned char *data=NULL;size_t bytes=0;
    if(c->scalable_cloth_active) {
        const ConnectedMechanicsScalableClothWorld *w=&c->scalable_cloth_world;
        s->points=w->point_count;s->constraints=w->constraint_count;s->excluded=w->excluded_pair_count;
        s->contact_quality=w->contact_quality;s->contact=w->contact_diagnostics;s->quality=w->quality_diagnostics;s->solver=w->solver_diagnostics;s->cloth_steps=w->step_count;s->residual=w->maximum_constraint_residual_m;
        bytes=cloth_bytes(w);data=malloc(bytes);
        if(!data){free(s);return false;}
        /* The helper copies only pointee buffers; it does not mutate the owner. */
        ConnectedMechanicsScalableClothWorld view=*w;cloth_copy(&view,data,false);
    }
    if(c->cloth3d_active) {
        if(data){free(data);free(s);return false;}data=malloc(65536);
        if(!data || !cms_c3_checkpoint_write(&c->cloth3d_world,data,65536,&bytes)){free(data);free(s);return false;}
    }
    CorePackWriter writer;bool ok=core_pack_writer_open(path,&writer).code==CORE_OK;
    if(ok){ok=core_pack_writer_add_chunk(&writer,"CMS1",s,sizeof(*s)).code==CORE_OK;
        if(ok && bytes)ok=core_pack_writer_add_chunk(&writer,c->cloth3d_active?"C3D1":"CLTH",data,(uint64_t)bytes).code==CORE_OK;
        if(core_pack_writer_close(&writer).code!=CORE_OK)ok=false;}
    free(data);free(s);return ok;
}
bool cms_checkpoint_restore(ConnectedMechanicsAppContext *c,const char *path) {
    if(cms_world2d_checkpoint_file_kind(path))return cms_world2d_checkpoint_file_restore(c,path);
    if(c&&c->world2d_owner)return false;
    if(!c || !path || !c->sim_loop.paused || c->dynamic_edit_mode || c->rigid_edit_mode)return false;
    CorePackReader reader;if(core_pack_reader_open(path,&reader).code!=CORE_OK)return false;
    CmsCheckpoint *s=calloc(1,sizeof(*s));ConnectedMechanicsAppContext *p=calloc(1,sizeof(*p));unsigned char *data=NULL;bool ok=false;
    CorePackChunkInfo chunk;
    if(!s || !p || core_pack_reader_find_chunk(&reader,"CMS1",0,&chunk).code!=CORE_OK || chunk.size!=sizeof(*s) ||
        core_pack_reader_read_chunk_data(&reader,&chunk,s,sizeof(*s)).code!=CORE_OK)goto done;
    if(memcmp(s->abi,CMS_CHECKPOINT_ABI,sizeof(CMS_CHECKPOINT_ABI))!=0 || memcmp(s->compiler,__VERSION__,sizeof(__VERSION__))!=0 || s->version!=1 || s->size!=sizeof(*s) || s->endian!=UINT32_C(0x12345678) ||
        !core_sim_step_policy_valid(&s->loop.policy) || !s->loop.paused || s->loop.single_step_requested ||
        !isfinite(s->loop.simulation_time_seconds) || s->loop.simulation_time_seconds<0 || !isfinite(s->loop.accumulator_seconds) || s->loop.accumulator_seconds<0 ||
        s->trace_config.sample_capacity!=256 || s->trace_config.marker_capacity!=128 || s->trace_samples>256 || s->trace_markers>128 ||
        s->substeps_per_tick==0 || s->substeps_per_tick>1024 || s->run_state>CONNECTED_MECHANICS_RUN_FAULTED)goto done;
    connected_mechanics_sim_app_context_init(p);
    if(!connected_mechanics_sim_session_prepare_source(p,&s->source))goto done;
    if(p->scalable_cloth_active) {
        ConnectedMechanicsScalableClothWorld *w=&p->scalable_cloth_world;size_t bytes=cloth_bytes(w);
        if(s->points!=w->point_count || s->constraints!=w->constraint_count || s->excluded>w->constraint_count ||
            core_pack_reader_find_chunk(&reader,"CLTH",0,&chunk).code!=CORE_OK || chunk.size!=bytes || bytes>CMS_CTL_FILE_LIMIT)goto done;
        data=malloc(bytes);if(!data || core_pack_reader_read_chunk_data(&reader,&chunk,data,(uint64_t)bytes).code!=CORE_OK)goto done;
        cloth_copy(w,data,true);w->excluded_pair_count=s->excluded;w->contact_quality=s->contact_quality;
        w->contact_diagnostics=s->contact;w->quality_diagnostics=s->quality;w->solver_diagnostics=s->solver;w->step_count=s->cloth_steps;w->maximum_constraint_residual_m=s->residual;
        if(!connected_mechanics_sim_scalable_cloth_world_validate(w) || !connected_mechanics_sim_scalable_cloth_session_publish(p))goto done;
    } else if(s->points || s->constraints)goto done;
    if(p->cloth3d_active) {
        if(core_pack_reader_find_chunk(&reader,"C3D1",0,&chunk).code!=CORE_OK || chunk.size>65536)goto done;
        data=malloc((size_t)chunk.size);if(!data || core_pack_reader_read_chunk_data(&reader,&chunk,data,chunk.size).code!=CORE_OK)goto done;
        if(!cms_c3_checkpoint_read(data,(size_t)chunk.size,&p->cloth3d_world) ||
            memcmp(&p->cloth3d_world.source,&s->source.cloth3d_source,sizeof(p->cloth3d_world.source)) ||
            s->loop.tick_index>UINT64_MAX/p->cloth3d_world.source.substeps ||
            p->cloth3d_world.steps!=s->loop.tick_index*p->cloth3d_world.source.substeps ||
            fabs(p->cloth3d_world.time_s-s->loop.simulation_time_seconds)>1e-10 ||
            s->substeps!=p->cloth3d_world.steps)goto done;
    }
#define LOAD(type,name,field) p->field=s->name;
    STATE_FIELDS(LOAD)
#undef LOAD
    p->sim_trace.config=s->trace_config;p->sim_trace.stats=s->trace_stats;p->sim_trace.sample_count=s->trace_samples;p->sim_trace.marker_count=s->trace_markers;p->sim_trace.finalized=s->trace_finalized;
    memcpy(p->sim_trace.samples,s->samples,s->trace_samples*sizeof(*s->samples));memcpy(p->sim_trace.markers,s->markers,s->trace_markers*sizeof(*s->markers));
    /* All compilation/allocation/read/publication succeeded before replacement.
     * Current identity/transport/queue are never rolled back from a checkpoint. */
    connected_mechanics_sim_session_commit_runtime(c,p);c->project_session.document=s->source;c->project_session.dirty=true;
    connected_mechanics_sim_command_note_applied(c);
#define RESTORE(type,name,field) c->field=s->name;
    STATE_FIELDS(RESTORE)
#undef RESTORE
    c->command_system.run_state=(ConnectedMechanicsRunState)s->run_state;memcpy(c->session.fault,s->fault,sizeof(s->fault));
    c->workspace.dynamic_selected_node_index=c->workspace.dynamic_selected_connector_index=UINT32_MAX;
    c->workspace.rigid_selected_body_index=c->workspace.rigid_selected_joint_index=UINT32_MAX;
    ok=true;
done:
    (void)core_pack_reader_close(&reader);free(data);free(s);
    if(p){if(!ok){connected_mechanics_sim_scalable_cloth_session_shutdown(p);core_trace_session_reset(&p->sim_trace);}free(p);}return ok;
}
