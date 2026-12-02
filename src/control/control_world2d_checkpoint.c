#include "control_internal.h"
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/session/session.h"
#include "core_pack.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef CMS_CHECKPOINT_ABI
#define CMS_CHECKPOINT_ABI "unconfigured"
#endif
/* Same-build trusted-local host carrier. No live pointers, transport, queue or
 * historical session identity are installed from persisted data. */
typedef struct WorldHostCheckpoint {
    char abi[65],compiler[128];uint32_t version,size,endian;
    ConnectedMechanicsSessionIdentity origin;
    CoreSimLoopState loop;CmsWorld2DStepControls controls;uint64_t substeps;
    uint32_t run_state;char fault[CMS_SESSION_TEXT_CAPACITY];
    CoreTraceConfig trace_config;CoreTraceStats trace_stats;
    size_t sample_count,marker_count;bool trace_finalized,owner_trace_finalized;
    size_t finalized_samples,finalized_markers;
    CoreTraceSampleF32 samples[256];CoreTraceMarker markers[128];
} WorldHostCheckpoint;
static bool admission(const ConnectedMechanicsAppContext *c)
{
    return c&&c->sim_initialized&&c->run_mode==CONNECTED_MECHANICS_RUN_MODE_HEADLESS&&c->sim_loop.paused&&
        !c->sim_loop.single_step_requested&&!c->dynamic_edit_mode&&!c->rigid_edit_mode&&
        core_queue_ring_size(&c->command_system.queue)==0&&!cms_world2d_frame_active(c->world2d_owner);
}
bool cms_world2d_checkpoint_file_kind(const char *path)
{
    uint64_t bytes=0;if(!cms_file_digest(path,&bytes))return false;
    CorePackReader reader;if(core_pack_reader_open(path,&reader).code!=CORE_OK)return false;
    CorePackChunkInfo chunk;bool found=core_pack_reader_find_chunk(&reader,"W2H1",0,&chunk).code==CORE_OK;
    (void)core_pack_reader_close(&reader);return found;
}
bool cms_world2d_checkpoint_file_write(const ConnectedMechanicsAppContext *c,const char *path)
{
    if(!admission(c)||!path||!c->world2d_owner||!c->trace_initialized||c->sim_trace.config.sample_capacity!=256||
        c->sim_trace.config.marker_capacity!=128||c->sim_trace.sample_count>256||c->sim_trace.marker_count>128)return false;
    size_t cap=cms_world2d_storage(c->world2d_owner)->checkpoint_payload_bytes;
    if(cap>CMS_CTL_FILE_LIMIT-sizeof(WorldHostCheckpoint)-1024)return false;
    unsigned char *payload=malloc(cap);WorldHostCheckpoint *s=calloc(1,sizeof(*s));size_t n=0;
    if(!payload||!s||!cms_world2d_checkpoint_write(c->world2d_owner,payload,cap,&n)){free(payload);free(s);return false;}
    (void)snprintf(s->abi,sizeof(s->abi),"%s",CMS_CHECKPOINT_ABI);(void)snprintf(s->compiler,sizeof(s->compiler),"%s",__VERSION__);
    s->version=1;s->size=(uint32_t)sizeof(*s);s->endian=UINT32_C(0x12345678);s->origin=connected_mechanics_sim_session_identity(c);
    s->loop=c->sim_loop;s->controls=c->world2d_controls;s->substeps=c->mechanics_substeps_executed;
    s->run_state=(uint32_t)c->command_system.run_state;memcpy(s->fault,c->session.fault,sizeof(s->fault));
    s->trace_config=c->sim_trace.config;s->trace_stats=c->sim_trace.stats;s->sample_count=c->sim_trace.sample_count;s->marker_count=c->sim_trace.marker_count;
    s->trace_finalized=c->sim_trace.finalized;s->owner_trace_finalized=c->trace_finalized;s->finalized_samples=c->finalized_trace_samples;s->finalized_markers=c->finalized_trace_markers;
    memcpy(s->samples,c->sim_trace.samples,s->sample_count*sizeof(*s->samples));memcpy(s->markers,c->sim_trace.markers,s->marker_count*sizeof(*s->markers));
    CorePackWriter writer;bool ok=core_pack_writer_open(path,&writer).code==CORE_OK;
    if(ok){ok=core_pack_writer_add_chunk(&writer,"W2H1",s,sizeof(*s)).code==CORE_OK&&core_pack_writer_add_chunk(&writer,"W2D5",payload,n).code==CORE_OK;
        if(core_pack_writer_close(&writer).code!=CORE_OK)ok=false;}
    free(payload);free(s);return ok;
}
/* Validate bool object representations before interpreting untrusted raw fields. */
static bool canonical_bool(const void *p)
{
    bool no=false,yes=true;return memcmp(p,&no,sizeof(no))==0||memcmp(p,&yes,sizeof(yes))==0;
}
static bool canonical_flags(const WorldHostCheckpoint *s)
{
    const unsigned char *p=(const unsigned char *)s;
    return canonical_bool(p+offsetof(WorldHostCheckpoint,loop)+offsetof(CoreSimLoopState,paused))&&
        canonical_bool(p+offsetof(WorldHostCheckpoint,loop)+offsetof(CoreSimLoopState,single_step_requested))&&
        canonical_bool(p+offsetof(WorldHostCheckpoint,loop)+offsetof(CoreSimLoopState,policy)+offsetof(CoreSimStepPolicy,drop_excess_accumulator_on_clamp))&&
        canonical_bool(p+offsetof(WorldHostCheckpoint,trace_finalized))&&canonical_bool(p+offsetof(WorldHostCheckpoint,owner_trace_finalized));
}
static bool metadata_valid(const WorldHostCheckpoint *s)
{
    if(!canonical_flags(s)||memcmp(s->abi,CMS_CHECKPOINT_ABI,sizeof(CMS_CHECKPOINT_ABI))||memcmp(s->compiler,__VERSION__,sizeof(__VERSION__))||
       s->version!=1||s->size!=sizeof(*s)||s->endian!=UINT32_C(0x12345678)||!core_sim_step_policy_valid(&s->loop.policy)||
       s->loop.policy.fixed_dt_seconds!=1.0/120.0||!s->loop.paused||s->loop.single_step_requested||
       !isfinite(s->loop.simulation_time_seconds)||s->loop.simulation_time_seconds<0||!isfinite(s->loop.accumulator_seconds)||s->loop.accumulator_seconds<0||
       s->controls.substeps==0||s->controls.substeps>CMS_WORLD2D_MAX_SUBSTEPS||s->controls.work_limit==0||
       !isfinite(s->controls.maximum_displacement)||s->controls.maximum_displacement<=0||s->run_state>CONNECTED_MECHANICS_RUN_FAULTED||
       s->trace_config.sample_capacity!=256||s->trace_config.marker_capacity!=128||s->sample_count>256||s->marker_count>128||s->finalized_samples>256||s->finalized_markers>128||
       !memchr(s->fault,0,sizeof(s->fault)))return false;
    for(size_t i=0;i<s->sample_count;i++)if(!isfinite(s->samples[i].time_seconds)||s->samples[i].time_seconds<0||
        s->samples[i].time_seconds>s->loop.simulation_time_seconds+1e-9||!isfinite(s->samples[i].value)||!memchr(s->samples[i].lane,0,sizeof(s->samples[i].lane)))return false;
    for(size_t i=0;i<s->marker_count;i++)if(!isfinite(s->markers[i].time_seconds)||s->markers[i].time_seconds<0||
        s->markers[i].time_seconds>s->loop.simulation_time_seconds+1e-9||!memchr(s->markers[i].lane,0,sizeof(s->markers[i].lane))||!memchr(s->markers[i].label,0,sizeof(s->markers[i].label)))return false;
    return true;
}
bool cms_world2d_checkpoint_file_restore(ConnectedMechanicsAppContext *c,const char *path)
{
    if(!admission(c)||!path||c->command_system.applied_revision==UINT64_MAX||c->session.run_id==UINT64_MAX||c->session.accepted_revision==UINT64_MAX)return false;
    uint64_t file_bytes=0;if(!cms_file_digest(path,&file_bytes))return false;
    CorePackReader reader;if(core_pack_reader_open(path,&reader).code!=CORE_OK)return false;
    WorldHostCheckpoint *s=calloc(1,sizeof(*s));unsigned char *payload=NULL;CmsWorld2DOwner *candidate=NULL;CoreTraceSession trace={0};bool ok=false;CorePackChunkInfo chunk;
    if(!s||core_pack_reader_find_chunk(&reader,"W2H1",0,&chunk).code!=CORE_OK||chunk.size!=sizeof(*s)||
       core_pack_reader_read_chunk_data(&reader,&chunk,s,sizeof(*s)).code!=CORE_OK||!metadata_valid(s))goto done;
    if(core_pack_reader_find_chunk(&reader,"W2D5",0,&chunk).code!=CORE_OK||chunk.size>CMS_CTL_FILE_LIMIT||chunk.size<312)goto done;
    payload=malloc((size_t)chunk.size);
    if(!payload||core_pack_reader_read_chunk_data(&reader,&chunk,payload,chunk.size).code!=CORE_OK||
       cms_world2d_checkpoint_open(payload,(size_t)chunk.size,&candidate)!=CMS_WORLD2D_OK)goto done;
    CmsWorld2DReport report;if(!cms_world2d_report(candidate,&report)||report.accepted_tick!=s->loop.tick_index||
       fabs(report.accepted_time-s->loop.simulation_time_seconds)>8*DBL_EPSILON*(double)s->loop.tick_index*fmax(1,report.accepted_time)||
       s->loop.tick_index>UINT64_MAX/s->controls.substeps||s->substeps!=s->loop.tick_index*s->controls.substeps)goto done;
    if(core_trace_session_init(&trace,&s->trace_config).code!=CORE_OK)goto done;
    trace.stats=s->trace_stats;trace.sample_count=s->sample_count;trace.marker_count=s->marker_count;trace.finalized=s->trace_finalized;
    memcpy(trace.samples,s->samples,s->sample_count*sizeof(*trace.samples));memcpy(trace.markers,s->markers,s->marker_count*sizeof(*trace.markers));
    /* All reads, validation and allocation complete before accepted replacement. */
    connected_mechanics_sim_scalable_cloth_session_shutdown(c);cms_world2d_session_shutdown(c);
    c->world2d_owner=candidate;candidate=NULL;c->world2d_controls=s->controls;
    c->cloth3d_active=false;c->rigid_published=false;c->dynamic_published=true;c->mechanics_published=false;
    c->command_system.applied_revision++;connected_mechanics_sim_session_note_source(c);
    core_trace_session_reset(&c->sim_trace);c->sim_trace=trace;memset(&trace,0,sizeof(trace));c->trace_initialized=true;
    c->sim_loop=s->loop;c->mechanics_substeps_executed=s->substeps;c->command_system.run_state=(ConnectedMechanicsRunState)s->run_state;c->command_system.running_revision=0;
    memcpy(c->session.fault,s->fault,sizeof(c->session.fault));c->trace_finalized=s->owner_trace_finalized;c->finalized_trace_samples=s->finalized_samples;c->finalized_trace_markers=s->finalized_markers;
    (void)cms_world2d_report(c->world2d_owner,&c->world2d_attempt);ok=true;
done:
    (void)core_pack_reader_close(&reader);cms_world2d_destroy(candidate);core_trace_session_reset(&trace);free(payload);free(s);return ok;
}
