#ifndef CMS_CONTROL_INTERNAL_H
#define CMS_CONTROL_INTERNAL_H
#include "connected_mechanics_sim/control/control.h"
#include <stdarg.h>
#define CMS_CTL_HEADER 112u
#define CMS_CTL_INPUT 65536u
#define CMS_CTL_OUTPUT 262144u
#define CMS_CTL_RECEIPTS 128u
#define CMS_CTL_JOBS 16u
#define CMS_CTL_ARTIFACTS 64u
#define CMS_CTL_FILE_LIMIT (2u*1024u*1024u)
#define CMS_CTL_SAMPLES 129u
typedef struct CmsOutput { char *data;size_t length,capacity;bool valid; } CmsOutput;
typedef struct CmsWireRequest {
    uint32_t op;
    uint64_t request_id,args[3];
    ConnectedMechanicsSessionIdentity expected;
    char instance[33];
    const unsigned char *payload;size_t bytes;
} CmsWireRequest;
typedef struct CmsReceipt { uint64_t id;unsigned char *request;size_t bytes;char result[8192]; } CmsReceipt;
typedef struct CmsSample {uint64_t tick;double time,energy,probe_y;bool energy_available,probe_available;} CmsSample;
typedef struct CmsJob {
    uint64_t id,requested,completed,deadline_ns,start_tick,current_tick;double current_time;
    ConnectedMechanicsSessionIdentity admission,current;
    char state[32],reason[160],profile[64],probe[64],qualification[64];
    uint64_t qualified_end_tick;
    uint64_t world_work_limit;double world_maximum_displacement;
    uint64_t source_digest;uint32_t substeps;double start_time,fixed_dt;
    uint32_t baseline_artifact,terminal_artifact,report_artifact;
    CmsSample samples[CMS_CTL_SAMPLES];size_t sample_count;uint64_t sample_every;
} CmsJob;
typedef struct CmsArtifact {
    uint32_t magic,index,kind,ready;
    uint64_t bytes,digest;
    ConnectedMechanicsSessionIdentity origin;
    uint64_t tick;double time;
} CmsArtifact;
typedef struct CmsClient {
    int fd;uint64_t started_ns;
    unsigned char input[CMS_CTL_HEADER+CMS_CTL_INPUT];size_t received,expected;
    char output[CMS_CTL_OUTPUT];size_t written,sent;
} CmsClient;
struct CmsControlHost {
    int server,lock_fd;
    bool headless,closing;
    char instance[33],socket_dir[96],socket_path[108],root[1024],descriptor[1024];
    CmsReceipt receipts[CMS_CTL_RECEIPTS];size_t receipt_count;
    CmsClient clients[4];
    CmsJob jobs[CMS_CTL_JOBS];size_t job_count;CmsJob *active;
    CmsArtifact artifacts[CMS_CTL_ARTIFACTS];size_t artifact_count;
    unsigned char *world_draft;size_t world_draft_bytes,world_draft_received;
    uint64_t world_draft_revision;ConnectedMechanicsSessionIdentity world_draft_base;CmsWorld2DStepControls world_draft_controls;
    bool world_draft_validated;char world_draft_notice[160];
    unsigned char *draft;size_t draft_bytes;uint64_t draft_revision;
    ConnectedMechanicsSessionIdentity draft_base;
};
void cms_out(CmsOutput *,const char *,...) __attribute__((format(printf,2,3)));
void cms_string(CmsOutput *,const char *);
void cms_identity_json(CmsOutput *,ConnectedMechanicsSessionIdentity);
void cms_error(CmsOutput *,const char *,const char *);
void cms_status_json(const ConnectedMechanicsAppContext *,CmsOutput *);
void cms_catalog_json(const ConnectedMechanicsAppContext *,CmsOutput *);
void cms_coupled_query_json(const ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
void cms_query_json(const ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
void cms_source_json(const ConnectedMechanicsAppContext *,CmsOutput *);
void cms_control_dispatch(ConnectedMechanicsAppContext *,const unsigned char *,size_t,CmsOutput *);
void cms_job_json(const CmsJob *,CmsOutput *);
void cms_job_start(ConnectedMechanicsAppContext *,uint64_t,uint64_t,CmsOutput *);
void cms_experiment_json(const ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
void cms_comparison_json(const CmsControlHost *,uint64_t,uint64_t,CmsOutput *);
void cms_surface_json(const ConnectedMechanicsAppContext *,CmsOutput *);
void cms_surface_export(ConnectedMechanicsAppContext *,CmsOutput *);
void cms_parameter_mutate(ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
bool cms_job_tick(ConnectedMechanicsAppContext *);
void cms_job_finish(ConnectedMechanicsAppContext *,const char *,const char *);
uint32_t cms_artifact_reserve(ConnectedMechanicsAppContext *,uint32_t);
bool cms_artifact_save(ConnectedMechanicsAppContext *,uint32_t,const char *);
bool cms_artifact_verify(const CmsControlHost *,uint32_t);
void cms_artifact_path(const CmsControlHost *,uint32_t,const char *,char *,size_t);
void cms_artifact_json(const CmsArtifact *,CmsOutput *);
bool cms_artifacts_load(CmsControlHost *);
uint64_t cms_file_digest(const char *,uint64_t *);
void cms_base64(CmsOutput *,const unsigned char *,size_t);
bool cms_world2d_checkpoint_file_kind(const char *);
bool cms_world2d_checkpoint_file_write(const ConnectedMechanicsAppContext *,const char *);
bool cms_world2d_checkpoint_file_restore(ConnectedMechanicsAppContext *,const char *);
void cms_world2d_draft_clear(CmsControlHost *);
void cms_world2d_query(const ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
void cms_world2d_candidate_validate(ConnectedMechanicsAppContext *,CmsWorld2DOwner *,CmsOutput *);
void cms_world2d_candidate_apply(ConnectedMechanicsAppContext *,CmsWorld2DOwner *,CmsOutput *);
void cms_world2d_mutate(ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
void cms_world2d_object_ledger_json(const CmsWorld2DOwner *,uint64_t,CmsOutput *);
void cms_world2d_history_json(const CmsWorld2DOwner *,size_t,size_t,CmsOutput *);
void cms_world2d_readback(const ConnectedMechanicsAppContext *,const CmsWireRequest *,CmsOutput *);
bool cms_world2d_source_artifact_write(const ConnectedMechanicsAppContext *,const char *);
void cms_world2d_export(ConnectedMechanicsAppContext *,CmsOutput *);
#endif
