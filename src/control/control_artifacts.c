#include "control_internal.h"
#include "connected_mechanics_sim/project/project.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
void cms_artifact_path(const CmsControlHost *h,uint32_t id,const char *suffix,char *out,size_t capacity) {
    int n=snprintf(out,capacity,"%s/artifact-%u.%s",h->root,id,suffix);
    if(n<0 || (size_t)n>=capacity)out[0]='\0';
}
uint64_t cms_file_digest(const char *path,uint64_t *bytes) {
    *bytes=0;int fd=open(path,O_RDONLY|O_NOFOLLOW);if(fd<0)return 0;
    struct stat st;if(fstat(fd,&st)!=0 || !S_ISREG(st.st_mode) || st.st_uid!=getuid() || st.st_size<=0 || st.st_size>CMS_CTL_FILE_LIMIT){close(fd);return 0;}
    uint64_t h=UINT64_C(14695981039346656037);unsigned char buffer[8192];ssize_t n;
    while((n=read(fd,buffer,sizeof(buffer)))>0){for(ssize_t i=0;i<n;i++){h^=buffer[i];h*=UINT64_C(1099511628211);}*bytes+=(uint64_t)n;}
    close(fd);return n==0?h:0;
}
static bool metadata_write(CmsControlHost *h,const CmsArtifact *a) {
    char path[1024],temp[1024];cms_artifact_path(h,a->index,"meta",path,sizeof(path));cms_artifact_path(h,a->index,"tmp",temp,sizeof(temp));
    int fd=open(temp,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);if(fd<0)return false;
    bool ok=write(fd,a,sizeof(*a))==(ssize_t)sizeof(*a) && fsync(fd)==0;close(fd);
    if(ok)ok=rename(temp,path)==0;if(!ok)(void)unlink(temp);return ok;
}
bool cms_artifacts_load(CmsControlHost *h) {
    for(uint32_t id=1;id<=CMS_CTL_ARTIFACTS;id++) {
        char path[1024];cms_artifact_path(h,id,"meta",path,sizeof(path));int fd=open(path,O_RDONLY|O_NOFOLLOW);
        if(fd<0)continue;
        if(id!=(uint32_t)h->artifact_count+1){close(fd);return false;}struct stat st;CmsArtifact a;
        bool ok=fstat(fd,&st)==0 && S_ISREG(st.st_mode) && st.st_uid==getuid() && !(st.st_mode&0077) && st.st_size==(off_t)sizeof(a) && read(fd,&a,sizeof(a))==(ssize_t)sizeof(a);close(fd);
        if(!ok || a.magic!=UINT32_C(0x31524143) || a.index!=id || a.kind<1 || a.kind>11 || a.ready>1 || a.bytes>CMS_CTL_FILE_LIMIT)return false;
        h->artifacts[id-1]=a;if(id>h->artifact_count)h->artifact_count=id;
    }return true;
}
uint32_t cms_artifact_reserve(ConnectedMechanicsAppContext *c,uint32_t kind) {
    CmsControlHost *h=c->control_host;if(h->artifact_count>=CMS_CTL_ARTIFACTS)return 0;
    uint32_t id=(uint32_t)h->artifact_count+1;CmsArtifact a={0};a.magic=UINT32_C(0x31524143);a.index=id;a.kind=kind;
    a.origin=connected_mechanics_sim_session_identity(c);a.tick=c->sim_loop.tick_index;a.time=c->sim_loop.simulation_time_seconds;
    char path[1024];cms_artifact_path(h,id,"data",path,sizeof(path));if(access(path,F_OK)==0 || !metadata_write(h,&a))return 0;
    h->artifacts[h->artifact_count++]=a;return id;
}
bool cms_artifact_save(ConnectedMechanicsAppContext *c,uint32_t id,const char *text) {
    CmsControlHost *h=c->control_host;if(!id || id>h->artifact_count)return false;
    CmsArtifact *a=&h->artifacts[id-1];if(a->ready||(c->world2d_owner&&a->kind==2))return false;
    char path[1024];cms_artifact_path(h,id,"data",path,sizeof(path));if(access(path,F_OK)==0)return false;
    bool ok=false;
    if(a->kind==1)ok=cms_checkpoint_write(c,path);
    else if((a->kind==7||a->kind==9||a->kind==10||a->kind==11))ok=cms_world2d_source_artifact_write(c,path);
    else {
        char source[CMS_CTL_INPUT];size_t bytes=0;const char *data=text;
        if(a->kind==2){if(connected_mechanics_sim_project_serialize(&c->project_session.document,source,sizeof(source),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK)return false;data=source;}
        if(!data)return false;bytes=strlen(data);int fd=open(path,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);
        if(fd>=0){ok=write(fd,data,bytes)==(ssize_t)bytes && fsync(fd)==0;close(fd);}
    }
    if(!ok || chmod(path,0600)!=0)return false;
    a->digest=cms_file_digest(path,&a->bytes);if(!a->digest || !a->bytes)return false;
    a->origin=connected_mechanics_sim_session_identity(c);a->tick=c->sim_loop.tick_index;a->time=c->sim_loop.simulation_time_seconds;
    if(a->kind==3 && h->active && h->active->report_artifact==id){a->origin=h->active->current;a->tick=h->active->current_tick;a->time=h->active->current_time;}
    a->ready=1;
    if(!metadata_write(h,a)){a->ready=0;return false;}return true;
}
bool cms_artifact_verify(const CmsControlHost *h,uint32_t id) {
    if(!id || id>h->artifact_count)return false;const CmsArtifact *a=&h->artifacts[id-1];if(!a->ready)return false;
    char path[1024];cms_artifact_path(h,id,"data",path,sizeof(path));uint64_t bytes=0,digest=cms_file_digest(path,&bytes);return digest==a->digest && bytes==a->bytes;
}
void cms_artifact_json(const CmsArtifact *a,CmsOutput *o) {
    cms_out(o,"{\"artifact_id\":%u,\"kind\":\"%s\",\"ready\":%s,\"bytes\":\"%llu\",\"digest_algorithm\":\"fnv1a64\",\"digest\":\"%016llx\",\"origin\":",a->index,a->kind==1?"exact_checkpoint":a->kind==2?"authored_project":a->kind==3?"job_report":a->kind==4?"mesh_asset_runtime_v1":a->kind==7?"cms_world2d_source_v4":a->kind==9?"cms_world2d_source_v5":a->kind==10?"cms_world2d_source_v6":a->kind==11?"cms_world2d_source_v7":a->kind==8?"cms_world2d_result_v1":a->kind==6?"cms_accepted_surface_frame_v2":"cms_accepted_surface_frame_v1",a->ready?"true":"false",(unsigned long long)a->bytes,(unsigned long long)a->digest);
    cms_identity_json(o,a->origin);cms_out(o,",\"tick\":\"%llu\",\"time_s\":%.17g}",(unsigned long long)a->tick,a->time);
}
