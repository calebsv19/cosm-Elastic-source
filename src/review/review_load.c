#define _POSIX_C_SOURCE 200809L
#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/control/control.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#ifndef CMS_REVIEW_HELPER
#define CMS_REVIEW_HELPER "tools/connected_review.py"
#endif
#ifndef CMS_REVIEW3D_HELPER
#define CMS_REVIEW3D_HELPER "tools/scheduled3d_review.py"
#endif
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return (double)t.tv_sec+(double)t.tv_nsec*1e-9;}
char *cms_review_verified(const char *bundle,const char *request,const char *worker,int set,char *error,size_t cap) {
    char helper[2048];const char *resources=getenv(set==2?"CONNECTED_MECHANICS_REVIEW3D_HELPER":"CONNECTED_MECHANICS_REVIEW_HELPER");
    if(resources)snprintf(helper,sizeof(helper),"%s",resources);
    else snprintf(helper,sizeof(helper),"%s",set==2?CMS_REVIEW3D_HELPER:CMS_REVIEW_HELPER);
    const char *python=getenv("CONNECTED_MECHANICS_REVIEW_PYTHON");
    if(!python||!python[0])python="python3";
    int fd[2];if(pipe(fd)!=0)return NULL;
    pid_t pid=fork();if(pid<0){close(fd[0]);close(fd[1]);return NULL;}
    if(pid==0){
        (void)setpgid(0,0);close(fd[0]);dup2(fd[1],STDOUT_FILENO);close(fd[1]);
        if(setenv("PYTHONDONTWRITEBYTECODE","1",1)!=0)_exit(127);
        if(set==2){execlp(python,python,helper,"--catalog",bundle,(char *)NULL);_exit(127);}
        if(set){
            if(worker&&worker[0])execlp(python,python,helper,"--set",bundle,"--worker",worker,(char *)NULL);
            else execlp(python,python,helper,"--set",bundle,(char *)NULL);
            _exit(127);
        }
        if(worker&&worker[0])execlp(python,python,helper,"--bundle",bundle,"--request",request,"--worker",worker,(char *)NULL);
        else execlp(python,python,helper,"--bundle",bundle,"--request",request,(char *)NULL);
        _exit(127);
    }
    (void)setpgid(pid,pid);close(fd[1]);(void)fcntl(fd[0],F_SETFL,O_NONBLOCK);
    const size_t limit=4u*1024u*1024u;char *out=malloc(limit+1u);size_t used=0;
    bool done=false;double deadline=now()+(set?120:30);int status=0;
    if(!out)goto stop;
    while(now()<deadline){
        ssize_t n=read(fd[0],out+used,limit-used);
        if(n>0){used+=(size_t)n;if(used==limit)break;continue;}
        if(n==0){done=true;break;}
        if(errno!=EAGAIN&&errno!=EINTR)break;
        struct pollfd p={fd[0],POLLIN,0};(void)poll(&p,1,50);
    }
stop:
    close(fd[0]);if(!done){(void)kill(-pid,SIGKILL);(void)kill(pid,SIGKILL);}
    while(waitpid(pid,&status,0)<0&&errno==EINTR){}
    if(!out||!done||!used){free(out);snprintf(error,cap,"Verifier unavailable, timed out, or exceeded review budget");return NULL;}
    out[used]=0;return out;
}
bool cms_review_open(ConnectedMechanicsAppContext *c,const char *bundle,const char *request,bool compare) {
    if(!c||!bundle||!request)return false;
    CmsReviewState *s=&c->review;
    if(c->dynamic_edit_mode||c->rigid_edit_mode||cms_control_busy(c)||cms_control_world_candidate_pending(c)||core_queue_ring_size(&c->command_system.queue)) {
        snprintf(s->message,sizeof(s->message),"Finish draft or agent work before reviewing results");return false;
    }
    s->playing=false;connected_mechanics_sim_control_pause(c);
    if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_RUNNING)c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
    if(compare&&s->library_count){snprintf(s->message,sizeof(s->message),"Use 3D Compare for matching recorded times");return false;}
    if(compare&&s->count>=CMS_REVIEW_RUNS){snprintf(s->message,sizeof(s->message),"Comparison supports four results");return false;}
    snprintf(s->message,sizeof(s->message),"Verification unavailable; view unchanged");
    char *text=cms_review_verified(bundle,request,s->worker,false,s->message,sizeof(s->message));if(!text)goto fail;
    CmsReviewRun *r=cms_review_decode(text,s->message,sizeof(s->message));free(text);if(!r)goto fail;
    if(compare&&s->active){
        CmsReviewRun *a=s->runs[0];bool same=a->domain==r->domain&&a->rate==r->rate&&a->count==r->count;
        if(same)for(size_t i=0;i<a->count;i++)if(a->samples[i].tick!=r->samples[i].tick){same=false;break;}
        if(!same){cms_review_run_free(r);snprintf(s->message,sizeof(s->message),"Comparison needs the same recorded ticks and timebase");goto fail;}
    }else cms_review_close(c);
    cms_ui_controls_cancel(c);
    s->runs[s->count++]=r;s->active=true;s->epoch++;cms_review_seek(c,0);
    snprintf(s->message,sizeof(s->message),"Verified %s history: %.30s | %.80s",cms_review_status(r),r->reason,strcmp(r->notice,"none")?r->notice:"recorded samples only");return true;
fail:
    snprintf(c->command_system.message,sizeof(c->command_system.message),"Review: %.160s",s->message);return false;
}
bool cms_review_open_set(ConnectedMechanicsAppContext *c,const char *path) {
    if(!c||!path)return false;
    CmsReviewState *s=&c->review;CmsReviewRun *runs[CMS_REVIEW_RUNS]={0};size_t count=0;
    char outcomes[4][128]={{0}};size_t outcome_count=0;char message[192];cJSON *o=NULL;
    if(c->dynamic_edit_mode||c->rigid_edit_mode||cms_control_busy(c)||cms_control_world_candidate_pending(c)||core_queue_ring_size(&c->command_system.queue)) {
        snprintf(s->message,sizeof(s->message),"Finish draft or agent work before reviewing results");return false;
    }
    s->playing=false;connected_mechanics_sim_control_pause(c);
    if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_RUNNING)c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
    snprintf(s->message,sizeof(s->message),"Review set unavailable; current view retained");
    char *text=cms_review_verified(path,NULL,s->worker,true,s->message,sizeof(s->message));if(!text)goto fail;
    o=cJSON_Parse(text);free(text);if(!o)goto fail;
    const cJSON *error=cJSON_GetObjectItemCaseSensitive(o,"error");
    if(cJSON_IsString(error)){snprintf(s->message,sizeof(s->message),"%.170s",error->valuestring);goto fail;}
    const cJSON *schema=cJSON_GetObjectItemCaseSensitive(o,"schema"),*items=cJSON_GetObjectItemCaseSensitive(o,"runs");
    const cJSON *rows=cJSON_GetObjectItemCaseSensitive(o,"outcomes"),*notice=cJSON_GetObjectItemCaseSensitive(o,"message");
    if(!cJSON_IsString(schema)||strcmp(schema->valuestring,"cms_verified_review_set_v1")||!cJSON_IsArray(items)||
       cJSON_GetArraySize(items)<1||cJSON_GetArraySize(items)>4||!cJSON_IsArray(rows)||
       cJSON_GetArraySize(rows)<1||cJSON_GetArraySize(rows)>4||!cJSON_IsString(notice)||strlen(notice->valuestring)>=sizeof(message))goto fail;
    snprintf(message,sizeof(message),"%s",notice->valuestring);
    for(int i=0;i<cJSON_GetArraySize(rows);i++) {
        const cJSON *row=cJSON_GetArrayItem(rows,i);
        if(!cJSON_IsString(row)||strlen(row->valuestring)>=sizeof(outcomes[0]))goto fail;
        for(const char *q=row->valuestring;*q;q++)if((unsigned char)*q<32u)goto fail;
        snprintf(outcomes[outcome_count++],sizeof(outcomes[0]),"%s",row->valuestring);
    }
    for(int i=0;i<cJSON_GetArraySize(items);i++) {
        char *raw=cJSON_PrintUnformatted(cJSON_GetArrayItem(items,i));if(!raw)goto fail;
        CmsReviewRun *run=cms_review_decode(raw,s->message,sizeof(s->message));free(raw);if(!run)goto fail;
        runs[count++]=run;
        if(count>1) {
            CmsReviewRun *a=runs[0];if(a->domain!=run->domain||a->rate!=run->rate||a->count!=run->count)goto fail;
            for(size_t j=0;j<a->count;j++)if(a->samples[j].tick!=run->samples[j].tick)goto fail;
        }
    }
    cJSON_Delete(o);cms_review_close(c);
    for(size_t i=0;i<count;i++)s->runs[i]=runs[i];s->count=count;s->active=true;s->epoch++;
    memcpy(s->outcomes,outcomes,sizeof(outcomes));s->outcome_count=outcome_count;
    snprintf(s->message,sizeof(s->message),"%s",message);cms_review_seek(c,0);return true;
fail:
    cJSON_Delete(o);for(size_t i=0;i<count;i++)cms_review_run_free(runs[i]);
    snprintf(c->command_system.message,sizeof(c->command_system.message),"Review: %.160s",s->message);return false;
}
void cms_review_dialog(ConnectedMechanicsAppContext *c,bool compare) {
    if(c->review.library_count){if(compare){cms_review3d_compare(c);return;}char path[1024];if(cms_review_choose(2,path,sizeof(path))==1)(void)cms_review3d_open(c,path);return;}
    char bundle[1024],request[1024];c->review.playing=false;connected_mechanics_sim_control_pause(c);
    if(cms_review_choose(0,bundle,sizeof(bundle))!=1)return;
    char manifest[1200];snprintf(manifest,sizeof(manifest),"%s/review-set.json",bundle);
    if(access(manifest,F_OK)==0){(void)cms_review_open_set(c,manifest);return;}
    if(cms_review_choose(1,request,sizeof(request))!=1)return;
    (void)cms_review_open(c,bundle,request,compare);
}
#if !defined(__APPLE__)
int cms_review_choose(int kind,char *out,size_t cap){(void)kind;(void)out;(void)cap;return -1;}
#endif
