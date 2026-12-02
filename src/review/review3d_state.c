#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef CMS_REVIEW3D_HELPER
#define CMS_REVIEW3D_HELPER "tools/scheduled3d_review.py"
#endif
void cms_review3d_examples(ConnectedMechanicsAppContext *c){
 const char *path=getenv("CONNECTED_MECHANICS_REVIEW3D_CATALOG");
 char source[2048];
 if(!path||!path[0]){
  snprintf(source,sizeof(source),"%s",CMS_REVIEW3D_HELPER);
  char *slash=strrchr(source,'/');if(slash)*slash=0;
  size_t used=strlen(source);snprintf(source+used,sizeof(source)-used,"/../config/review_3d.json");path=source;
 }
 char canonical[4096];
 if(!realpath(path,canonical)||!cms_review3d_open(c,canonical)){
  snprintf(c->command_system.message,sizeof(c->command_system.message),"3D examples unavailable: %.130s",c->review.message[0]?c->review.message:"bundled catalog missing");
 }
}
static size_t find(const CmsReviewRun *r,uint64_t tick){for(size_t i=0;i<r->count;i++)if(r->samples[i].tick==tick)return i;return r->count;}
void cms_review3d_fit(ConnectedMechanicsAppContext *c){(void)core_viewport3d_state_init(&c->review.camera3d,(CoreViewport3DVec3d){0,.5,.32},(CoreViewport3DOrientation){.7,2.441592653589793},1,.2,12);}
void cms_review3d_compare(ConnectedMechanicsAppContext *c){
 CmsReviewState *s=&c->review;if(!s->library_count)return;s->playing=false;
 if(s->comparing){s->comparing=false;s->count=1;return;}
 CmsReviewRun *r=s->runs[0];CmsReviewRun *best=NULL;
 for(size_t i=0;i<s->library_count;i++){CmsReviewRun *v=s->library[i];if(v->contact!=r->contact&&v->domain==r->domain&&v->rate==r->rate&&v->end_tick==r->end_tick){if(!best||v->count>best->count)best=v;}}
 if(!best){snprintf(s->message,sizeof(s->message),"No opposite-contact history at this timebase/horizon");return;}
 s->runs[1]=best;s->count=2;s->comparing=true;snprintf(s->message,sizeof(s->message),"Comparison uses matching physical ticks only; missing samples are unavailable");
}
void cms_review3d_select(ConnectedMechanicsAppContext *c,size_t selected){
 CmsReviewState *s=&c->review;if(selected>=s->library_count)return;uint64_t tick=s->count?s->runs[0]->samples[s->index].tick:0;bool compare=s->comparing;
 s->selected=selected;s->runs[0]=s->library[selected];s->count=1;s->comparing=false;
 size_t index=find(s->runs[0],tick);cms_review_seek(c,index<s->runs[0]->count?index:0);
 snprintf(s->message,sizeof(s->message),"Sealed %s | recorded samples only; 0.1x playback | source XYZ meters, Y up",s->runs[0]->label);
 if(compare)cms_review3d_compare(c);
}
void cms_review3d_copy(ConnectedMechanicsAppContext *c,CmsReviewFrame *out){
 CmsReviewState *s=&c->review;out->library_count=s->library_count;out->selected=s->selected;out->comparing=s->comparing;out->camera3d=s->camera3d;
 for(size_t i=0;i<s->library_count;i++)snprintf(out->library_labels[i],sizeof(out->library_labels[i]),"%s",s->library[i]->label);
 for(size_t i=0;i<s->count;i++){size_t index=find(s->runs[i],out->tick);out->sample_available[i]=index<s->runs[i]->count;if(out->sample_available[i]){out->sample3d[i]=s->runs[i]->samples3d[index];out->sample[i]=s->runs[i]->samples[index];}}
}
bool cms_review3d_open(ConnectedMechanicsAppContext *c,const char *path){
 if(!c||!path)return false;CmsReviewState *s=&c->review;CmsReviewRun *runs[8]={0};size_t count=0;cJSON *o=NULL;
 if(c->dynamic_edit_mode||c->rigid_edit_mode||cms_control_busy(c)||cms_control_world_candidate_pending(c)||core_queue_ring_size(&c->command_system.queue)){snprintf(s->message,sizeof(s->message),"Finish draft or agent work before reviewing results");return false;}
 s->playing=false;connected_mechanics_sim_control_pause(c);
 char *raw=cms_review_verified(path,NULL,NULL,2,s->message,sizeof(s->message));if(!raw)return false;
 const char *end=NULL;o=cJSON_ParseWithOpts(raw,&end,1);free(raw);if(!o)goto fail;
 const cJSON *error=cJSON_GetObjectItemCaseSensitive(o,"error");if(cJSON_IsString(error)){snprintf(s->message,sizeof(s->message),"%.170s",error->valuestring);goto done;}
 const cJSON *schema=cJSON_GetObjectItemCaseSensitive(o,"schema"),*frame=cJSON_GetObjectItemCaseSensitive(o,"source_frame"),*transform=cJSON_GetObjectItemCaseSensitive(o,"display_transform"),*profile=cJSON_GetObjectItemCaseSensitive(o,"profile"),*anchor=cJSON_GetObjectItemCaseSensitive(o,"anchors"),*tri=cJSON_GetObjectItemCaseSensitive(o,"nominated_triangle"),*adapter=cJSON_GetObjectItemCaseSensitive(o,"review_adapter_sha256");
 if(!cJSON_IsString(schema)||strcmp(schema->valuestring,"cms_verified_review3d_catalog_v1")||!cJSON_IsString(profile)||strcmp(profile->valuestring,"sphere_patch_scheduled_v1")||!cJSON_IsString(frame)||strcmp(frame->valuestring,"xyz_m_y_up")||!cJSON_IsString(transform)||strcmp(transform->valuestring,"x,-z,y")||!cJSON_IsNumber(tri)||tri->valuedouble!=10||!cJSON_IsString(adapter)||strlen(adapter->valuestring)!=64||!cJSON_IsArray(anchor)||cJSON_GetArraySize(anchor)!=5)goto fail;
 for(int i=0;i<5;i++){const cJSON *v=cJSON_GetArrayItem(anchor,i);if(!cJSON_IsNumber(v)||v->valuedouble!=i)goto fail;}
 const cJSON *array=cJSON_GetObjectItemCaseSensitive(o,"runs");int n=cJSON_GetArraySize(array);if(!cJSON_IsArray(array)||n<1||n>8)goto fail;
 for(int i=0;i<n;i++){CmsReviewRun *r=cms_review3d_decode_run(cJSON_GetArrayItem(array,i));if(!r)goto fail;for(size_t j=0;j<count;j++)if(!strcmp(r->label,runs[j]->label)){cms_review_run_free(r);goto fail;}runs[count++]=r;}
 cJSON_Delete(o);cms_review_close(c);for(size_t i=0;i<count;i++)s->library[i]=runs[i];s->library_count=count;s->active=true;s->epoch++;s->count=0;s->index=0;cms_review3d_fit(c);cms_review3d_select(c,0);return true;
fail:snprintf(s->message,sizeof(s->message),"Malformed/unverified 3D catalog; accepted view retained");
done:cJSON_Delete(o);for(size_t i=0;i<count;i++)cms_review_run_free(runs[i]);return false;
}
