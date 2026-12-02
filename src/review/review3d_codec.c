#include "connected_mechanics_sim/review/review3d.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool text(const cJSON *o,const char *k,char *out,size_t cap){const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,k);if(!cJSON_IsString(v)||!v->valuestring||strlen(v->valuestring)>=cap)return false;for(const char *p=v->valuestring;*p;p++)if((unsigned char)*p<32u)return false;snprintf(out,cap,"%s",v->valuestring);return true;}
static bool number(const cJSON *o,const char *k,double *out){const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,k);if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>1e6)return false;*out=v->valuedouble;return true;}
static bool integer(const cJSON *o,const char *k,uint64_t *out){double x;if(!number(o,k,&x)||x<0||x>120||floor(x)!=x)return false;*out=(uint64_t)x;return true;}
static bool boolean(const cJSON *o,const char *k,bool *out){const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,k);if(!cJSON_IsBool(v))return false;*out=cJSON_IsTrue(v);return true;}
static bool array(const cJSON *v,double *out,int n){if(!cJSON_IsArray(v)||cJSON_GetArraySize(v)!=n)return false;for(int i=0;i<n;i++){const cJSON *a=cJSON_GetArrayItem(v,i);if(!cJSON_IsNumber(a)||!isfinite(a->valuedouble)||fabs(a->valuedouble)>10)return false;out[i]=a->valuedouble;}return true;}
static bool vector(const cJSON *o,const char *k,double out[3]){return array(cJSON_GetObjectItemCaseSensitive(o,k),out,3);}
static bool vectors(const cJSON *o,const char *k,double (*out)[3],int n){const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,k);if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=n)return false;for(int i=0;i<n;i++)if(!array(cJSON_GetArrayItem(a,i),out[i],3))return false;return true;}
static bool hash(const char *s){if(strlen(s)!=64)return false;for(unsigned i=0;i<64;i++)if(!((s[i]>='0'&&s[i]<='9')||(s[i]>='a'&&s[i]<='f')))return false;return true;}
CmsReviewRun *cms_review3d_decode_run(const cJSON *o){
 CmsReviewRun *r=calloc(1,sizeof(*r));if(!r)return NULL;r->three_d=true;char status[16];
 if(!text(o,"label",r->label,sizeof(r->label))||!r->label[0]||!text(o,"request_id",r->id,sizeof(r->id))||!r->id[0]||
 !text(o,"request_sha256",r->request_sha,sizeof(r->request_sha))||!hash(r->request_sha)||!text(o,"seal_sha256",r->seal_sha,sizeof(r->seal_sha))||!hash(r->seal_sha)||
 !text(o,"reason",r->reason,sizeof(r->reason))||!text(o,"failure_claim",r->notice,sizeof(r->notice))||!text(o,"status",status,sizeof(status))||
 !integer(o,"domain",&r->domain)||r->domain!=3||!integer(o,"rate",&r->rate)||r->rate!=120||!integer(o,"end_tick",&r->end_tick)||!r->end_tick||r->end_tick>24||r->end_tick%2||
 !integer(o,"accepted_tick",&r->accepted_tick)||r->accepted_tick>r->end_tick||r->accepted_tick%2||!boolean(o,"contact",&r->contact))goto fail;
 r->complete=!strcmp(status,"complete");r->failed=!strcmp(status,"failed");
 if((!r->complete&&!r->failed&&strcmp(status,"partial"))||r->complete!=(r->accepted_tick==r->end_tick)||
 (r->complete?strcmp(r->reason,"horizon_reached"):r->failed?strncmp(r->reason,"injected_",9):strcmp(r->reason,"window_budget"))||
 strcmp(r->notice,r->failed?"declared_injected_notice_only":"none"))goto fail;
 const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,"samples");int n=cJSON_GetArraySize(a);if(!cJSON_IsArray(a)||n<1||n>13)goto fail;
 r->count=(size_t)n;r->samples=calloc(r->count,sizeof(*r->samples));r->samples3d=calloc(r->count,sizeof(*r->samples3d));if(!r->samples||!r->samples3d)goto fail;
 static const unsigned ids[3]={6,12,7};
 for(size_t i=0;i<r->count;i++){
  const cJSON *v=cJSON_GetArrayItem(a,(int)i);CmsReview3dSample *s=&r->samples3d[i];uint64_t *tick=&r->samples[i].tick;
  if(!integer(v,"tick",tick)||*tick>r->accepted_tick||*tick%2||(i&&*tick!=r->samples[i-1].tick+2)||
  !vector(v,"sphere_position",s->sphere)||!vector(v,"sphere_velocity",s->sphere_velocity)||!number(v,"radius",&s->radius)||s->radius!=.05||
  !vectors(v,"positions",s->positions,25)||!vectors(v,"velocities",s->velocities,25)||!number(v,"energy_j",&s->energy)||!number(v,"external_work_j",&s->external_work)||!number(v,"ledger_residual_j",&s->ledger)||
  !boolean(v,"contact_recorded",&s->recorded)||s->recorded!=(i>0)||!boolean(v,"geometry_available",&s->geometry)||s->geometry!=(r->contact&&i>0))goto fail;
  for(unsigned p=0;p<5;p++)if(fabs(s->positions[p][0]-(-.5+(double)p*.25))>1e-12||s->positions[p][1]!=.32||s->positions[p][2]!=0)goto fail;
  if(s->recorded){if(!boolean(v,"applied",&s->applied)||!number(v,"normal_impulse_ns",&s->impulse)||s->impulse<0||s->impulse>5||s->applied!=(s->impulse>0)||!vectors(v,"node_impulses_ns",s->impulses,3)||!number(v,"window_work_j",&s->window_work)||(!r->contact&&(s->applied||s->impulse!=0||s->window_work!=0)))goto fail;}
  if(s->geometry){
   char feature[16];if(!text(v,"feature",feature,sizeof(feature))||!vector(v,"closest",s->closest)||!vector(v,"normal",s->normal)||!vector(v,"weights",s->weights)||!number(v,"gap_m",&s->gap)||s->gap<-.01)goto fail;
   s->feature=!strcmp(feature,"face")?3u:!strcmp(feature,"edge")?2u:!strcmp(feature,"vertex")?1u:0u;
   double sum=0,length=0,distance=0;unsigned active=0;
   for(unsigned j=0;j<3;j++){if(s->weights[j]<0||s->weights[j]>1)goto fail;sum+=s->weights[j];active+=s->weights[j]>0;length+=s->normal[j]*s->normal[j];double d=s->closest[j]-s->sphere[j];distance+=d*d;double p=0;for(unsigned k=0;k<3;k++)p+=s->weights[k]*s->positions[ids[k]][j];if(fabs(p-s->closest[j])>1e-10)goto fail;}
   distance=sqrt(distance);if(active!=s->feature||fabs(sum-1)>1e-12||fabs(length-1)>1e-10||distance<=1e-12||fabs(s->gap-(distance-s->radius))>1e-10)goto fail;
   for(unsigned j=0;j<3;j++){if(fabs((s->closest[j]-s->sphere[j])/distance-s->normal[j])>1e-10)goto fail;for(unsigned k=0;k<3;k++)if(fabs(s->impulses[k][j]-s->weights[k]*s->impulse*s->normal[j])>1e-12)goto fail;}
  }
 }
 if(r->samples[r->count-1].tick!=r->accepted_tick)goto fail;r->begin_tick=r->samples[0].tick;return r;
fail:cms_review_run_free(r);return NULL;
}
