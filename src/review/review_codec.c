#include "connected_mechanics_sim/review/review.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool str(const cJSON *o,const char *key,char *out,size_t cap) {
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsString(v)||!v->valuestring||strlen(v->valuestring)>=cap)return false;
    for(const char *p=v->valuestring;*p;p++)if((unsigned char)*p<32u)return false;
    snprintf(out,cap,"%s",v->valuestring);return true;
}
static bool number(const cJSON *o,const char *key,double *out) {
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>1e12)return false;
    *out=v->valuedouble;return true;
}
static bool integer(const cJSON *o,const char *key,uint64_t *out) {
    char s[24];if(!str(o,key,s,sizeof(s))||!s[0]||(s[0]=='0'&&s[1]))return false;
    uint64_t n=0;for(size_t i=0;s[i];i++) {
        if(s[i]<'0'||s[i]>'9'||n>UINT64_MAX/10u)return false;
        uint64_t d=(uint64_t)(s[i]-'0');if(n*10u>UINT64_MAX-d)return false;n=n*10u+d;
    }*out=n;return true;
}
static bool vector(const cJSON *o,const char *key,double *out,int count) {
    const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=count)return false;
    for(int i=0;i<count;i++){const cJSON *v=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>1e6)return false;
        out[i]=v->valuedouble;
    }return true;
}
static bool hash(const char *s){if(strlen(s)!=64)return false;for(size_t i=0;i<64;i++)if(!((s[i]>='0'&&s[i]<='9')||(s[i]>='a'&&s[i]<='f')))return false;return true;}
void cms_review_run_free(CmsReviewRun *r){if(r){free(r->samples);free(r->samples3d);free(r);}}
CmsReviewRun *cms_review_decode(const char *text,char *error,size_t cap) {
    const char *end=NULL;cJSON *o=cJSON_ParseWithOpts(text,&end,1);CmsReviewRun *r=NULL;
    if(o&&cJSON_IsString(cJSON_GetObjectItemCaseSensitive(o,"error"))) {
        snprintf(error,cap,"%.170s",cJSON_GetObjectItemCaseSensitive(o,"error")->valuestring);goto done;
    }
    snprintf(error,cap,"Verified review data was malformed; current view retained");
    char schema[40];if(!o||!str(o,"schema",schema,sizeof(schema))||(strcmp(schema,"cms_verified_review_v1")&&strcmp(schema,"cms_verified_review_edge_v1")&&strcmp(schema,"cms_verified_review_oblique_v1")&&strcmp(schema,"cms_verified_review_centre_v1")))goto done;
    r=calloc(1,sizeof(*r));if(!r)goto done;r->centre=!strcmp(schema,"cms_verified_review_centre_v1");r->oblique=r->centre||!strcmp(schema,"cms_verified_review_oblique_v1");r->edge=r->oblique||!strcmp(schema,"cms_verified_review_edge_v1");
    if(!str(o,"request_id",r->id,sizeof(r->id))||!r->id[0]||
       !str(o,"request_sha256",r->request_sha,sizeof(r->request_sha))||!hash(r->request_sha)||
       !str(o,"seal_sha256",r->seal_sha,sizeof(r->seal_sha))||!hash(r->seal_sha)||
       !str(o,"reason",r->reason,sizeof(r->reason))||!str(o,"notice",r->notice,sizeof(r->notice))||
       !integer(o,"domain",&r->domain)||r->domain==0||!integer(o,"rate",&r->rate)||r->rate==0||r->rate>1000000000u||
       !integer(o,"end_tick",&r->end_tick)||r->end_tick>r->rate*2u||r->end_tick==0||
       !integer(o,"accepted_tick",&r->accepted_tick)||r->accepted_tick>r->end_tick||
       !number(o,"height",&r->height)||r->height<1.3||r->height>1.5||
       !number(o,"speed",&r->speed)||r->speed<.3||r->speed>.6||
       !number(o,"young",&r->young)||r->young<500||r->young>1500)goto fail;
    const cJSON *complete=cJSON_GetObjectItemCaseSensitive(o,"complete"),*contact=cJSON_GetObjectItemCaseSensitive(o,"contact");
    if(!cJSON_IsBool(complete)||!cJSON_IsBool(contact))goto fail;
    r->complete=cJSON_IsTrue(complete);r->contact=cJSON_IsTrue(contact);
    if(r->complete!=(r->accepted_tick==r->end_tick)||(strcmp(r->reason,"completed")==0)!=r->complete)goto fail;
    if(r->edge){if(!cms_review_edge_header(o,r)||(r->oblique&&!cms_review_oblique_header(o,r)))goto fail;}else r->failed=!r->complete&&!strcmp(r->reason,"solver_fault");
    const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,"samples");int n=cJSON_GetArraySize(a);
    if(!cJSON_IsArray(a)||n<1||n>(int)CMS_REVIEW_SAMPLES)goto fail;
    r->count=(size_t)n;r->samples=calloc(r->count,sizeof(*r->samples));if(!r->samples)goto fail;
    for(size_t i=0;i<r->count;i++) {
        const cJSON *v=cJSON_GetArrayItem(a,(int)i);CmsReviewSample *s=&r->samples[i];
        if(!integer(v,"tick",&s->tick)||(i==0?s->tick!=0:s->tick<=r->samples[i-1].tick)||
           s->tick>r->accepted_tick||!vector(v,"disc",s->disc,3)||!vector(v,"cloth",s->cloth,r->centre?10:r->edge?8:6)||
           !number(v,"energy",&s->energy)||!number(v,"impulse",&s->impulse))goto fail;
        if(r->edge&&!cms_review_edge_sample(v,s,r->contact))goto fail;
        if(r->oblique&&!cms_review_oblique_sample(v,s))goto fail;
    }
    if(r->samples[r->count-1].tick!=r->accepted_tick)goto fail;
    error[0]=0;goto done;
fail:cms_review_run_free(r);r=NULL;
done:cJSON_Delete(o);return r;
}
