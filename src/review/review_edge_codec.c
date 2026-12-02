#include "connected_mechanics_sim/review/review.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <math.h>
#include <string.h>
static bool vector(const cJSON *a,double *out,int n) {
    if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=n)return false;
    for(int i=0;i<n;i++){const cJSON *v=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>1e6)return false;
        out[i]=v->valuedouble;
    }return true;
}
static bool scalar(const cJSON *a,double *out) {
    if(!cJSON_IsNumber(a)||!isfinite(a->valuedouble)||fabs(a->valuedouble)>1e6)return false;
    *out=a->valuedouble;return true;
}
static bool ids(const cJSON *a,const int *expected,int n) {
    double values[4];if(n>4||!vector(a,values,n))return false;
    for(int i=0;i<n;i++)if(values[i]!=(double)expected[i])return false;return true;
}
static bool hash(const cJSON *v) {
    if(!cJSON_IsString(v)||strlen(v->valuestring)!=64)return false;
    for(const char *p=v->valuestring;*p;p++)if(!((*p>='0'&&*p<='9')||(*p>='a'&&*p<='f')))return false;return true;
}
bool cms_review_edge_header(const cJSON *o,CmsReviewRun *r) {
    const cJSON *status=cJSON_GetObjectItemCaseSensitive(o,"status"),*m=cJSON_GetObjectItemCaseSensitive(o,"mesh");
    if(!cJSON_IsString(status)||!cJSON_IsObject(m)||
       !scalar(cJSON_GetObjectItemCaseSensitive(o,"offset"),&r->offset)||fabs(r->offset)>.6||
       !hash(cJSON_GetObjectItemCaseSensitive(o,"saved_verifier_sha256"))||
       !hash(cJSON_GetObjectItemCaseSensitive(o,"review_verifier_sha256")))return false;
    const char *s=status->valuestring;r->failed=!strcmp(s,"failed");
    if(r->complete?strcmp(s,"complete")!=0:r->failed?strcmp(r->reason,"solver_fault")||!strcmp(r->notice,"none"):
        strcmp(s,"partial")||strcmp(r->reason,"wall_budget"))return false;
    const cJSON *points=cJSON_GetObjectItemCaseSensitive(m,"point_ids");
    int point_count=r->centre?5:4;
    if(!cJSON_IsArray(points)||cJSON_GetArraySize(points)!=point_count)return false;
    const char *names[]={"1","2","3","4","5"};
    for(int i=0;i<point_count;i++){const cJSON *v=cJSON_GetArrayItem(points,i);if(!cJSON_IsString(v)||strcmp(v->valuestring,names[i]))return false;}
    const cJSON *triangles=cJSON_GetObjectItemCaseSensitive(m,"triangles"),*edges=cJSON_GetObjectItemCaseSensitive(m,"boundary_edges");
    const int triangle[2][3]={{0,1,3},{0,3,2}},centre[4][3]={{0,1,4},{1,3,4},{3,2,4},{2,0,4}},boundary[4][2]={{0,1},{1,3},{3,2},{2,0}};
    if(!cJSON_IsArray(triangles)||cJSON_GetArraySize(triangles)!=(r->centre?4:2)||!cJSON_IsArray(edges)||cJSON_GetArraySize(edges)!=4)return false;
    for(int i=0;i<(r->centre?4:2);i++)if(!ids(cJSON_GetArrayItem(triangles,i),r->centre?centre[i]:triangle[i],3))return false;
    if(r->centre){
        const cJSON *policy=cJSON_GetObjectItemCaseSensitive(m,"mass_policy");double masses[5];
        if(!cJSON_IsString(policy)||strcmp(policy->valuestring,"uniform_area_lumped_4kg_v1")||
           !vector(cJSON_GetObjectItemCaseSensitive(m,"point_masses_kg"),masses,5))return false;
        for(int i=0;i<5;i++)if(masses[i]!=(i==4?4.0/3.0:2.0/3.0))return false;
    }
    for(int i=0;i<4;i++)if(!ids(cJSON_GetArrayItem(edges,i),boundary[i],2))return false;
    const int contact[]={2,3},fixed[]={0,1};
    return ids(cJSON_GetObjectItemCaseSensitive(m,"contact_edge"),contact,2)&&ids(cJSON_GetObjectItemCaseSensitive(m,"fixed_points"),fixed,2);
}
bool cms_review_edge_sample(const cJSON *o,CmsReviewSample *s,bool contact) {
    const cJSON *e=cJSON_GetObjectItemCaseSensitive(o,"edge"),*count=cJSON_GetObjectItemCaseSensitive(e,"contact_count");
    if(!cJSON_IsObject(e)||!vector(cJSON_GetObjectItemCaseSensitive(e,"weights"),s->weights,2)||
       !vector(cJSON_GetObjectItemCaseSensitive(e,"endpoint_impulses"),s->endpoint_impulses,4)||
       !vector(cJSON_GetObjectItemCaseSensitive(e,"witness"),s->witness,2)||
       !vector(cJSON_GetObjectItemCaseSensitive(e,"normal"),s->normal,2)||
       !scalar(cJSON_GetObjectItemCaseSensitive(e,"gap_m"),&s->gap)||
       !scalar(cJSON_GetObjectItemCaseSensitive(e,"work_j"),&s->work)||!cJSON_IsString(count))return false;
    const char *v=count->valuestring;if(!v[0]||(v[0]=='0'&&v[1]))return false;
    uint64_t n=0;for(const char *p=v;*p;p++){if(*p<'0'||*p>'9'||n>120)return false;n=n*10u+(uint64_t)(*p-'0');}
    if(n>120)return false;s->contacts=n;
    if(contact&&s->tick>0){if(s->weights[0]<0||s->weights[1]<0||fabs(s->weights[0]+s->weights[1]-1)>1e-12||fabs(hypot(s->normal[0],s->normal[1])-1)>1e-12||s->gap<-.012)return false;}
    else if(s->contacts!=0||s->impulse!=0||s->work!=0||s->weights[0]!=0||s->weights[1]!=0)return false;
    if(fabs(s->endpoint_impulses[1]+s->endpoint_impulses[3]-s->impulse)>1e-12)return false;
    return true;
}
const char *cms_review_status(const CmsReviewRun *r){return r->complete?"Complete":r->failed?"FAILED":"PARTIAL";}
