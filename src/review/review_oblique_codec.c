#include "connected_mechanics_sim/review/review.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <math.h>
static bool vector(const cJSON *o,const char *name,double *out,int n) {
    const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,name);
    if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=n)return false;
    for(int i=0;i<n;i++){const cJSON *v=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>1e6)return false;
        out[i]=v->valuedouble;
    }return true;
}
bool cms_review_oblique_header(const cJSON *o,CmsReviewRun *r) {
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,"horizontal_speed");
    if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||fabs(v->valuedouble)>.15||fabs(r->offset)>.15)return false;
    r->horizontal_speed=v->valuedouble;return true;
}
bool cms_review_oblique_sample(const cJSON *o,CmsReviewSample *s) {
    if(!vector(o,"disc_velocity",s->disc_velocity,2)||!vector(o,"edge_velocity",s->edge_velocity,2)||
       !vector(o,"endpoint_velocities",s->endpoint_velocities,4)||!vector(o,"normal_impulse",s->normal_impulse,2))return false;
    if(s->disc_velocity[1]!=s->disc[2])return false;
    for(int k=0;k<2;k++) {
        if(fabs(s->endpoint_impulses[k]+s->endpoint_impulses[k+2]-s->normal_impulse[k])>1e-12)return false;
        if(fabs(s->weights[0]*s->endpoint_velocities[k]+s->weights[1]*s->endpoint_velocities[k+2]-s->edge_velocity[k])>1e-12)return false;
    }
    return fabs(s->normal_impulse[0]*s->normal[1]-s->normal_impulse[1]*s->normal[0])<=1e-12;
}
