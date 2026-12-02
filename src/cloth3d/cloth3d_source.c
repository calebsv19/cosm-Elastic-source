#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
void cms_c3_source_default(CmsCloth3dSource *s,unsigned preset){
    if(!s)return;memset(s,0,sizeof(*s));
    s->version=1;s->grid=5;s->anchors=1;s->substeps=8;s->iterations=12;s->work_limit=200000;
    s->span_m=.3;s->top_y_m=.32;s->density_kg_m2=.1;s->warp_n_m=50;s->weft_n_m=50;s->shear_n_m=20;s->bend_nm=.00005;s->drag_per_s=1;
    s->gravity_m_s2.y=-9.81;s->wave_m=.006;s->skin_m=.002;
    if(preset==1){s->orientation=1;s->anchors=0;s->top_y_m=.12;s->wave_m=0;s->plane_enabled=true;s->drag_per_s=0;}
}
static bool range(double x,double lo,double hi){return isfinite(x)&&x>=lo&&x<=hi;}
bool cms_c3_source_valid(const CmsCloth3dSource *s){
    return s&&s->version==1&&(s->grid==5||s->grid==9)&&s->orientation<=1&&s->anchors<=2&&s->substeps>=1&&s->substeps<=32&&s->iterations>=1&&s->iterations<=32&&s->work_limit>=1&&s->work_limit<=200000&&
    range(s->span_m,.1,1)&&range(s->top_y_m,-.5,5)&&range(s->density_kg_m2,.01,10)&&range(s->warp_n_m,1,5000)&&range(s->weft_n_m,1,5000)&&range(s->shear_n_m,1,5000)&&range(s->bend_nm,1e-7,.01)&&range(s->drag_per_s,0,20)&&
    cms_c3_finite(s->gravity_m_s2)&&cms_c3_length(s->gravity_m_s2)<=100&&cms_c3_finite(s->load_pa)&&cms_c3_length(s->load_pa)<=1&&cms_c3_finite(s->initial_velocity_m_s)&&cms_c3_length(s->initial_velocity_m_s)<=5&&range(s->wave_m,0,.02)&&range(s->plane_y_m,-5,5)&&range(s->skin_m,0,.01);
}
bool cms_c3_source_write(const CmsCloth3dSource *s,char *out,size_t cap,size_t *size){
    if(!out||!size||!cms_c3_source_valid(s))return false;
    int n=snprintf(out,cap,"cloth3d.version=1\ncloth3d.model=" CMS_C3_PROFILE "\ncloth3d.grid=%u\ncloth3d.orientation=%u\ncloth3d.anchors=%u\ncloth3d.work=%u,%u,%u\ncloth3d.geometry=%.17g,%.17g,%.17g\ncloth3d.material=%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\ncloth3d.gravity=%.17g,%.17g,%.17g\ncloth3d.load=%.17g,%.17g,%.17g\ncloth3d.velocity=%.17g,%.17g,%.17g\ncloth3d.plane=%u,%.17g,%.17g\ncloth3d.end=1\n",s->grid,s->orientation,s->anchors,s->substeps,s->iterations,s->work_limit,s->span_m,s->top_y_m,s->wave_m,s->density_kg_m2,s->warp_n_m,s->weft_n_m,s->shear_n_m,s->bend_nm,s->drag_per_s,s->gravity_m_s2.x,s->gravity_m_s2.y,s->gravity_m_s2.z,s->load_pa.x,s->load_pa.y,s->load_pa.z,s->initial_velocity_m_s.x,s->initial_velocity_m_s.y,s->initial_velocity_m_s.z,s->plane_enabled?1u:0u,s->plane_y_m,s->skin_m);
    if(n<0||(size_t)n>=cap)return false;*size=(size_t)n;return true;
}
bool cms_c3_source_parse(const char *text,CmsCloth3dSource *out){
    if(!text||!out)return false;CmsCloth3dSource s={0};unsigned plane=0;int end=0;
    int count=sscanf(text,"cloth3d.version=%u\ncloth3d.model=" CMS_C3_PROFILE "\ncloth3d.grid=%u\ncloth3d.orientation=%u\ncloth3d.anchors=%u\ncloth3d.work=%u,%u,%u\ncloth3d.geometry=%lf,%lf,%lf\ncloth3d.material=%lf,%lf,%lf,%lf,%lf,%lf\ncloth3d.gravity=%lf,%lf,%lf\ncloth3d.load=%lf,%lf,%lf\ncloth3d.velocity=%lf,%lf,%lf\ncloth3d.plane=%u,%lf,%lf\ncloth3d.end=1\n%n",&s.version,&s.grid,&s.orientation,&s.anchors,&s.substeps,&s.iterations,&s.work_limit,&s.span_m,&s.top_y_m,&s.wave_m,&s.density_kg_m2,&s.warp_n_m,&s.weft_n_m,&s.shear_n_m,&s.bend_nm,&s.drag_per_s,&s.gravity_m_s2.x,&s.gravity_m_s2.y,&s.gravity_m_s2.z,&s.load_pa.x,&s.load_pa.y,&s.load_pa.z,&s.initial_velocity_m_s.x,&s.initial_velocity_m_s.y,&s.initial_velocity_m_s.z,&plane,&s.plane_y_m,&s.skin_m,&end);
    if(count!=28||end<=0||text[end]||plane>1)return false;s.plane_enabled=plane!=0;
    char canonical[2048];size_t bytes;
    if(!cms_c3_source_valid(&s) || !cms_c3_source_write(&s,canonical,sizeof(canonical),&bytes) || strcmp(text,canonical))return false;*out=s;return true;
}
