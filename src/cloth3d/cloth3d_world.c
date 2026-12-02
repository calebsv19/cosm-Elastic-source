#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static bool add_triangle(CmsCloth3dWorld *w,uint32_t a,uint32_t b,uint32_t c){
    if(w->triangle_count>=CMS_C3_TRIANGLES)return false;
    CmsCloth3dTriangle *t=&w->triangles[w->triangle_count++];t->v[0]=a;t->v[1]=b;t->v[2]=c;
    double h=w->source.span_m/(double)(w->source.grid-1),u1=((double)(b%w->source.grid)-(double)(a%w->source.grid))*h,v1=((double)(b/w->source.grid)-(double)(a/w->source.grid))*h;
    double u2=((double)(c%w->source.grid)-(double)(a%w->source.grid))*h,v2=((double)(c/w->source.grid)-(double)(a/w->source.grid))*h,det=u1*v2-u2*v1;
    if(fabs(det)<1e-12)return false;t->area_m2=fabs(det)*.5;
    t->du[1]=v2/det;t->du[2]=-v1/det;t->du[0]=-t->du[1]-t->du[2];
    t->dv[1]=-u2/det;t->dv[2]=u1/det;t->dv[0]=-t->dv[1]-t->dv[2];
    for(size_t k=0;k<3;k++)w->mass_kg[t->v[k]]+=w->source.density_kg_m2*t->area_m2/3;
    return true;
}
bool cms_c3_compile(const CmsCloth3dSource *s,CmsCloth3dWorld *out){
    if(!out||!cms_c3_source_valid(s))return false;
    CmsCloth3dWorld *w=calloc(1,sizeof(*w));if(!w)return false;w->source=*s;w->point_count=s->grid*s->grid;double h=s->span_m/(double)(s->grid-1);bool ok=false;
    for(uint32_t r=0;r<s->grid;r++)for(uint32_t c=0;c<s->grid;c++){
        uint32_t i=r*s->grid+c;w->rest[i]=(CmsVec3){(double)c*h-s->span_m*.5,s->top_y_m-(double)r*h,0};
        if(s->orientation)w->rest[i]=(CmsVec3){w->rest[i].x,s->top_y_m,-(double)r*h};
        w->position[i]=w->rest[i];double wave=s->wave_m*sin(3.141592653589793*(double)c/(double)(s->grid-1))*sin(3.141592653589793*(double)r/(double)(s->grid-1));
        if(s->orientation)w->position[i].y+=wave;else w->position[i].z+=wave;
    }
    for(uint32_t r=0;r<s->grid-1;r++)for(uint32_t c=0;c<s->grid-1;c++){
        uint32_t a=r*s->grid+c;if(!add_triangle(w,a,a+s->grid+1,a+1)||!add_triangle(w,a,a+s->grid,a+s->grid+1))goto done;
    }
    for(uint32_t i=0;i<w->triangle_count;i++)for(uint32_t j=i+1;j<w->triangle_count;j++){
        const CmsCloth3dTriangle *a=&w->triangles[i],*b=&w->triangles[j];
        for(size_t e=0;e<3;e++)for(size_t f=0;f<3;f++)if(a->v[e]==b->v[(f+1)%3]&&a->v[(e+1)%3]==b->v[f]){
            if(w->hinge_count>=CMS_C3_HINGES)goto done;CmsCloth3dHinge *k=&w->hinges[w->hinge_count++];k->v[0]=a->v[e];k->v[1]=a->v[(e+1)%3];k->v[2]=a->v[(e+2)%3];k->v[3]=b->v[(f+2)%3];
            CmsVec3 p[4],g[4];for(size_t n=0;n<4;n++)p[n]=w->rest[k->v[n]];
            if(!cms_c3_dihedral(p,&k->rest_rad,g))goto done;double l=cms_c3_length(cms_c3_sub(p[1],p[0]));k->weight=3*l*l/(a->area_m2+b->area_m2);
        }
    }
    for(uint32_t i=0;i<w->point_count;i++){
        bool fixed=s->anchors>0&&i<s->grid&&(s->anchors==2||i==0||i==s->grid-1);
        w->inverse_mass[i]=fixed?0:1/w->mass_kg[i];w->velocity[i]=fixed?(CmsVec3){0}:s->initial_velocity_m_s;
        if(s->plane_enabled&&w->position[i].y<s->plane_y_m+s->skin_m)goto done;
    }
    w->compiled=true;if(!cms_c3_measure(w))goto done;*out=*w;ok=true;
done:free(w);return ok;
}
bool cms_c3_measure(CmsCloth3dWorld *w){
    if(!w||!w->compiled||w->point_count>CMS_C3_POINTS||w->triangle_count>CMS_C3_TRIANGLES||w->hinge_count>CMS_C3_HINGES)return false;
    CmsCloth3dDiagnostics *d=&w->diagnostics;d->kinetic_j=d->elastic_j=d->gravity_j=0;d->warp_strain=d->weft_strain=d->shear_strain=d->bend_rad=0;d->minimum_area_m2=1e30;d->anchor_error_m=d->penetration_m=d->maximum_depth_m=d->normal_variation=0;d->contacts=0;
    d->worst_triangle=d->worst_hinge=0;double worst_strain=0;
    memset(w->normal,0,sizeof(w->normal));memset(w->anchor_force_n,0,sizeof(w->anchor_force_n));d->anchor_reaction_n=0;
    for(unsigned i=0;i<w->point_count;i++)if(w->inverse_mass[i]==0)w->anchor_force_n[i]=cms_c3_scale(cms_c3_add(cms_c3_scale(w->source.gravity_m_s2,w->mass_kg[i]),cms_c3_scale(w->source.load_pa,w->mass_kg[i]/w->source.density_kg_m2)),-1);
    double h=1./120/(double)w->source.substeps;
    for(uint32_t i=0;i<w->point_count;i++){
        if(!cms_c3_finite(w->position[i])||!cms_c3_finite(w->velocity[i])||!(w->mass_kg[i]>0))return false;
        d->kinetic_j+=.5*w->mass_kg[i]*cms_c3_dot(w->velocity[i],w->velocity[i]);d->gravity_j-=w->mass_kg[i]*cms_c3_dot(w->source.gravity_m_s2,w->position[i]);
        d->maximum_depth_m=fmax(d->maximum_depth_m,fabs(w->source.orientation?w->position[i].y-w->rest[i].y:w->position[i].z-w->rest[i].z));
        if(w->inverse_mass[i]==0)d->anchor_error_m=fmax(d->anchor_error_m,cms_c3_length(cms_c3_sub(w->position[i],w->rest[i])));
        if(w->source.plane_enabled){double gap=w->position[i].y-w->source.plane_y_m-w->source.skin_m;d->penetration_m=fmax(d->penetration_m,-gap);if(gap<=1e-9)d->contacts++;}
    }
    double stiffness[3]={w->source.warp_n_m,w->source.weft_n_m,w->source.shear_n_m};
    for(uint32_t i=0;i<w->triangle_count;i++){
        const CmsCloth3dTriangle *t=&w->triangles[i];CmsVec3 p[3],g[3];for(size_t k=0;k<3;k++){if(t->v[k]>=w->point_count)return false;p[k]=w->position[t->v[k]];}
        CmsVec3 n=cms_c3_cross(cms_c3_sub(p[1],p[0]),cms_c3_sub(p[2],p[0]));double area=.5*cms_c3_length(n);d->minimum_area_m2=fmin(d->minimum_area_m2,area);if(!(area>=.1*t->area_m2))return false;
        for(size_t k=0;k<3;k++)w->normal[t->v[k]]=cms_c3_add(w->normal[t->v[k]],n);
        for(unsigned f=0;f<3;f++){double value;if(!cms_c3_membrane(t,p,f,&value,g))return false;d->elastic_j+=.5*t->area_m2*stiffness[f]*value*value;for(unsigned j=0;j<3;j++)if(w->inverse_mass[t->v[j]]==0)w->anchor_force_n[t->v[j]]=cms_c3_sub(w->anchor_force_n[t->v[j]],cms_c3_scale(g[j],w->membrane_lambda[i][f]/(h*h)));double *res=f==0?&d->warp_strain:f==1?&d->weft_strain:&d->shear_strain;if(fabs(value)>*res)*res=fabs(value);if(fabs(value)>worst_strain){worst_strain=fabs(value);d->worst_triangle=i;}}
    }
    for(uint32_t i=0;i<w->hinge_count;i++){
        const CmsCloth3dHinge *k=&w->hinges[i];CmsVec3 p[4],g[4];for(size_t j=0;j<4;j++){if(k->v[j]>=w->point_count)return false;p[j]=w->position[k->v[j]];}double value;if(!cms_c3_dihedral(p,&value,g))return false;value-=k->rest_rad;if(fabs(value)>d->bend_rad){d->bend_rad=fabs(value);d->worst_hinge=i;}d->elastic_j+=.5*w->source.bend_nm*k->weight*value*value;for(unsigned j=0;j<4;j++)if(w->inverse_mass[k->v[j]]==0)w->anchor_force_n[k->v[j]]=cms_c3_sub(w->anchor_force_n[k->v[j]],cms_c3_scale(g[j],w->bend_lambda[i]/(h*h)));
    }
    for(uint32_t i=0;i<w->point_count;i++){double l=cms_c3_length(w->normal[i]);if(!(l>1e-12))return false;w->normal[i]=cms_c3_scale(w->normal[i],1/l);d->normal_variation=fmax(d->normal_variation,cms_c3_length(cms_c3_sub(w->normal[i],w->source.orientation?(CmsVec3){0,-1,0}:(CmsVec3){0,0,1})));}
    for(unsigned i=0;i<w->point_count;i++)d->anchor_reaction_n=fmax(d->anchor_reaction_n,cms_c3_length(w->anchor_force_n[i]));
    d->total_j=d->kinetic_j+d->elastic_j+d->gravity_j;return isfinite(d->total_j)&&d->anchor_error_m<=1e-12&&d->penetration_m<=1e-10;
}
bool cms_c3_world_valid(const CmsCloth3dWorld *w){
    if(!w||!w->compiled||!cms_c3_source_valid(&w->source)||w->point_count!=w->source.grid*w->source.grid||w->triangle_count!=2*(w->source.grid-1)*(w->source.grid-1)||w->hinge_count!=3*(w->source.grid-1)*(w->source.grid-1)-2*(w->source.grid-1)||!isfinite(w->time_s)||w->time_s<0)return false;
    const CmsCloth3dDiagnostics *d=&w->diagnostics;
    if(d->worst_triangle>=w->triangle_count||d->worst_hinge>=w->hinge_count||d->contacts>w->point_count||d->work>w->source.work_limit)return false;
#define FINITE(field) if(!isfinite(d->field))return false
    FINITE(kinetic_j);FINITE(elastic_j);FINITE(gravity_j);FINITE(total_j);
    FINITE(warp_strain);FINITE(weft_strain);FINITE(shear_strain);FINITE(bend_rad);FINITE(minimum_area_m2);
    FINITE(maximum_depth_m);FINITE(anchor_error_m);FINITE(penetration_m);FINITE(normal_variation);FINITE(anchor_reaction_n);
    FINITE(damping_loss_j);FINITE(external_work_j);FINITE(integration_defect_j);FINITE(projection_position_work_j);FINITE(projection_velocity_work_j);
    FINITE(contact_position_work_j);FINITE(contact_velocity_loss_j);FINITE(contact_impulse_ns);FINITE(ledger_residual_j);
#undef FINITE
    for(uint32_t i=0;i<w->point_count;i++)if(!isfinite(w->mass_kg[i])||!(w->mass_kg[i]>0)||!isfinite(w->inverse_mass[i])||w->inverse_mass[i]<0||!cms_c3_finite(w->rest[i])||!cms_c3_finite(w->position[i])||!cms_c3_finite(w->velocity[i])||!isfinite(w->contact_lambda[i])||w->contact_lambda[i]<0)return false;
    for(uint32_t i=0;i<w->triangle_count;i++)for(size_t f=0;f<3;f++)if(!isfinite(w->membrane_lambda[i][f]))return false;
    for(uint32_t i=0;i<w->hinge_count;i++)if(!isfinite(w->bend_lambda[i]))return false;
    CmsCloth3dWorld *p=malloc(sizeof(*p));if(!p)return false;*p=*w;bool valid=cms_c3_measure(p);free(p);return valid;
}
