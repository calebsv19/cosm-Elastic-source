#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static double kinetic(const CmsCloth3dWorld *w){double e=0;for(uint32_t i=0;i<w->point_count;i++)e+=.5*w->mass_kg[i]*cms_c3_dot(w->velocity[i],w->velocity[i]);return e;}
static bool projection(CmsCloth3dWorld *w,const uint32_t *v,const CmsVec3 *g,size_t n,double value,double alpha,double *lambda){
    if(++w->diagnostics.work>w->source.work_limit)return false;
    double den=alpha;for(size_t i=0;i<n;i++)den+=w->inverse_mass[v[i]]*cms_c3_dot(g[i],g[i]);
    if(!isfinite(den)||!(den>0))return false;double dl=(-value-alpha**lambda)/den;if(!isfinite(dl))return false;*lambda+=dl;
    for(size_t i=0;i<n;i++)w->position[v[i]]=cms_c3_add(w->position[v[i]],cms_c3_scale(g[i],w->inverse_mass[v[i]]*dl));
    return true;
}
static bool membrane(CmsCloth3dWorld *w,uint32_t i,unsigned family,double dt){
    const CmsCloth3dTriangle *t=&w->triangles[i];CmsVec3 p[3],g[3];for(size_t k=0;k<3;k++)p[k]=w->position[t->v[k]];double value;
    if(!cms_c3_membrane(t,p,family,&value,g))return false;
    double k=family==0?w->source.warp_n_m:family==1?w->source.weft_n_m:w->source.shear_n_m;
    return projection(w,t->v,g,3,value,1/(k*t->area_m2*dt*dt),&w->membrane_lambda[i][family]);
}
static bool bend(CmsCloth3dWorld *w,uint32_t i,double dt){
    const CmsCloth3dHinge *k=&w->hinges[i];CmsVec3 p[4],g[4];for(size_t n=0;n<4;n++)p[n]=w->position[k->v[n]];double value;
    if(!cms_c3_dihedral(p,&value,g))return false;
    return projection(w,k->v,g,4,value-k->rest_rad,1/(w->source.bend_nm*k->weight*dt*dt),&w->bend_lambda[i]);
}
bool cms_c3_step(CmsCloth3dWorld *owner,double dt){
    if(!owner||!isfinite(dt)||dt<1e-6||dt>1./120||fabs(dt-1./120/(double)owner->source.substeps)>1e-15||!cms_c3_world_valid(owner)||owner->steps==UINT64_MAX)return false;
    CmsCloth3dWorld *w=malloc(sizeof(*w));if(!w)return false;*w=*owner;bool ok=false;CmsVec3 previous[CMS_C3_POINTS];memcpy(previous,w->position,sizeof(previous));
    CmsCloth3dDiagnostics history=w->diagnostics;double initial=history.total_j,oldk=history.kinetic_j,external=0;
    w->diagnostics.work=0;memset(w->membrane_lambda,0,sizeof(w->membrane_lambda));memset(w->bend_lambda,0,sizeof(w->bend_lambda));memset(w->contact_lambda,0,sizeof(w->contact_lambda));
    double retention=exp(-w->source.drag_per_s*dt);
    for(uint32_t i=0;i<w->point_count;i++)if(w->inverse_mass[i]>0)w->velocity[i]=cms_c3_scale(w->velocity[i],retention);
    double damping=oldk-kinetic(w);
    for(uint32_t i=0;i<w->point_count;i++)if(w->inverse_mass[i]>0){
        CmsVec3 acceleration=cms_c3_add(w->source.gravity_m_s2,cms_c3_scale(w->source.load_pa,1/w->source.density_kg_m2));
        w->velocity[i]=cms_c3_add(w->velocity[i],cms_c3_scale(acceleration,dt));w->position[i]=cms_c3_add(w->position[i],cms_c3_scale(w->velocity[i],dt));
        external+=cms_c3_dot(cms_c3_scale(w->source.load_pa,w->mass_kg[i]/w->source.density_kg_m2),cms_c3_sub(w->position[i],previous[i]));
    }
    /* Prediction may cross the plane; solve before enforcing accepted-halfspace
     * measurement. Measure noncontact energy separately from that guard. */
    bool contact=w->source.plane_enabled;w->source.plane_enabled=false;if(!cms_c3_measure(w))goto done;w->source.plane_enabled=contact;
    double predicted=w->diagnostics.total_j,predk=w->diagnostics.kinetic_j,predpot=w->diagnostics.elastic_j+w->diagnostics.gravity_j;
    double position_contact=0;w->diagnostics.contact_position_work_j=0;
    for(uint32_t iteration=0;iteration<w->source.iterations;iteration++){
        for(unsigned family=0;family<3;family++)for(uint32_t j=0;j<w->triangle_count;j++){
            uint32_t i=(iteration+family)%2?w->triangle_count-1-j:j;if(!membrane(w,i,family,dt))goto done;
        }
        for(uint32_t j=0;j<w->hinge_count;j++){uint32_t i=iteration%2?w->hinge_count-1-j:j;if(!bend(w,i,dt))goto done;}
        if(contact){
            /* Energy immediately before plane projection must allow penetration. */
            w->source.plane_enabled=false;if(!cms_c3_measure(w))goto done;w->source.plane_enabled=true;
            double before=w->diagnostics.elastic_j+w->diagnostics.gravity_j;
            for(uint32_t i=0;i<w->point_count;i++){
                if(++w->diagnostics.work>w->source.work_limit)goto done;double gap=w->position[i].y-w->source.plane_y_m-w->source.skin_m;
                if(w->inverse_mass[i]==0){if(gap<0)goto done;continue;}
                double old=w->contact_lambda[i],next=fmax(0,old-gap/w->inverse_mass[i]);w->contact_lambda[i]=next;w->position[i].y+=w->inverse_mass[i]*(next-old);
            }
            if(!cms_c3_measure(w))goto done;position_contact+=w->diagnostics.elastic_j+w->diagnostics.gravity_j-before;
        }
    }
    if(!cms_c3_measure(w))goto done;double postpot=w->diagnostics.elastic_j+w->diagnostics.gravity_j;
    for(uint32_t i=0;i<w->point_count;i++)if(w->inverse_mass[i]>0)w->velocity[i]=cms_c3_scale(cms_c3_sub(w->position[i],previous[i]),1/dt);
    double projectedk=kinetic(w),contact_free_k=0,loss=0,impulse=0;
    for(unsigned i=0;i<w->point_count;i++){CmsVec3 v=w->velocity[i];if(contact && w->inverse_mass[i]>0){double delta=w->inverse_mass[i]*w->contact_lambda[i]/dt;v.y-=delta;impulse+=w->mass_kg[i]*delta;}contact_free_k+=.5*w->mass_kg[i]*cms_c3_dot(v,v);}
    if(contact)for(uint32_t i=0;i<w->point_count;i++)if(w->inverse_mass[i]>0&&w->position[i].y-w->source.plane_y_m-w->source.skin_m<=1e-9&&w->velocity[i].y<0){double v=w->velocity[i].y;impulse-=w->mass_kg[i]*v;w->velocity[i].y=0;}
    (void)projectedk;loss=contact_free_k-kinetic(w);
    w->steps++;w->time_s+=dt;if(!cms_c3_measure(w))goto done;
    CmsCloth3dDiagnostics *d=&w->diagnostics;
    d->damping_loss_j=history.damping_loss_j+damping;d->external_work_j=history.external_work_j+external;
    double defect=predicted-initial-external+damping,poswork=postpot-predpot-position_contact,velwork=contact_free_k-predk;
    d->integration_defect_j=history.integration_defect_j+defect;d->projection_position_work_j=history.projection_position_work_j+poswork;d->projection_velocity_work_j=history.projection_velocity_work_j+velwork;
    d->contact_position_work_j=history.contact_position_work_j+position_contact;d->contact_velocity_loss_j=history.contact_velocity_loss_j+loss;d->contact_impulse_ns=history.contact_impulse_ns+impulse;
    d->ledger_residual_j=history.ledger_residual_j+d->total_j-initial-external+damping-defect-poswork-velwork-position_contact+loss;
    if(!isfinite(d->ledger_residual_j)||fabs(d->ledger_residual_j)>1e-10)goto done;
    *owner=*w;ok=true;
done:free(w);return ok;
}
