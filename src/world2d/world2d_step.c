#include "world2d_contact_internal.h"
#include <math.h>
#include <string.h>

static double inverse_mass(const CmsWorld2DPoint *p){return p->fixed?0.0:1.0/p->mass;}
static void kick(CmsWorld2DOwner *w,double h)
{
    for(size_t i=0;i<w->source.point_count;i++) {
        double im=inverse_mass(&w->points[i]);w->candidate[i].vx+=h*im*w->vectors[2*i];w->candidate[i].vy+=h*im*w->vectors[2*i+1];
    }
}
bool cms_world2d_point_state(const CmsWorld2DOwner *w,CmsWorld2DKey key,CmsWorld2DPointState *s)
{
    size_t i;if(s==NULL||!cms_world2d_point_index(w,key,&i))return false;
    *s=(CmsWorld2DPointState){w->accepted[i].x,w->accepted[i].y,w->accepted[i].vx,w->accepted[i].vy};return true;
}
bool cms_world2d_object_reaction(const CmsWorld2DOwner *w,uint64_t id,CmsWorld2DObjectReaction *out)
{
  if (w == NULL || out == NULL)
    return false;
  size_t i = cms_world2d_object_index(w, id);
  if (i == SIZE_MAX)
    return false;
  *out = (CmsWorld2DObjectReaction){
      w->body_impulse[i][0], w->body_impulse[i][1], w->body_impulse[i][2]};
  return true;
}
bool cms_world2d_body_state(const CmsWorld2DOwner *w,uint64_t id,CmsWorld2DBodyState *out)
{
  if (w == NULL || out == NULL)
    return false;
  size_t i = cms_world2d_object_index(w, id);
  if (i == SIZE_MAX || w->objects[i].kind > CMS_WORLD2D_RIGID_BOX)
    return false;
  const CmsWorld2DKinematics *s = &w->accepted[w->source.point_count + i];
  *out = (CmsWorld2DBodyState){s->x,
                               s->y,
                               s->angle,
                               s->vx,
                               s->vy,
                               s->omega,
                               w->body_impulse[i][0],
                               w->body_impulse[i][1],
                               w->body_impulse[i][2]};
  return true;
}
bool cms_world2d_object_energy(const CmsWorld2DOwner *w,uint64_t id,CmsWorld2DObjectEnergy *out)
{
    if(w==NULL||out==NULL)return false;
    size_t index=cms_world2d_object_index(w,id);if(index==SIZE_MAX)return false;
    CmsWorld2DObjectEnergy r={0};
    for(size_t i=0;i<w->source.point_count;i++)if(w->points[i].key.object==id){
        const CmsWorld2DKinematics *p=&w->accepted[i];double m=w->points[i].mass;
        r.kinetic_j+=.5*m*(p->vx*p->vx+p->vy*p->vy);
        r.gravity_j-=m*(w->source.gravity_x*p->x+w->source.gravity_y*p->y);
    }
    const CmsWorld2DObject *o=&w->objects[index];
    if(o->kind==CMS_WORLD2D_RIGID_DISC||o->kind==CMS_WORLD2D_RIGID_BOX){
        const CmsWorld2DKinematics *p=&w->accepted[w->source.point_count+index];
        double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:
            o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3.0;
        r.kinetic_j+=.5*o->mass*(p->vx*p->vx+p->vy*p->vy)+.5*inertia*p->omega*p->omega;
        r.gravity_j-=o->mass*(w->source.gravity_x*p->x+w->source.gravity_y*p->y);
    }
    if(!cms_world2d_material_object_energy(w,w->accepted,id,&r.elastic_j))return false;
    r.mechanical_j=r.kinetic_j+r.elastic_j+r.gravity_j;
    if(!isfinite(r.kinetic_j)||!isfinite(r.gravity_j)||!isfinite(r.mechanical_j))return false;
    *out=r;return true;
}
bool cms_world2d_report(const CmsWorld2DOwner *w,CmsWorld2DReport *report)
{
    if(w==NULL||report==NULL)return false;
    CmsWorld2DReport r={.result=CMS_WORLD2D_OK,.accepted_tick=w->accepted_tick,.accepted_time=w->accepted_time};
    for(size_t i=0;i<w->source.point_count;i++) {
        const CmsWorld2DKinematics *p=&w->accepted[i];double m=w->points[i].mass;
        r.kinetic_j+=.5*m*(p->vx*p->vx+p->vy*p->vy);
        r.gravity_j-=m*(w->source.gravity_x*p->x+w->source.gravity_y*p->y);
    }
    for(size_t i=0;i<w->source.object_count;i++) {
        const CmsWorld2DObject *o=&w->objects[i];if(o->kind!=CMS_WORLD2D_RIGID_DISC&&o->kind!=CMS_WORLD2D_RIGID_BOX)continue;
        const CmsWorld2DKinematics *p=&w->accepted[w->source.point_count+i];
        double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:
          o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3.0;
        r.kinetic_j+=.5*o->mass*(p->vx*p->vx+p->vy*p->vy)+.5*inertia*p->omega*p->omega;
        r.gravity_j-=o->mass*(w->source.gravity_x*p->x+w->source.gravity_y*p->y);
    }
    r.energy_available=cms_world2d_material_energy(w,w->accepted,&r.elastic_j);
    r.mechanical_j=r.kinetic_j+r.elastic_j+r.gravity_j;
    r.contact_loss_j=w->contact_loss_j;r.contact_count=w->contact_count;
    r.damping_loss_j=w->damping_loss_j;r.integration_defect_j=w->integration_defect_j;r.external_work_j=w->external_work_j;
    r.exact_residual_m=cms_world2d_exact_residual(w,w->accepted,false);
    if(!r.energy_available)r.elastic_j=r.mechanical_j=NAN;
    *report=r;return true;
}
static uint64_t step_work(const CmsWorld2DOwner *w,uint32_t substeps)
{
    if(substeps==0||substeps>CMS_WORLD2D_MAX_SUBSTEPS)return 0;
    uint64_t per=4*(uint64_t)w->source.point_count+(uint64_t)w->source.object_count;
    for(size_t i=0;i<w->source.constraint_count;i++) {
        CmsWorld2DConstraintKind k=w->constraints[i].kind;
        per+=k==CMS_WORLD2D_PIN||k==CMS_WORLD2D_ATTACHMENT?256U:w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?0U:(k==CMS_WORLD2D_TRIANGLE||k==CMS_WORLD2D_NEO_TRIANGLE)?16U:k==CMS_WORLD2D_BEND?8U:4U;
    }
    return per*substeps+(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?3*(uint64_t)(w->source.point_count+w->source.object_count+w->source.constraint_count):0);
}
static CmsWorld2DResult advance(CmsWorld2DOwner *w,const CmsWorld2DStepControls *c)
{
    if(c->substeps==0||c->substeps>CMS_WORLD2D_MAX_SUBSTEPS||c->work_limit==0||!isfinite(c->maximum_displacement)||c->maximum_displacement<=0.0)return CMS_WORLD2D_INVALID;
    if(w->accepted_tick==UINT64_MAX)return CMS_WORLD2D_CAPACITY;
    if(!cms_world2d_material_supported(w))return CMS_WORLD2D_UNSUPPORTED;
    uint64_t work=step_work(w,c->substeps);w->attempted_work=work;w->work_limit=c->work_limit;
    if(work>c->work_limit)return CMS_WORLD2D_WORK_LIMIT;
    CmsWorld2DReport before;(void)cms_world2d_report(w,&before);
    if(!before.energy_available||!isfinite(before.mechanical_j))return cms_world2d_material_failure(w,w->accepted);
    w->candidate_damping_loss_j=0;w->candidate_external_work_j=0;w->candidate_contact_loss_j=0;w->candidate_contact_count=0;
    memset(w->candidate_body_impulse,0,sizeof(w->candidate_body_impulse));
    memset(w->candidate_ledger,0,sizeof(w->candidate_ledger));
    memcpy(w->candidate,w->accepted,w->storage.state_bytes);
    double h=1.0/(120.0*(double)c->substeps);
    /* Source7 keeps the previous final force vector across velocity-only
     * contact/exact/damping stages. Source geometry and authored loads are
     * immutable during advance; every public tick recomputes its first force.
     * Scratch ledgers start above this range and cannot invalidate it. */
    for(uint32_t step=0;step<c->substeps;step++) {
        if(!cms_world2d_material_damp(w,h*.5,false)||((step==0||w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA)&&!cms_world2d_material_forces(w)))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:cms_world2d_material_failure(w,w->candidate);
        kick(w,h*.5);
        CmsWorld2DResult contact_result=cms_world2d_contact_motion(w,h);if(contact_result!=CMS_WORLD2D_OK)return contact_result;
        for(size_t i=0;i<w->source.point_count;i++) {w->candidate[i].x+=h*w->candidate[i].vx;w->candidate[i].y+=h*w->candidate[i].vy;}
        for(size_t i=0;i<w->source.object_count;i++) {
            const CmsWorld2DObject *o=&w->objects[i];if(o->fixed||o->kind>CMS_WORLD2D_RIGID_BOX)continue;
            CmsWorld2DKinematics *s=&w->candidate[w->source.point_count+i];
            if(o->kinematic) {
                s->x+=h*s->vx;s->y+=h*s->vy;s->angle+=h*s->omega;
                w->candidate_external_work_j-=h*((o->mass*w->source.gravity_x+o->force_x_n)*s->vx+(o->mass*w->source.gravity_y+o->force_y_n)*s->vy+o->torque_nm*s->omega);
                if (w->source.schema == CMS_WORLD2D_LEDGER_SCHEMA)
                  w->candidate_ledger[i].external_work_j -=
                      h *
                      ((o->mass * w->source.gravity_x + o->force_x_n) * s->vx +
                       (o->mass * w->source.gravity_y + o->force_y_n) * s->vy +
                       o->torque_nm * s->omega);
                continue;
            }
            double ax=w->source.gravity_x+o->force_x_n/o->mass,ay=w->source.gravity_y+o->force_y_n/o->mass;
            double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;
            double angular=o->torque_nm/inertia;
            s->x+=h*s->vx+.5*h*h*ax;s->y+=h*s->vy+.5*h*h*ay;s->angle+=h*s->omega+.5*h*h*angular;
            s->vx+=h*ax;s->vy+=h*ay;s->omega+=h*angular;
        }
        if(!cms_world2d_exact_project(w,h,false))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:CMS_WORLD2D_CONSTRAINT_LIMIT;
        contact_result=cms_world2d_contact_position(w,h);if(contact_result!=CMS_WORLD2D_OK)return contact_result;
        if(!cms_world2d_material_forces(w))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:cms_world2d_material_failure(w,w->candidate);
        kick(w,h*.5);if(!cms_world2d_material_damp(w,h*.5,true))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:cms_world2d_material_failure(w,w->candidate);
        if(!cms_world2d_exact_project(w,h,true))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:CMS_WORLD2D_CONSTRAINT_LIMIT;
        /* Position discovery is final; forces, damping and exact velocity
         * projection above leave geometry untouched. No persistent cache. */
        contact_result=cms_world2d_contact_velocity(w,h,w->source.schema>=CMS_WORLD2D_HISTORY_SCHEMA);if(contact_result!=CMS_WORLD2D_OK)return contact_result;
        for(size_t i=0;i<w->source.point_count+w->source.object_count;i++) {
            CmsWorld2DKinematics *s=&w->candidate[i];
            if(!isfinite(s->x)||!isfinite(s->y)||!isfinite(s->angle)||!isfinite(s->vx)||!isfinite(s->vy)||!isfinite(s->omega))return CMS_WORLD2D_NONFINITE;
            if(hypot(s->x-w->accepted[i].x,s->y-w->accepted[i].y)>c->maximum_displacement)return CMS_WORLD2D_MOTION_LIMIT;
        }
    }
    /* Compute all source-bound results before accepted publication. */
    CmsWorld2DOwner view=*w;view.accepted=w->candidate;CmsWorld2DReport r;
    if(!cms_world2d_report(&view,&r)||!isfinite(r.mechanical_j))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:cms_world2d_material_failure(w,w->candidate);
    for(size_t i=0;i<w->source.point_count;i++)w->candidate_external_work_j+=w->points[i].force_x_n*(w->candidate[i].x-w->accepted[i].x)+w->points[i].force_y_n*(w->candidate[i].y-w->accepted[i].y);
    for(size_t i=0;i<w->source.object_count;i++) {
        const CmsWorld2DObject *o=&w->objects[i];size_t p=w->source.point_count+i;
        w->candidate_external_work_j+=o->force_x_n*(w->candidate[p].x-w->accepted[p].x)+o->force_y_n*(w->candidate[p].y-w->accepted[p].y)+o->torque_nm*(w->candidate[p].angle-w->accepted[p].angle);
    }
    double loss=w->damping_loss_j+w->candidate_damping_loss_j;
    double defect=w->integration_defect_j+r.mechanical_j-before.mechanical_j+w->candidate_damping_loss_j+w->candidate_contact_loss_j-w->candidate_external_work_j;
    double work_total=w->external_work_j+w->candidate_external_work_j;
    double contact_loss=w->contact_loss_j+w->candidate_contact_loss_j;
    if(!isfinite(contact_loss)||!isfinite(loss)||!isfinite(defect)||!isfinite(work_total))return CMS_WORLD2D_NONFINITE;
    for(size_t i=0;i<w->source.object_count;i++)for(size_t axis=0;axis<3;axis++)
        if(!isfinite(w->candidate_body_impulse[i][axis]))return CMS_WORLD2D_NONFINITE;
    if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&(!cms_world2d_ledger_prepare(w)||!cms_world2d_ledger_valid(w,w->candidate,w->candidate_ledger,work_total,loss,contact_loss,defect)))return CMS_WORLD2D_NONFINITE;
    CmsWorld2DResult history_result=cms_world2d_history_prepare(w,c->substeps);if(history_result!=CMS_WORLD2D_OK)return history_result;
    cms_world2d_history_commit(w,c->substeps);
    w->contact_loss_j=contact_loss;w->contact_count=(uint64_t)w->candidate_contact_count;
    w->damping_loss_j=loss;w->integration_defect_j=defect;w->external_work_j=work_total;
    memcpy(w->body_impulse,w->candidate_body_impulse,sizeof(w->body_impulse));
    memcpy(w->ledger,w->candidate_ledger,sizeof(w->ledger));
    memcpy(w->accepted,w->candidate,w->storage.state_bytes);w->accepted_tick++;w->accepted_time=(double)w->accepted_tick/120.0;
    return CMS_WORLD2D_OK;
}
CmsWorld2DResult cms_world2d_step(CmsWorld2DOwner *w,const CmsWorld2DStepControls *c,CmsWorld2DReport *report)
{
    if(w==NULL||c==NULL||report==NULL)return CMS_WORLD2D_INVALID;
    w->attempted_work=0;CmsWorld2DResult result=advance(w,c);(void)cms_world2d_report(w,report);report->result=result;
    report->attempted_work=w->attempted_work;
    return result;
}
