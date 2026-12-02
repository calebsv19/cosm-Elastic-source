#include "world2d_internal.h"
#include <math.h>
#include <string.h>

bool cms_world2d_object_initial_energy(const CmsWorld2DOwner *w,uint64_t id,double *out)
{
    if(w==NULL||out==NULL||w->frame_active||w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA)return false;
    size_t i=cms_world2d_object_index(w,id);if(i==SIZE_MAX)return false;
    *out=w->initial_object_energy[i];return true;
}
bool cms_world2d_object_ledger(const CmsWorld2DOwner *w,uint64_t id,CmsWorld2DObjectLedger *out)
{
    if(w==NULL||out==NULL||w->frame_active||w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA)return false;
    size_t i=cms_world2d_object_index(w,id);if(i==SIZE_MAX)return false;
    *out=w->ledger[i];return true;
}
bool cms_world2d_object_energies(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,double *energy)
{
    memset(energy,0,CMS_WORLD2D_MAX_OBJECTS*sizeof(*energy));
    for(size_t p=0;p<w->source.point_count;p++){
        size_t i=cms_world2d_object_index(w,w->points[p].key.object);double m=w->points[p].mass;
        energy[i]+=.5*m*(q[p].vx*q[p].vx+q[p].vy*q[p].vy)-m*(w->source.gravity_x*q[p].x+w->source.gravity_y*q[p].y);
    }
    for(size_t i=0;i<w->source.object_count;i++){
        const CmsWorld2DObject *o=&w->objects[i];if(o->kind>CMS_WORLD2D_RIGID_BOX)continue;
        const CmsWorld2DKinematics *s=&q[w->source.point_count+i];
        double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;
        energy[i]+=.5*o->mass*(s->vx*s->vx+s->vy*s->vy)+.5*inertia*s->omega*s->omega-o->mass*(w->source.gravity_x*s->x+w->source.gravity_y*s->y);
    }
    if(!cms_world2d_material_energies(w,q,energy))return false;
    for(size_t i=0;i<w->source.object_count;i++)if(!isfinite(energy[i]))return false;
    return true;
}
static bool near(double a,double b)
{return isfinite(a)&&isfinite(b)&&fabs(a-b)<=1e-9*(1+fabs(a)+fabs(b));}
bool cms_world2d_ledger_valid(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,const CmsWorld2DObjectLedger *ledger,double external,double damping,double contact,double defect)
{
    double energy[CMS_WORLD2D_MAX_OBJECTS],sw=0,sd=0,sc=0,si=0;
    if(!cms_world2d_object_energies(w,q,energy))return false;
    for(size_t i=0;i<w->source.object_count;i++){
        const CmsWorld2DObjectLedger *l=&ledger[i];
        if(!isfinite(l->external_work_j)||!isfinite(l->damping_loss_j)||l->damping_loss_j<0||!isfinite(l->contact_loss_j)||!isfinite(l->exact_work_j)||!isfinite(l->integration_defect_j))return false;
        if(!near(energy[i]+l->damping_loss_j+l->contact_loss_j-l->external_work_j-l->exact_work_j-l->integration_defect_j,w->initial_object_energy[i]))return false;
        sw+=l->external_work_j;sd+=l->damping_loss_j;sc+=l->contact_loss_j;si+=l->integration_defect_j+l->exact_work_j;
    }
    return near(sw,external)&&near(sd,damping)&&near(sc,contact)&&near(si,defect);
}
bool cms_world2d_ledger_prepare(CmsWorld2DOwner *w)
{
    double before[CMS_WORLD2D_MAX_OBJECTS],after[CMS_WORLD2D_MAX_OBJECTS];
    if(!cms_world2d_object_energies(w,w->accepted,before)||!cms_world2d_object_energies(w,w->candidate,after))return false;
    for(size_t i=0;i<w->source.point_count;i++){
        size_t o=cms_world2d_object_index(w,w->points[i].key.object);
        w->candidate_ledger[o].external_work_j+=w->points[i].force_x_n*(w->candidate[i].x-w->accepted[i].x)+w->points[i].force_y_n*(w->candidate[i].y-w->accepted[i].y);
    }
    for(size_t i=0;i<w->source.object_count;i++){
        size_t p=w->source.point_count+i;const CmsWorld2DObject *o=&w->objects[i];
        CmsWorld2DObjectLedger *l=&w->candidate_ledger[i];const CmsWorld2DObjectLedger *old=&w->ledger[i];
        l->external_work_j+=o->force_x_n*(w->candidate[p].x-w->accepted[p].x)+o->force_y_n*(w->candidate[p].y-w->accepted[p].y)+o->torque_nm*(w->candidate[p].angle-w->accepted[p].angle);
        l->integration_defect_j=old->integration_defect_j+after[i]-before[i]+l->damping_loss_j+l->contact_loss_j-l->external_work_j-l->exact_work_j;
        l->external_work_j+=old->external_work_j;l->damping_loss_j+=old->damping_loss_j;
        l->contact_loss_j+=old->contact_loss_j;l->exact_work_j+=old->exact_work_j;
    }
    return true;
}

static void kinetic(const CmsWorld2DOwner *w,double *energy)
{
    for(size_t i=0;i<w->source.object_count;i++)energy[i]=0;
    for(size_t i=0;i<w->source.point_count;i++){
        size_t object=cms_world2d_object_index(w,w->points[i].key.object);const CmsWorld2DKinematics *q=&w->candidate[i];
        energy[object]+=.5*w->points[i].mass*(q->vx*q->vx+q->vy*q->vy);
    }
    for(size_t i=0;i<w->source.object_count;i++){
        const CmsWorld2DObject *o=&w->objects[i];if(o->kind>CMS_WORLD2D_RIGID_BOX)continue;const CmsWorld2DKinematics *q=&w->candidate[w->source.point_count+i];
        double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;
        energy[i]+=.5*o->mass*(q->vx*q->vx+q->vy*q->vy)+.5*inertia*q->omega*q->omega;
    }
}

/* The material force pass owns vector[0:dofs]. This velocity-only interval
 * reserves 3*object_count entries above it; exact/contact projection uses none.
 * Valid soft objects have >=1 point, so dofs>=2*objects and this range fits
 * the compilation-owned ten-vector allocation even for the smallest world.
 * Scratch is neither accepted state nor checkpoint/frame history. */
void cms_world2d_ledger_contact_begin(CmsWorld2DOwner *w)
{
    double *before=w->vectors+w->storage.dof_count,*exact=before+w->source.object_count;
    kinetic(w,before);
    for(size_t i=0;i<w->source.object_count;i++)exact[i]=w->candidate_ledger[i].exact_work_j;
}
void cms_world2d_ledger_contact_end(CmsWorld2DOwner *w)
{
    double *before=w->vectors+w->storage.dof_count,*exact=before+w->source.object_count,*after=exact+w->source.object_count;
    kinetic(w,after);
    for(size_t i=0;i<w->source.object_count;i++)if(!w->objects[i].kinematic)
        w->candidate_ledger[i].contact_loss_j+=before[i]-after[i]+w->candidate_ledger[i].exact_work_j-exact[i];
}
