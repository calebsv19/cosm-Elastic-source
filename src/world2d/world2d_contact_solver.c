#include "world2d_contact_internal.h"
#include <math.h>
#include "world2d_contact_pair.h"
double cms_world2d_dof_inverse(const CmsWorld2DOwner *w,uint32_t dof)
{
    size_t slot=dof/3;unsigned axis=dof%3;
    if(slot<w->source.point_count)return axis==2||w->points[slot].fixed?0:1/w->points[slot].mass;
    const CmsWorld2DObject *o=&w->objects[slot-w->source.point_count];if(o->fixed||o->kinematic)return 0;
    if(axis<2)return 1/o->mass;
    double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;
    return 1/inertia;
}
static double *coordinate(CmsWorld2DOwner *w,uint32_t dof,bool velocity)
{
    CmsWorld2DKinematics *q=&w->candidate[dof/3];unsigned axis=dof%3;
    if(velocity)return axis==0?&q->vx:axis==1?&q->vy:&q->omega;
    return axis==0?&q->x:axis==1?&q->y:&q->angle;
}
static double relative(CmsWorld2DOwner *w,const CmsWorld2DRow *r,const double *j)
{double v=0;for(size_t i=0;i<r->count;i++)v+=j[i]*(*coordinate(w,r->dof[i],true));return v;}
static double effective(const CmsWorld2DOwner *w,const CmsWorld2DRow *r,const double *j)
{double v=0;for(size_t i=0;i<r->count;i++)v+=j[i]*j[i]*cms_world2d_dof_inverse(w,r->dof[i]);return v;}
static bool impulse_known(CmsWorld2DOwner *w,const CmsWorld2DRow *r,const double *j,double delta,double vr,double eff)
{if(!isfinite(vr)||!isfinite(eff)||!isfinite(delta))return false;
    w->candidate_contact_loss_j-=delta*vr+.5*delta*delta*eff;
    for(size_t i=0;i<r->count;i++) {
        uint32_t dof=r->dof[i];size_t slot=dof/3;unsigned axis=dof%3;double value=delta*j[i];
        *coordinate(w,dof,true)+=cms_world2d_dof_inverse(w,dof)*value;
        if(slot<w->source.point_count) {
            size_t o=cms_world2d_object_index(w,w->points[slot].key.object);
            const CmsWorld2DKinematics *p=&w->candidate[slot];
            w->candidate_body_impulse[o][axis]+=value;
            w->candidate_body_impulse[o][2]+=(axis==0?-p->y:p->x)*value;
        }
        if(slot>=w->source.point_count) {
            size_t o=slot-w->source.point_count;w->candidate_body_impulse[o][axis]+=value;
            if(w->objects[o].kinematic){w->candidate_external_work_j-=value*(*coordinate(w,dof,true));if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA){w->candidate_ledger[o].external_work_j-=value*(*coordinate(w,dof,true));w->candidate_ledger[o].contact_loss_j-=value*(*coordinate(w,dof,true));}}
        }
    }
    return true;
}
static bool impulse(CmsWorld2DOwner *w,const CmsWorld2DRow *r,const double *j,double delta)
{return impulse_known(w,r,j,delta,relative(w,r,j),effective(w,r,j));}
/* Geometry/masses stay fixed throughout velocity-only sweeps. Ledger scratch
 * owns the first3*object_count slots above the force vector. The optional cache
 * follows it, fits the existing ten-vector arena, and dies before rediscovery. */
static bool velocity_effectives(CmsWorld2DOwner *w,double **out)
{
 *out=NULL;if(w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA)return true;
 size_t reserved=3*w->source.object_count,available=9*w->storage.dof_count;
 if(reserved>available||2*w->candidate_contact_count>available-reserved)return true;
 if(!cms_world2d_contact_charge(w,16*(uint64_t)w->candidate_contact_count))return false;
 double *cache=w->vectors+w->storage.dof_count+reserved;
 for(size_t i=0;i<w->candidate_contact_count;i++){
  cache[2*i]=effective(w,&w->contacts[i],w->contacts[i].normal);
  cache[2*i+1]=effective(w,&w->contacts[i],w->contacts[i].tangent);
 }
 *out=cache;return true;
}
CmsWorld2DResult cms_world2d_contact_motion(CmsWorld2DOwner *w,double h)
{
    if(!w->contact_enabled)return CMS_WORLD2D_OK;
    double scale[CMS_WORLD2D_MAX_OBJECTS];for(size_t i=0;i<w->source.object_count;i++)scale[i]=INFINITY;
    for(size_t i=0;i<w->source.object_count;i++)for(size_t j=i+1;j<w->source.object_count;j++)if(cms_world2d_collision_pair(w,w->objects[i].id,w->objects[j].id)) {
        const CmsWorld2DObject *a=&w->objects[i],*b=&w->objects[j];
        double ra=a->kind==CMS_WORLD2D_RIGID_BOX?fmin(a->half_width,a->half_height):a->radius,rb=b->kind==CMS_WORLD2D_RIGID_BOX?fmin(b->half_width,b->half_height):b->radius;
        if (a->fixed && b->fixed)
          continue;
        double pair = fmin(ra, rb);
        scale[i] = fmin(scale[i], pair);
        scale[j] = fmin(scale[j], pair);
    }
    for(size_t i=0;i<w->source.point_count+w->source.object_count;i++) {
        const CmsWorld2DKinematics *q=&w->candidate[i];double speed=hypot(q->vx,q->vy);
        if(i>=w->source.point_count){const CmsWorld2DObject *o=&w->objects[i-w->source.point_count];if(o->kind>CMS_WORLD2D_RIGID_BOX||o->fixed)continue;
            double angular=fabs(q->omega);
            if(!o->kinematic){speed+=h*hypot(w->source.gravity_x+o->force_x_n/o->mass,w->source.gravity_y+o->force_y_n/o->mass);double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;angular+=h*fabs(o->torque_nm/inertia);}
            speed+=angular*(o->kind==CMS_WORLD2D_RIGID_BOX?hypot(o->half_width,o->half_height):o->radius);}
        size_t object=i<w->source.point_count?cms_world2d_object_index(w,w->points[i].key.object):i-w->source.point_count;
        if(!isfinite(speed)||h*speed>.25*scale[object])return CMS_WORLD2D_MOTION_LIMIT;
    }
    return CMS_WORLD2D_OK;
}
/* Frozen position rows cannot couple without a shared movable normal
 * coordinate. Bounds only exclude provably disjoint sets; overlapping bounds
 * retain the original sorted sparse merge and accumulation order. The scratch
 * lifetime ends before exact projection, force evaluation or velocity ledgers. */
typedef struct DynamicRange {uint16_t low,high;} DynamicRange;
static bool position_ranges(CmsWorld2DOwner *w,DynamicRange **out)
{
 *out=NULL;if(w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA||w->candidate_contact_count*sizeof(DynamicRange)>9*w->storage.dof_count*sizeof(double))return true;
 DynamicRange *range=(DynamicRange *)(w->vectors+w->storage.dof_count);
 for(size_t i=0;i<w->candidate_contact_count;i++){
  range[i]=(DynamicRange){UINT16_MAX,0};const CmsWorld2DRow *r=&w->contacts[i];
  for(size_t j=0;j<r->count;j++){
    if (!cms_world2d_contact_charge(w, 1))
      return false;
    if (r->normal[j] == 0 || cms_world2d_dof_inverse(w, r->dof[j]) == 0)
      continue;
    if (r->dof[j] < range[i].low)
      range[i].low = r->dof[j];
    if (r->dof[j] > range[i].high)
      range[i].high = r->dof[j];
  }
 }
 *out=range;return true;
}

CmsWorld2DResult cms_world2d_contact_position(CmsWorld2DOwner *w,double h)
{
    if(!w->contact_enabled)return CMS_WORLD2D_OK;
    for(unsigned pass=0;pass<64;pass++) {
        CmsWorld2DResult result=cms_world2d_contact_discover(w);if(result!=CMS_WORLD2D_OK)return result;
        double depth=0;for(size_t i=0;i<w->candidate_contact_count;i++)depth=fmax(depth,-w->contacts[i].gap);
        if(depth<=1e-11&&cms_world2d_exact_residual(w,w->candidate,false)<=1e-10)return CMS_WORLD2D_OK;
        DynamicRange *ranges=NULL;if(!position_ranges(w,&ranges))return CMS_WORLD2D_WORK_LIMIT;
        for(size_t i=0;i<w->candidate_contact_count;i++) {
            if(!cms_world2d_contact_charge(w,16))return CMS_WORLD2D_WORK_LIMIT;
            CmsWorld2DRow *r=&w->contacts[i];if(r->gap>=-1e-11)continue;double eff=effective(w,r,r->normal);
            if(!isfinite(eff)||eff<=0)return CMS_WORLD2D_CONSTRAINT_LIMIT;
            double delta=-r->gap/eff;for(size_t k=0;k<r->count;k++)*coordinate(w,r->dof[k],false)+=cms_world2d_dof_inverse(w,r->dof[k])*r->normal[k]*delta;
            /* Update the frozen linearized gaps before the next manifold row;
             * rediscovery on the next pass closes nonlinear angular geometry. */
            for(size_t j=i+1;j<w->candidate_contact_count;j++) {
                CmsWorld2DRow *other=&w->contacts[j];double coupling=0;
                if(ranges){if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
                    if(ranges[i].low>ranges[i].high||ranges[j].low>ranges[j].high||ranges[i].high<ranges[j].low||ranges[j].high<ranges[i].low){other->gap+=0*delta;continue;}}

                if(w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA) {
                    /* Canonical rows are sorted and unique: intersect their
                     * sparse coordinates without the dense Cartesian scan. */
                    size_t k=0,l=0;
                    while(k<r->count&&l<other->count) {
                        if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
                        if(r->dof[k]<other->dof[l])k++;
                        else if(r->dof[k]>other->dof[l])l++;
                        else {coupling+=r->normal[k]*other->normal[l]*cms_world2d_dof_inverse(w,r->dof[k]);k++;l++;}
                    }
                } else {
                    if(!cms_world2d_contact_charge(w,64))return CMS_WORLD2D_WORK_LIMIT;
                    for(size_t k=0;k<r->count;k++)for(size_t l=0;l<other->count;l++)if(r->dof[k]==other->dof[l])coupling+=r->normal[k]*other->normal[l]*cms_world2d_dof_inverse(w,r->dof[k]);
                }
                other->gap+=coupling*delta;
            }
        }
        if(!cms_world2d_exact_project(w,h,false))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:CMS_WORLD2D_CONSTRAINT_LIMIT;
    }
    return CMS_WORLD2D_CONSTRAINT_LIMIT;
}
static double residual(CmsWorld2DOwner *w)
{
    double result=0;
    for(size_t i=0;i<w->candidate_contact_count;i++) {
        const CmsWorld2DRow *r=&w->contacts[i];double vn=relative(w,r,r->normal)-r->target,vt=relative(w,r,r->tangent),limit=r->friction*r->impulse;
        result=fmax(result,r->impulse>1e-12?fabs(vn):fmax(0,-vn));
        if(limit>1e-12)result=fmax(result,r->tangent_impulse<=-limit+1e-12?fmax(0,-vt):r->tangent_impulse>=limit-1e-12?fmax(0,vt):fabs(vt));
    }
    return result;
}
/* A local block-GS update for a strongly coupled frictionless pair. Earlier
 * passes and schemas preserve their existing order. Exact constraints are still
 * projected after the sweep and checked by the original acceptance gate. */
static CmsWorld2DResult normal_pair(CmsWorld2DOwner *w,size_t i,bool *used)
{
    *used=false;CmsWorld2DRow *a=&w->contacts[i],*b=&w->contacts[i+1];
    if(a->object_a!=b->object_a||a->object_b!=b->object_b||a->friction!=0||b->friction!=0)return CMS_WORLD2D_OK;
    if(!cms_world2d_contact_charge(w,64+4*((uint64_t)a->count+b->count)))return CMS_WORLD2D_WORK_LIMIT;
    double aa=effective(w,a,a->normal),cc=effective(w,b,b->normal),ab=0;
    size_t k=0,l=0;
    while(k<a->count&&l<b->count){
        if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
        if(a->dof[k]<b->dof[l])k++;
        else if(a->dof[k]>b->dof[l])l++;
        else{ab+=a->normal[k]*b->normal[l]*cms_world2d_dof_inverse(w,a->dof[k]);k++;l++;}
    }
    if(aa<=0||cc<=0||fabs((ab/sqrt(aa))/sqrt(cc))<.95)return CMS_WORLD2D_OK;
    double qa=relative(w,a,a->normal)-a->target-aa*a->impulse-ab*b->impulse;
    double qb=relative(w,b,b->normal)-b->target-ab*a->impulse-cc*b->impulse,next[2];
    if(!cms_w2_contact_pair(aa,ab,cc,qa,qb,next))return CMS_WORLD2D_OK;
    if(!cms_world2d_contact_charge(w,64))return CMS_WORLD2D_WORK_LIMIT;
    if(!impulse(w,a,a->normal,next[0]-a->impulse)||!impulse(w,b,b->normal,next[1]-b->impulse))return CMS_WORLD2D_NONFINITE;
    a->impulse=next[0];b->impulse=next[1];*used=true;return CMS_WORLD2D_OK;
}
static CmsWorld2DResult velocity_impl(CmsWorld2DOwner *w,double h,bool reuse_geometry)
{
    if(!w->contact_enabled)return CMS_WORLD2D_OK;
    CmsWorld2DResult result=CMS_WORLD2D_OK;
    if(!reuse_geometry||w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA){
        result=cms_world2d_contact_discover(w);if(result!=CMS_WORLD2D_OK)return result;
    }
    for(size_t i=0;i<w->candidate_contact_count;i++) {
        CmsWorld2DRow *r=&w->contacts[i];size_t a=cms_world2d_object_index(w,r->object_a),b=cms_world2d_object_index(w,r->object_b);
        double incoming=relative(w,r,r->normal),e=w->objects[a].kind<=CMS_WORLD2D_RIGID_BOX&&w->objects[b].kind<=CMS_WORLD2D_RIGID_BOX?fmin(w->objects[a].restitution,w->objects[b].restitution):0;
        r->target=incoming<-.05?-e*incoming:0;
    }
    double *mass_cache=NULL;if(!velocity_effectives(w,&mass_cache))return CMS_WORLD2D_WORK_LIMIT;
    for(unsigned pass=0;pass<128;pass++) {
        for(size_t i=0;i<w->candidate_contact_count;i++) {
            if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&pass>=8&&i+1<w->candidate_contact_count){
                bool used=false;result=normal_pair(w,i,&used);if(result!=CMS_WORLD2D_OK)return result;
                if(used){i++;continue;}
            }
            if(!cms_world2d_contact_charge(w,mass_cache?16:32))return CMS_WORLD2D_WORK_LIMIT;
            CmsWorld2DRow *r=&w->contacts[i];double eff=mass_cache?mass_cache[2*i]:effective(w,r,r->normal),vn=relative(w,r,r->normal);
            if(eff<=0){if(vn<r->target-1e-9)return CMS_WORLD2D_CONSTRAINT_LIMIT;continue;}
            double next=fmax(0,r->impulse+(r->target-vn)/eff);if(!(mass_cache?impulse_known(w,r,r->normal,next-r->impulse,vn,eff):impulse(w,r,r->normal,next-r->impulse)))return CMS_WORLD2D_NONFINITE;r->impulse=next;
            eff=mass_cache?mass_cache[2*i+1]:effective(w,r,r->tangent);if(eff>0){double bound=r->friction*r->impulse,vt=relative(w,r,r->tangent);next=fmax(-bound,fmin(bound,r->tangent_impulse-vt/eff));if(!(mass_cache?impulse_known(w,r,r->tangent,next-r->tangent_impulse,vt,eff):impulse(w,r,r->tangent,next-r->tangent_impulse)))return CMS_WORLD2D_NONFINITE;r->tangent_impulse=next;}
        }
        if(!cms_world2d_exact_project(w,h,true))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:CMS_WORLD2D_CONSTRAINT_LIMIT;
        if(residual(w)<=1e-12&&cms_world2d_exact_residual(w,w->candidate,true)<=1e-10)return CMS_WORLD2D_OK;
    }
    return CMS_WORLD2D_CONSTRAINT_LIMIT;
}

CmsWorld2DResult cms_world2d_contact_velocity(CmsWorld2DOwner *w,double h,bool reuse)
{
    if(w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA||!w->contact_enabled)return velocity_impl(w,h,reuse);
    if(!cms_world2d_contact_charge(w,2*(uint64_t)w->source.point_count+4*(uint64_t)w->source.object_count))return CMS_WORLD2D_WORK_LIMIT;
    cms_world2d_ledger_contact_begin(w);
    CmsWorld2DResult result=velocity_impl(w,h,reuse);
    if(result==CMS_WORLD2D_OK)cms_world2d_ledger_contact_end(w);
    return result;
}
