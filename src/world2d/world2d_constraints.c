#include "world2d_contact_internal.h"
#include <math.h>
/* App-owned RATTLE projections. Both point and body inverse mass/inertia enter
 * the same two-row metric. No one-way position attachment or second integration. */
typedef struct ExactRow {size_t point,body;double rx,ry,error[2],ia,ib,it;} ExactRow;
static bool row(const CmsWorld2DOwner *w,size_t i,const CmsWorld2DKinematics *q,bool velocity,ExactRow *r)
{
    const CmsWorld2DConstraint *c=&w->constraints[i];r->point=w->compiled[i].point[0];r->body=SIZE_MAX;r->rx=r->ry=r->ib=r->it=0;
    r->ia=w->points[r->point].fixed?0:1/w->points[r->point].mass;
    const CmsWorld2DKinematics *p=&q[r->point];
    if(c->kind==CMS_WORLD2D_PIN){r->error[0]=velocity?p->vx:p->x-c->target_x;r->error[1]=velocity?p->vy:p->y-c->target_y;return true;}
    size_t object=w->compiled[i].rigid;const CmsWorld2DObject *o=&w->objects[object];r->body=w->source.point_count+object;
    const CmsWorld2DKinematics *b=&q[r->body];double co=cos(b->angle),si=sin(b->angle);
    r->rx=co*c->target_x-si*c->target_y;r->ry=si*c->target_x+co*c->target_y;
    if(!o->fixed&&!o->kinematic){r->ib=1/o->mass;double inertia=o->kind==CMS_WORLD2D_RIGID_DISC?.5*o->mass*o->radius*o->radius:o->mass*(o->half_width*o->half_width+o->half_height*o->half_height)/3;r->it=1/inertia;}
    r->error[0]=velocity?p->vx-b->vx+b->omega*r->ry:p->x-b->x-r->rx;
    r->error[1]=velocity?p->vy-b->vy-b->omega*r->rx:p->y-b->y-r->ry;
    return isfinite(r->error[0])&&isfinite(r->error[1])&&isfinite(r->it);
}
double cms_world2d_exact_residual(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,bool velocity)
{
    double maximum=0;for(size_t i=0;i<w->source.constraint_count;i++) {
        CmsWorld2DConstraintKind kind=w->constraints[i].kind;if(kind!=CMS_WORLD2D_PIN&&kind!=CMS_WORLD2D_ATTACHMENT)continue;
        ExactRow r;if(!row(w,i,q,velocity,&r))return INFINITY;maximum=fmax(maximum,hypot(r.error[0],r.error[1]));
    }
    return maximum;
}
static bool apply(CmsWorld2DOwner *w,size_t i,double h,bool velocity)
{
    if(w->contact_enabled&&!cms_world2d_contact_charge(w,w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?24:8))return false;
    ExactRow r;if(!row(w,i,w->candidate,velocity,&r))return false;
    double base=r.ia+r.ib,a=base+r.it*r.ry*r.ry,b=-r.it*r.rx*r.ry,d=base+r.it*r.rx*r.rx,det=a*d-b*b;
    if(det==0.0)return hypot(r.error[0],r.error[1])<=1e-10;
    if(!isfinite(det)||det<0.0)return false;
    double lx=(-d*r.error[0]+b*r.error[1])/det,ly=(b*r.error[0]-a*r.error[1])/det,angular=r.ry*lx-r.rx*ly;
    if(!isfinite(lx)||!isfinite(ly)||!isfinite(angular))return false;
    double scale=velocity?1:1/h;CmsWorld2DKinematics *p=&w->candidate[r.point];
    if(!velocity){p->x+=r.ia*lx;p->y+=r.ia*ly;}
    size_t soft_owner=cms_world2d_object_index(w,w->points[r.point].key.object);
    if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)w->candidate_ledger[soft_owner].exact_work_j+=scale*(lx*p->vx+ly*p->vy)+.5*scale*scale*r.ia*(lx*lx+ly*ly);
    p->vx+=scale*r.ia*lx;p->vy+=scale*r.ia*ly;
    size_t soft=cms_world2d_object_index(w,w->points[r.point].key.object);
    w->candidate_body_impulse[soft][0]+=scale*lx;
    w->candidate_body_impulse[soft][1]+=scale*ly;
    w->candidate_body_impulse[soft][2]+=scale*(p->x*ly-p->y*lx);
    if(r.body!=SIZE_MAX) {
        size_t object=r.body-w->source.point_count;CmsWorld2DKinematics *body=&w->candidate[r.body];
        if(!velocity){body->x-=r.ib*lx;body->y-=r.ib*ly;body->angle+=r.it*angular;}
        if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)w->candidate_ledger[object].exact_work_j+=scale*(-lx*body->vx-ly*body->vy+angular*body->omega)+.5*scale*scale*(r.ib*(lx*lx+ly*ly)+r.it*angular*angular);
        body->vx-=scale*r.ib*lx;body->vy-=scale*r.ib*ly;body->omega+=scale*r.it*angular;
        w->candidate_body_impulse[object][0]-=scale*lx;w->candidate_body_impulse[object][1]-=scale*ly;
        w->candidate_body_impulse[object][2]+=scale*angular;
        if(w->objects[object].kinematic){w->candidate_external_work_j+=scale*(lx*body->vx+ly*body->vy-angular*body->omega);if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)w->candidate_ledger[object].external_work_j+=scale*(lx*body->vx+ly*body->vy-angular*body->omega);}
    }
    return true;
}
bool cms_world2d_exact_project(CmsWorld2DOwner *w,double h,bool velocity)
{
    for(unsigned pass=0;pass<32;pass++) {
        if(cms_world2d_exact_residual(w,w->candidate,velocity)<=1e-10)return true;
        for(size_t i=0;i<w->source.constraint_count;i++) {
            CmsWorld2DConstraintKind kind=w->constraints[i].kind;
            if((kind==CMS_WORLD2D_PIN||kind==CMS_WORLD2D_ATTACHMENT)&&!apply(w,i,h,velocity))return false;
        }
    }
    return cms_world2d_exact_residual(w,w->candidate,velocity)<=1e-10;
}

/* Frozen-position exponential flow for a viscous channel in exact coordinates.
 * P M^-1 g is formed analytically for disjoint pins and single-point dynamic
 * attachments and prescribed kinematic attachments. Coupled dynamic
 * attachments retain the prior operator. The map
 * is stack-local, source immutable, and setup/response work is charged. */
bool cms_world2d_exact_damping_map(CmsWorld2DOwner *w,CmsWorld2DDampingMap *m)
{
    if(!cms_world2d_contact_charge(w,(uint64_t)w->source.point_count+(uint64_t)w->source.object_count+2*(uint64_t)w->source.constraint_count))return false;
    for(size_t p=0;p<w->source.point_count;p++)m->exact[p]=SIZE_MAX;
    for(size_t b=0;b<w->source.object_count;b++)m->attachments[b]=0;
    for(size_t i=0;i<w->source.constraint_count;i++){
        CmsWorld2DConstraintKind k=w->constraints[i].kind;
        if(k!=CMS_WORLD2D_PIN&&k!=CMS_WORLD2D_ATTACHMENT)continue;
        size_t p=w->compiled[i].point[0];
        m->exact[p]=m->exact[p]==SIZE_MAX?i:SIZE_MAX-1;
        if(k==CMS_WORLD2D_ATTACHMENT)m->attachments[w->compiled[i].rigid]++;
    }
    return true;
}
typedef struct DampingResponse {
    size_t point,body;double px,py,bx,by,omega,lx,ly,angular,inertia;
} DampingResponse;
bool cms_world2d_exact_damping_channel(CmsWorld2DOwner *w,const CmsWorld2DDampingMap *map,size_t i,size_t count,const double g[3][2],double coefficient,double h,bool *handled)
{
    *handled=false;bool exact=false;
    for(size_t n=0;n<count;n++){
        size_t p=w->compiled[i].point[n],j=map->exact[p];
        if(j==SIZE_MAX)continue;
        if(j==SIZE_MAX-1)return true;
        exact=true;
        if(w->constraints[j].kind==CMS_WORLD2D_ATTACHMENT){
            size_t b=w->compiled[j].rigid;
            if(w->objects[b].fixed||w->points[p].fixed||(!w->objects[b].kinematic&&map->attachments[b]!=1))return true;
        }
    }
    if(!exact)return true;
    if(!cms_world2d_contact_charge(w,24*(uint64_t)count))return false;
    DampingResponse u[3]={{0}};double effective=0,velocity=0;
    for(size_t n=0;n<count;n++){
        size_t p=w->compiled[i].point[n],j=map->exact[p];
        DampingResponse *v=&u[n];v->point=p;v->body=SIZE_MAX;
        double im=w->points[p].fixed?0:1/w->points[p].mass;
        v->px=im*g[n][0];v->py=im*g[n][1];
        if(j!=SIZE_MAX){
            if(w->constraints[j].kind==CMS_WORLD2D_PIN){v->px=v->py=0;v->lx=-g[n][0];v->ly=-g[n][1];}
            else{
                ExactRow r;if(!row(w,j,w->candidate,true,&r))return false;
                if(w->objects[w->compiled[j].rigid].kinematic){
                    /* Zero response at prescribed points; their affine velocity
                     * still enters g^T v. Shared kinematic bodies do not couple
                     * the free response because their inverse inertia is zero. */
                    const CmsWorld2DKinematics *body=&w->candidate[r.body];
                    v->body=r.body-w->source.point_count;
                    v->px=v->py=0;v->lx=-g[n][0];v->ly=-g[n][1];
                    v->angular=r.ry*v->lx-r.rx*v->ly;
                    velocity+=g[n][0]*(body->vx-body->omega*r.ry)+g[n][1]*(body->vy+body->omega*r.rx);
                }else{
                double a=r.ia+r.ib+r.it*r.ry*r.ry,b=-r.it*r.rx*r.ry,d=r.ia+r.ib+r.it*r.rx*r.rx,det=a*d-b*b;
                if(!isfinite(det)||det<=0)return false;
                v->lx=(-d*v->px+b*v->py)/det;v->ly=(b*v->px-a*v->py)/det;
                v->angular=r.ry*v->lx-r.rx*v->ly;
                v->px+=r.ia*v->lx;v->py+=r.ia*v->ly;
                v->body=r.body-w->source.point_count;v->bx=-r.ib*v->lx;v->by=-r.ib*v->ly;v->omega=r.it*v->angular;v->inertia=1/r.it;
                }
            }
        }
        effective+=g[n][0]*v->px+g[n][1]*v->py;
        const CmsWorld2DKinematics *s=&w->candidate[p];
        /* M-inner-product also projects a temporarily unconstrained kick. */
        velocity+=w->points[p].mass*(v->px*s->vx+v->py*s->vy);
        if(v->body!=SIZE_MAX){
            const CmsWorld2DKinematics *b=&w->candidate[w->source.point_count+v->body];
            velocity+=w->objects[v->body].mass*(v->bx*b->vx+v->by*b->vy)+v->inertia*v->omega*b->omega;
        }
    }
    *handled=true;
    if(!isfinite(effective)||effective<0||!isfinite(velocity))return false;
    /* With no free coordinate, prescribed motion has constant strain rate.
     * Its viscous loss is supplied entirely by support work. */
    double impulse=effective==0?-coefficient*velocity*h:velocity*expm1(-coefficient*effective*h)/effective;
    double loss=effective==0?coefficient*velocity*velocity*h:-velocity*velocity*expm1(-2*coefficient*effective*h)/(2*effective);
    if(!isfinite(impulse)||!isfinite(loss)||loss<0)return false;
    size_t soft=cms_world2d_object_index(w,w->constraints[i].object);
    w->candidate_damping_loss_j+=loss;w->candidate_ledger[soft].damping_loss_j+=loss;
    for(size_t n=0;n<count;n++){
        DampingResponse *v=&u[n];CmsWorld2DKinematics *p=&w->candidate[v->point];
        p->vx+=impulse*v->px;p->vy+=impulse*v->py;
        double lx=impulse*v->lx,ly=impulse*v->ly,angular=impulse*v->angular;
        size_t owner=cms_world2d_object_index(w,w->points[v->point].key.object);
        w->candidate_body_impulse[owner][0]+=lx;w->candidate_body_impulse[owner][1]+=ly;
        w->candidate_body_impulse[owner][2]+=p->x*ly-p->y*lx;
        if(v->body!=SIZE_MAX){
            size_t b=v->body;CmsWorld2DKinematics *s=&w->candidate[w->source.point_count+b];
            double dx=impulse*v->bx,dy=impulse*v->by,dw=impulse*v->omega;
            double transfer;
            if(w->objects[b].kinematic){
                transfer=-lx*s->vx-ly*s->vy+angular*s->omega;
                w->candidate_external_work_j-=transfer;
                w->candidate_ledger[b].external_work_j-=transfer;
            }else transfer=w->objects[b].mass*(dx*s->vx+dy*s->vy+.5*(dx*dx+dy*dy))+v->inertia*(dw*s->omega+.5*dw*dw);
            w->candidate_ledger[b].exact_work_j+=transfer;w->candidate_ledger[soft].exact_work_j-=transfer;
            s->vx+=dx;s->vy+=dy;s->omega+=dw;
            w->candidate_body_impulse[b][0]-=lx;w->candidate_body_impulse[b][1]-=ly;w->candidate_body_impulse[b][2]+=angular;
        }
    }
    return isfinite(w->candidate_damping_loss_j);
}
