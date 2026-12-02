#include "world2d_contact_internal.h"
#include <math.h>
#include <string.h>
/* Conservative energy and its exact position gradient share a term evaluator.
 * Qualification independently differentiates the model energy, not this code. */
typedef struct MaterialTerm {
    double energy, force[3][2], gradient[4][3][2], coefficient[4];
    size_t points, channels;
    CmsWorld2DResult failure;
} MaterialTerm;
/* Stable evaluation of J-1-log(J). Near rest the ninth-order remainder is
 * below 1.2e-28 for this branch; avoids subtracting nearly equal first-order
 * terms. Forces use the derivative of the analytical logarithmic energy. */
static double j_minus_log(double j)
{
    double delta=j-1;
    if(fabs(delta)>=1e-3)return delta-log1p(delta);
    double power=delta*delta,value=0;
    for(unsigned n=2;n<=8;n++){value+=(n%2==0?1.0:-1.0)*power/(double)n;power*=delta;}
    return value;
}
static bool term(const CmsWorld2DOwner *w,size_t i,const CmsWorld2DKinematics *q,MaterialTerm *t)
{
    memset(t,0,sizeof(*t));t->failure=CMS_WORLD2D_NONFINITE;const CmsWorld2DConstraint *c=&w->constraints[i];
    const CmsWorld2DCompiledConstraint *r=&w->compiled[i];
    const CmsWorld2DKinematics *a=&q[r->point[0]],*b=&q[r->point[1]],*d=&q[r->point[2]];
    if(c->kind==CMS_WORLD2D_EDGE||c->kind==CMS_WORLD2D_TENSION) {
        double x=b->x-a->x,y=b->y-a->y,l=hypot(x,y);if(!isfinite(l))return false;if(l<1e-12){t->failure=CMS_WORLD2D_MATERIAL_LIMIT;return false;}
        t->points=2;t->channels=1;double delta=l-c->rest;
        if(c->kind==CMS_WORLD2D_TENSION&&delta<0.0)return true;
        t->energy=.5*c->stiffness*delta*delta;
        t->gradient[0][0][0]=-x/l;t->gradient[0][0][1]=-y/l;
        t->gradient[0][1][0]=x/l;t->gradient[0][1][1]=y/l;t->coefficient[0]=c->damping;
        for(size_t n=0;n<2;n++)for(size_t axis=0;axis<2;axis++)t->force[n][axis]=-c->stiffness*delta*t->gradient[0][n][axis];
    } else if(c->kind==CMS_WORLD2D_BEND) {
        double ux=b->x-a->x,uy=b->y-a->y,vx=d->x-b->x,vy=d->y-b->y;
        double lu=ux*ux+uy*uy,lv=vx*vx+vy*vy;if(!isfinite(lu)||!isfinite(lv))return false;if(lu<1e-18||lv<1e-18){t->failure=CMS_WORLD2D_MATERIAL_LIMIT;return false;}
        double theta=atan2(ux*vy-uy*vx,ux*vx+uy*vy),delta=atan2(sin(theta-c->rest),cos(theta-c->rest));
        t->points=3;t->channels=1;t->coefficient[0]=c->damping;t->energy=.5*c->stiffness*delta*delta;
        t->gradient[0][0][0]=-uy/lu;t->gradient[0][0][1]=ux/lu;
        t->gradient[0][2][0]=-vy/lv;t->gradient[0][2][1]=vx/lv;
        for(size_t axis=0;axis<2;axis++)t->gradient[0][1][axis]=-t->gradient[0][0][axis]-t->gradient[0][2][axis];
        for(size_t n=0;n<3;n++)for(size_t axis=0;axis<2;axis++)t->force[n][axis]=-c->stiffness*delta*t->gradient[0][n][axis];
    } else if(c->kind==CMS_WORLD2D_TRIANGLE||c->kind==CMS_WORLD2D_NEO_TRIANGLE) {
        const double *m=r->inverse_rest;double ux=b->x-a->x,uy=b->y-a->y,vx=d->x-a->x,vy=d->y-a->y;
        double f00=ux*m[0]+vx*m[2],f01=ux*m[1]+vx*m[3],f10=uy*m[0]+vy*m[2],f11=uy*m[1]+vy*m[3];
        double determinant=f00*f11-f01*f10;if(!isfinite(determinant))return false;if(determinant<=.05){t->failure=CMS_WORLD2D_MATERIAL_LIMIT;return false;}
        double e00=.5*(f00*f00+f10*f10-1),e11=.5*(f01*f01+f11*f11-1),e01=.5*(f00*f01+f10*f11),tr=e00+e11;
        double mu=c->young/(2*(1+c->poisson)),lambda=c->young*c->poisson/(1-c->poisson*c->poisson),volume=r->rest_area*c->thickness;
        t->points=3;t->channels=4;t->energy=volume*(mu*(e00*e00+e11*e11+2*e01*e01)+.5*lambda*tr*tr);
        for(size_t n=1;n<3;n++) {
            size_t j=(n-1)*2;double d0=m[j],d1=m[j+1];
            t->gradient[0][n][0]=f00*d0;t->gradient[0][n][1]=f10*d0;
            t->gradient[1][n][0]=f01*d1;t->gradient[1][n][1]=f11*d1;
            t->gradient[2][n][0]=.5*(f01*d0+f00*d1);t->gradient[2][n][1]=.5*(f11*d0+f10*d1);
            for(size_t axis=0;axis<2;axis++)t->gradient[3][n][axis]=t->gradient[0][n][axis]+t->gradient[1][n][axis];
        }
        for(size_t ch=0;ch<4;ch++)for(size_t axis=0;axis<2;axis++)t->gradient[ch][0][axis]=-t->gradient[ch][1][axis]-t->gradient[ch][2][axis];
        if(c->kind==CMS_WORLD2D_NEO_TRIANGLE){
            double log_j=log(determinant),deviator0=f00-f11,deviator1=f10+f01;
            t->energy=volume*(.5*mu*(deviator0*deviator0+deviator1*deviator1)+mu*j_minus_log(determinant)+.5*lambda*log_j*log_j);
            double determinant_gradient[3][2]={{0}};
            for(size_t n=1;n<3;n++){size_t j=(n-1)*2;double d0=m[j],d1=m[j+1];determinant_gradient[n][0]=f11*d0-f10*d1;determinant_gradient[n][1]=f00*d1-f01*d0;}
            for(size_t axis=0;axis<2;axis++)determinant_gradient[0][axis]=-determinant_gradient[1][axis]-determinant_gradient[2][axis];
            double pressure=(lambda*log_j-mu)/determinant;
            for(size_t n=0;n<3;n++)for(size_t axis=0;axis<2;axis++)t->force[n][axis]=-volume*(mu*(t->gradient[0][n][axis]+t->gradient[1][n][axis])+pressure*determinant_gradient[n][axis]);
        }else{
            double stress[4]={2*mu*e00,2*mu*e11,4*mu*e01,lambda*tr};
            for(size_t n=0;n<3;n++)for(size_t axis=0;axis<2;axis++)for(size_t ch=0;ch<4;ch++)t->force[n][axis]-=volume*stress[ch]*t->gradient[ch][n][axis];
        }
        double viscosity_mu=c->damping/(2*(1+c->poisson)),viscosity_lambda=c->damping*c->poisson/(1-c->poisson*c->poisson);
        t->coefficient[0]=t->coefficient[1]=volume*2*viscosity_mu;
        t->coefficient[2]=volume*4*viscosity_mu;t->coefficient[3]=volume*viscosity_lambda;
        /* Negative lambda is valid elasticity, but this positive-channel viscous
         * factorization currently admits nonnegative Poisson ratios only. */
        if(c->damping>0.0&&c->poisson<0.0)return false;
    } else if(c->kind==CMS_WORLD2D_PIN||c->kind==CMS_WORLD2D_ATTACHMENT)return true;
    else return false;
    if(!isfinite(t->energy))return false;
    for(size_t n=0;n<t->points;n++)for(size_t axis=0;axis<2;axis++)if(!isfinite(t->force[n][axis]))return false;
    return true;
}
/* Failure classification only; the material guards/equations stay unchanged. */
CmsWorld2DResult cms_world2d_material_failure(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q)
{
    for(size_t i=0;i<w->source.constraint_count;i++){MaterialTerm t;if(!term(w,i,q,&t))return t.failure;}
    return CMS_WORLD2D_NONFINITE;
}
bool cms_world2d_material_supported(const CmsWorld2DOwner *w)
{
    for(size_t i=0;i<w->source.constraint_count;i++) {
        const CmsWorld2DConstraint *c=&w->constraints[i];
        if(c->kind<CMS_WORLD2D_EDGE||c->kind>CMS_WORLD2D_NEO_TRIANGLE)return false;
        if((c->kind==CMS_WORLD2D_TRIANGLE&&c->damping>0.0&&c->poisson<0.0)||(c->kind==CMS_WORLD2D_NEO_TRIANGLE&&c->poisson<0.0))return false;
    }
    return true;
}
bool cms_world2d_material_energy(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,double *out)
{
    double energy=0;for(size_t i=0;i<w->source.constraint_count;i++){MaterialTerm t;if(!term(w,i,q,&t))return false;energy+=t.energy;}
    if (!isfinite(energy))
      return false;
    *out = energy;
    return true;
}
bool cms_world2d_material_object_energy(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,uint64_t id,double *out)
{
    double energy=0;
    for(size_t i=0;i<w->source.constraint_count;i++)if(w->constraints[i].object==id){
        MaterialTerm t;if(!term(w,i,q,&t))return false;energy+=t.energy;
    }
    if (!isfinite(energy))
      return false;
    *out = energy;
    return true;
}
bool cms_world2d_material_energies(const CmsWorld2DOwner *w,const CmsWorld2DKinematics *q,double *out)
{
    for(size_t i=0;i<w->source.constraint_count;i++){
        MaterialTerm t;if(!term(w,i,q,&t))return false;
        out[cms_world2d_object_index(w,w->constraints[i].object)]+=t.energy;
    }
    return true;
}
/* Legacy4/8/16 reserves four possible material evaluations per microstep.
 * Source7 charges the same1/2/4 weight at each actual force/nonzero-damping
 * evaluation. The reused force and coefficient-zero damping evaluate no term.
 * Exact constraints retain their separately reserved/projected work. */
static bool charge_term(CmsWorld2DOwner *w,size_t i)
{
    if(w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA)return true;
    CmsWorld2DConstraintKind k=w->constraints[i].kind;
    uint64_t amount=k==CMS_WORLD2D_PIN||k==CMS_WORLD2D_ATTACHMENT?0U:(k==CMS_WORLD2D_TRIANGLE||k==CMS_WORLD2D_NEO_TRIANGLE)?4U:k==CMS_WORLD2D_BEND?2U:1U;
    return cms_world2d_contact_charge(w,amount);
}

bool cms_world2d_material_forces(CmsWorld2DOwner *w)
{
    memset(w->vectors,0,w->storage.dof_count*sizeof(double));
    for(size_t i=0;i<w->source.point_count;i++) {w->vectors[2*i]=w->points[i].mass*w->source.gravity_x+w->points[i].force_x_n;w->vectors[2*i+1]=w->points[i].mass*w->source.gravity_y+w->points[i].force_y_n;}
    for(size_t i=0;i<w->source.constraint_count;i++) {
        if(!charge_term(w,i))return false;
        MaterialTerm t;if(!term(w,i,w->candidate,&t))return false;
        for(size_t n=0;n<t.points;n++){size_t p=w->compiled[i].point[n];for(size_t axis=0;axis<2;axis++)w->vectors[2*p+axis]+=t.force[n][axis];}
    }
    return true;
}
bool cms_world2d_material_damp(CmsWorld2DOwner *w,double h,bool reverse)
{
    CmsWorld2DDampingMap map;
    bool constrained=w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA,prepared=false;
    for(size_t k=0;k<w->source.constraint_count;k++) {
        size_t i=reverse?w->source.constraint_count-1-k:k;
        if(w->constraints[i].damping==0.0)continue;
        if(!charge_term(w,i))return false;
        MaterialTerm t;if(!term(w,i,w->candidate,&t))return false;
        for(size_t kch=0;kch<t.channels;kch++) {
            size_t ch=reverse?t.channels-1-kch:kch;double coefficient=t.coefficient[ch];if(coefficient==0.0)continue;
            if(constrained){bool handled=false;
                if(!prepared){if(!cms_world2d_exact_damping_map(w,&map))return false;prepared=true;}
                if(!cms_world2d_exact_damping_channel(w,&map,i,t.points,t.gradient[ch],coefficient,h,&handled))return false;
                if(handled)continue;
            }
            double effective=0,velocity=0;
            for(size_t n=0;n<t.points;n++) {
                size_t p=w->compiled[i].point[n];double im=w->points[p].fixed?0.0:1/w->points[p].mass;
                double x=t.gradient[ch][n][0],y=t.gradient[ch][n][1];
                effective+=im*(x*x+y*y);velocity+=x*w->candidate[p].vx+y*w->candidate[p].vy;
            }
            if(effective==0.0)continue;
            double impulse=velocity*expm1(-coefficient*effective*h)/effective;
            double loss=-velocity*velocity*expm1(-2*coefficient*effective*h)/(2*effective);
            if(!isfinite(impulse)||!isfinite(loss)||loss<0.0)return false;
            w->candidate_damping_loss_j+=loss;
            if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)w->candidate_ledger[cms_world2d_object_index(w,w->constraints[i].object)].damping_loss_j+=loss;
            for(size_t n=0;n<t.points;n++) {
                size_t p=w->compiled[i].point[n];double im=w->points[p].fixed?0.0:1/w->points[p].mass;
                w->candidate[p].vx+=im*impulse*t.gradient[ch][n][0];w->candidate[p].vy+=im*impulse*t.gradient[ch][n][1];
            }
        }
    }
    return isfinite(w->candidate_damping_loss_j);
}
