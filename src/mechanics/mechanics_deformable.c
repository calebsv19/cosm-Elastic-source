#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include <math.h>

bool connected_mechanics_sim_deformable_project(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *s, size_t index, double dt) {
    const ConnectedMechanicsWorldConstraint *c = &w->constraints[index];
    ConnectedMechanicsWorldConstraintState *cs = &s->constraints[index];
    uint32_t ids[3] = {c->particle_a_index,c->particle_b_index,c->particle_c_index};
    double gradient[3][2] = {{0}}, value, residual, alpha=c->compliance_m_per_n/(dt*dt), denominator=alpha;
    size_t count=c->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION ? 2u : 3u;
    const ConnectedMechanicsRuntimeNodeState *a=&s->particles[ids[0]], *b=&s->particles[ids[1]];
    double ux=b->position_x_m-a->position_x_m, uy=b->position_y_m-a->position_y_m;
    double u2=ux*ux+uy*uy;
    if(c->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION) {
        double length=sqrt(u2);
        value=length-c->rest_length_m;
        /* A slack link has no compressive force, including coincident endpoints. */
        if(length<1e-12 || (value<=0 && cs->lambda==0)) { cs->lambda=0;cs->residual_m=0;return true; }
        gradient[0][0]=-ux/length; gradient[0][1]=-uy/length;
        gradient[1][0]=ux/length; gradient[1][1]=uy/length;
        residual=fmax(0,value);
    } else {
        const ConnectedMechanicsRuntimeNodeState *d=&s->particles[ids[2]];
        double vx=d->position_x_m-b->position_x_m, vy=d->position_y_m-b->position_y_m, v2=vx*vx+vy*vy;
        if(u2<1e-18 || v2<1e-18) return false;
        double angle=atan2(ux*vy-uy*vx,ux*vx+uy*vy);
        value=remainder(angle-c->rest_angle_rad,6.283185307179586);
        gradient[0][0]=-uy/u2; gradient[0][1]=ux/u2;
        gradient[2][0]=-vy/v2; gradient[2][1]=vx/v2;
        gradient[1][0]=-gradient[0][0]-gradient[2][0];
        gradient[1][1]=-gradient[0][1]-gradient[2][1];
        residual=fabs(value); /* radians, reported separately by family in new readback */
    }
    for(size_t i=0;i<count;++i) {
        double weight=w->particles[ids[i]].fixed ? 0 : 1/w->particles[ids[i]].mass_kg;
        denominator+=weight*(gradient[i][0]*gradient[i][0]+gradient[i][1]*gradient[i][1]);
    }
    if(!isfinite(denominator) || denominator<=1e-18) {
        cs->residual_m=residual;
        return residual<1e-9;
    }
    double dl=-(value+alpha*cs->lambda)/denominator;
    if(c->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION) dl=fmin(0,cs->lambda+dl)-cs->lambda;
    cs->lambda+=dl;cs->residual_m=residual;
    for(size_t i=0;i<count;++i) {
        double weight=w->particles[ids[i]].fixed ? 0 : 1/w->particles[ids[i]].mass_kg;
        double dx=weight*gradient[i][0]*dl,dy=weight*gradient[i][1]*dl;
        s->particles[ids[i]].position_x_m+=dx;s->particles[ids[i]].position_y_m+=dy;
        s->particles[ids[i]].velocity_x_m_per_s+=dx/dt;s->particles[ids[i]].velocity_y_m_per_s+=dy/dt;
    }
    return isfinite(cs->lambda) && isfinite(residual);
}
