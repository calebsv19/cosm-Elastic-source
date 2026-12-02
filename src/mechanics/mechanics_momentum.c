#include "connected_mechanics_sim/mechanics/mechanics_momentum.h"
#include <math.h>
#include <string.h>
static size_t root_of(const size_t *parent,size_t i) {while(parent[i]!=i)i=parent[i];return i;}
static bool join(size_t *parent,size_t n,size_t a,size_t b) {
    if(a>=n || b>=n)return false;
    parent[root_of(parent,b)]=root_of(parent,a);return true;
}
static bool moments(const ConnectedMechanicsCompiledWorld *w,const ConnectedMechanicsWorldState *s,
    const ConnectedMechanicsMomentumFrame *f,size_t root,double *cx,double *cy,double *inertia,double *angular) {
    double ox=s->particles[root].position_x_m,oy=s->particles[root].position_y_m;
    double mass=0,dx=0,dy=0,vx=0,vy=0;*inertia=0;*angular=0;
    for(size_t i=0;i<w->particle_count;++i)if(f->root[i]==root) {
        double m=w->particles[i].mass_kg;
        if(!isfinite(m) || m<=0)return false;
        mass+=m;dx+=m*(s->particles[i].position_x_m-ox);dy+=m*(s->particles[i].position_y_m-oy);
        vx+=m*s->particles[i].velocity_x_m_per_s;vy+=m*s->particles[i].velocity_y_m_per_s;
    }
    if(!isfinite(mass) || mass<=0)return false;
    *cx=ox+dx/mass;*cy=oy+dy/mass;vx/=mass;vy/=mass;
    for(size_t i=0;i<w->particle_count;++i)if(f->root[i]==root) {
        const ConnectedMechanicsRuntimeNodeState *p=&s->particles[i];
        double x=p->position_x_m-*cx,y=p->position_y_m-*cy,m=w->particles[i].mass_kg;
        *inertia+=m*(x*x+y*y);
        *angular+=m*(x*(p->velocity_y_m_per_s-vy)-y*(p->velocity_x_m_per_s-vx));
    }
    return isfinite(*cx) && isfinite(*cy) && isfinite(*inertia) && isfinite(*angular);
}
bool connected_mechanics_sim_momentum_capture(const ConnectedMechanicsCompiledWorld *w,
    const ConnectedMechanicsWorldState *s,ConnectedMechanicsMomentumFrame *out) {
    ConnectedMechanicsMomentumFrame f;
    if(!w || !s || !out || !w->compiled || !s->initialized || !w->particle_count ||
       w->particle_count>CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
       w->connection_count>CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY ||
       w->constraint_count>CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY)return false;
    memset(&f,0,sizeof(f));
    for(size_t i=0;i<w->particle_count;++i){f.root[i]=i;f.free_component[i]=true;}
    for(size_t i=0;i<w->connection_count;++i)
        if(!join(f.root,w->particle_count,w->connections[i].particle_a_index,w->connections[i].particle_b_index))return false;
    for(size_t i=0;i<w->constraint_count;++i) {
        const ConnectedMechanicsWorldConstraint *c=&w->constraints[i];
        if(c->particle_a_index>=w->particle_count)return false;
        if(c->kind!=CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT &&
           !join(f.root,w->particle_count,c->particle_a_index,c->particle_b_index))return false;
        if((c->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA || c->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) &&
           !join(f.root,w->particle_count,c->particle_a_index,c->particle_c_index))return false;
    }
    for(size_t i=0;i<w->particle_count;++i)f.root[i]=root_of(f.root,i);
    for(size_t i=0;i<w->particle_count;++i)if(w->particles[i].fixed)f.free_component[f.root[i]]=false;
    for(size_t i=0;i<w->constraint_count;++i)if(w->constraints[i].kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT)
        f.free_component[f.root[w->constraints[i].particle_a_index]]=false;
    for(size_t i=0;i<w->particle_count;++i)if(f.root[i]==i && f.free_component[i]) {
        double cx,cy,inertia;
        if(!moments(w,s,&f,i,&cx,&cy,&inertia,&f.angular[i]))return false;
    }
    *out=f;return true;
}
bool connected_mechanics_sim_momentum_restore(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *s,const ConnectedMechanicsMomentumFrame *f) {
    if(!w || !s || !f || !w->compiled || !s->initialized ||
       !w->particle_count || w->particle_count>CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY)return false;
    ConnectedMechanicsWorldState candidate=*s;
    for(size_t i=0;i<w->particle_count;++i)
        if(f->root[i]>=w->particle_count || f->root[f->root[i]]!=f->root[i])return false;
    for(size_t root=0;root<w->particle_count;++root)if(f->root[root]==root && f->free_component[root]) {
        double cx,cy,inertia,angular;
        if(!moments(w,&candidate,f,root,&cx,&cy,&inertia,&angular) || !isfinite(f->angular[root]))return false;
        double delta=f->angular[root]-angular;
        if(inertia<=1e-18) {if(fabs(delta)>1e-12)return false;continue;}
        double omega=delta/inertia;
        if(!isfinite(omega))return false;
        for(size_t i=0;i<w->particle_count;++i)if(f->root[i]==root) {
            ConnectedMechanicsRuntimeNodeState *p=&candidate.particles[i];
            p->velocity_x_m_per_s-=omega*(p->position_y_m-cy);
            p->velocity_y_m_per_s+=omega*(p->position_x_m-cx);
            if(!isfinite(p->velocity_x_m_per_s) || !isfinite(p->velocity_y_m_per_s))return false;
        }
    }
    *s=candidate;return true;
}
