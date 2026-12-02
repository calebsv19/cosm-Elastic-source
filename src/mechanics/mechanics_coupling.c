#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
bool connected_mechanics_sim_coupling_sweep(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *p,ConnectedMechanicsRigidWorldState *r,double dt,double lambda[CONNECTED_MECHANICS_COUPLING_CAPACITY][2]) {
    if(!scene || !w || !p || !r || !isfinite(dt) || dt<=0 || !connected_mechanics_sim_mixed_scene2d_validate(scene) || !w->compiled || !p->initialized || !r->initialized || w->particle_count!=scene->deformable.particle_count)return false;
    for(size_t i=0;i<scene->coupling_count;++i) {
        const ConnectedMechanicsCoupling *c=&scene->couplings[i];
        ConnectedMechanicsRuntimeNodeState *node=&p->particles[c->particle_index];CoreRigid2DBody *body=&r->bodies[c->body_index];
        double wp=w->particles[c->particle_index].fixed?0:1/w->particles[c->particle_index].mass_kg;
        for(size_t axis=0;axis<2;++axis) {
            double cosine=cos(body->angle_rad),sine=sin(body->angle_rad);
            double rx=cosine*c->local_x_m-sine*c->local_y_m,ry=sine*c->local_x_m+cosine*c->local_y_m;
            double value=axis==0 ? node->position_x_m-body->position_m.x-rx : node->position_y_m-body->position_m.y-ry;
            double angular_gradient=axis==0?ry:-rx,alpha=c->compliance_m_per_n/(dt*dt);
            double denominator=wp+body->inverse_mass+body->inverse_inertia*angular_gradient*angular_gradient+alpha;
            if(denominator<=1e-18) {if(fabs(value)>1e-9)return false;continue;}
            double dl=-(value+alpha*lambda[i][axis])/denominator;lambda[i][axis]+=dl;
            double dp=wp*dl,db=-body->inverse_mass*dl,da=body->inverse_inertia*angular_gradient*dl;
            if(axis==0) {node->position_x_m+=dp;node->velocity_x_m_per_s+=dp/dt;body->position_m.x+=db;body->velocity_mps.x+=db/dt;}
            else {node->position_y_m+=dp;node->velocity_y_m_per_s+=dp/dt;body->position_m.y+=db;body->velocity_mps.y+=db/dt;}
            body->angle_rad+=da;body->angular_velocity_radps+=da/dt;
        }
        if(!isfinite(body->position_m.x)||!isfinite(body->position_m.y)||!isfinite(body->angle_rad)||!isfinite(body->velocity_mps.x)||!isfinite(body->velocity_mps.y)||!isfinite(body->angular_velocity_radps))return false;
    }
    return true;
}
bool connected_mechanics_sim_coupling_project(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *p,ConnectedMechanicsRigidWorldState *r,double dt) {
    double lambda[CONNECTED_MECHANICS_COUPLING_CAPACITY][2]={{0}};
    for(size_t i=0;i<20;++i)if(!connected_mechanics_sim_coupling_sweep(scene,w,p,r,dt,lambda))return false;
    return true;
}
bool connected_mechanics_sim_coupled_step(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *state,ConnectedMechanicsWorldScratch *scratch,ConnectedMechanicsDynamicRuntime *published,
 ConnectedMechanicsRigidWorldState *rigid,double dt) {
    if(!scene || !w || !state || !scratch || !published || !rigid || !isfinite(dt) || dt<=0 ||
        !connected_mechanics_sim_mixed_scene2d_validate(scene))return false;
    if(scene->contact_mode)return connected_mechanics_sim_mixed_contact_step(scene,w,state,scratch,published,rigid,dt);
    ConnectedMechanicsWorldState p=*state;ConnectedMechanicsWorldScratch x=*scratch;
    ConnectedMechanicsDynamicRuntime out=*published;ConnectedMechanicsRigidWorldState r=*rigid;
    ConnectedMechanicsWorldDiagnostics d;ConnectedMechanicsRigidWorldDiagnostics rd;
    if(!connected_mechanics_sim_world_step(w,&p,&x,dt,&out,&d) ||
       !connected_mechanics_sim_rigid_world_step(&scene->rigid,&r,dt,&rd) ||
       !connected_mechanics_sim_coupling_project(scene,w,&p,&r,dt))return false;
    x.stage=CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED;
    if(!connected_mechanics_sim_world_measure(w,&p,&x,&d)||!connected_mechanics_sim_world_publish(w,&p,&x,&out,&d))return false;
    *state=p;*scratch=x;*published=out;*rigid=r;return true;
}
bool connected_mechanics_sim_seed_coupled_rope(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_tension_rope(a))return false;
    snprintf(a->fixture_id,sizeof(a->fixture_id),"rope_rigid_load_v1");
    for(size_t i=0;i<a->node_count;++i) {a->nodes[i].authored_x_m=0;a->nodes[i].authored_y_m=1.7-.19*(double)i;}
    return true;
}
bool connected_mechanics_sim_seed_coupled_body(ConnectedMechanicsRigidWorld *w) {
    if(!w)return false;memset(w,0,sizeof(*w));w->gravity_y_m_per_s2=-9.81;w->solver_iterations=12;w->body_count=1;
    ConnectedMechanicsRigidBodyDefinition *b=&w->bodies[0];snprintf(b->id,sizeof(b->id),"rigid_load");
    b->mode=CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC;b->shape=core_collision2d_shape_box(.18,.1);b->mass_kg=.5;
    b->position_x_m=-.12;b->position_y_m=.29;
    return connected_mechanics_sim_rigid_world_validate(w);
}
void connected_mechanics_sim_coupling_seed_attachment(ConnectedMechanicsMixedScene2D *s) {
    s->version=2;s->coupling_count=1;ConnectedMechanicsCoupling *c=&s->couplings[0];
    snprintf(c->id,sizeof(c->id),"rope_load_attachment");c->particle_index=7;c->body_index=0;c->local_x_m=.12;c->local_y_m=.08;c->compliance_m_per_n=.000001;
}

#include "connected_mechanics_sim/app/app_context.h"
bool connected_mechanics_sim_coupling_active(const ConnectedMechanicsAppContext *c) {
 return c && c->project_session.document.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL &&
 c->project_session.document.mixed_scene_present && (c->project_session.document.mixed_scene.coupling_count>0 || c->project_session.document.mixed_scene.contact_mode>0);
}
