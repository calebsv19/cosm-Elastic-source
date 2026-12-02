#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include "connected_mechanics_sim/mechanics/mechanics_edge_response.h"
#include <math.h>
#include <string.h>
typedef CoreCollision2DVec2 V;
static V add(V a,V b){return core_collision2d_vec2_add(a,b);}
static V sub(V a,V b){return core_collision2d_vec2_sub(a,b);}
static V mul(V a,double s){return core_collision2d_vec2_scale(a,s);}
static V position(const ConnectedMechanicsRuntimeNodeState *p){return core_collision2d_vec2(p->position_x_m,p->position_y_m);}
static double inverse_mass(const ConnectedMechanicsCompiledWorld *w,size_t i){
    if(w->particles[i].fixed)return 0;
    for(size_t j=0;j<w->constraint_count;++j)if(w->constraints[j].kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT && w->constraints[j].particle_a_index==i && w->constraints[j].compliance_m_per_n==0)return 0;
    return 1/w->particles[i].mass_kg;
}
static bool respond(const ConnectedMechanicsCompiledWorld *w,ConnectedMechanicsWorldState *state,
    CoreRigid2DBody *body,size_t ia,size_t ib,double friction,double dt,
    double coordinate,const CoreCollision2DManifold *contact,ConnectedMechanicsMixedContactReadback *readback,
    const ConnectedMechanicsEdgeContactInput *frozen,const ConnectedMechanicsEdgeContactResponse *accepted){
    ConnectedMechanicsEdgeContactInput in;memset(&in,0,sizeof(in));
    ConnectedMechanicsRuntimeNodeState *nodes[2]={&state->particles[ia],&state->particles[ib]};
    for(unsigned i=0;i<2;++i){in.position[i]=position(nodes[i]);in.velocity[i]=core_collision2d_vec2(nodes[i]->velocity_x_m_per_s,nodes[i]->velocity_y_m_per_s);}
    in.t=coordinate;
    CoreCollision2DManifold manifold=*contact;
    in.inverse_mass[0]=inverse_mass(w,ia);in.inverse_mass[1]=inverse_mass(w,ib);
    in.normal=manifold.normal_from_a_to_b;
    /* Use one material surface point for both sides, including overlap. */
    V centre=add(mul(in.position[0],1-in.t),mul(in.position[1],in.t));
    in.point=add(centre,mul(in.normal,w->particle_contact_radius_m));
    in.body_position=body->position_m;in.body_velocity=body->velocity_mps;
    in.body_omega=body->angular_velocity_radps;in.body_inverse_mass=body->inverse_mass;
    in.body_inverse_inertia=body->inverse_inertia;in.friction=friction;
    ConnectedMechanicsEdgeContactResponse response;
    if(frozen && accepted){in=*frozen;response=*accepted;}
    else if(!connected_mechanics_sim_edge_contact_response(&in,&response))return false;
    double weights[2]={1-in.t,in.t};
    for(unsigned i=0;i<2;++i){
        V dv=response.endpoint_delta_velocity[i];
        nodes[i]->velocity_x_m_per_s+=dv.x;nodes[i]->velocity_y_m_per_s+=dv.y;
        /* The normal offset is parallel to n, so its endpoint Jacobian is
         * barycentric. Subtract the normal impulse to isolate friction motion. */
        V friction_dv=add(dv,mul(in.normal,in.inverse_mass[i]*weights[i]*response.normal_impulse));
        nodes[i]->position_x_m+=dt*friction_dv.x;nodes[i]->position_y_m+=dt*friction_dv.y;
    }
    V arm=sub(in.point,in.body_position);
    double normal_arm=core_collision2d_vec2_cross(arm,in.normal);
    body->velocity_mps=add(body->velocity_mps,response.body_delta_velocity);
    body->angular_velocity_radps+=response.body_delta_omega;
    body->position_m=add(body->position_m,mul(sub(response.body_delta_velocity,
        mul(in.normal,body->inverse_mass*response.normal_impulse)),dt));
    body->angle_rad+=dt*(response.body_delta_omega-body->inverse_inertia*normal_arm*response.normal_impulse);
    /* Split overlap correction does not become an extra velocity impulse. */
    double denominator=in.inverse_mass[0]*weights[0]*weights[0]+in.inverse_mass[1]*weights[1]*weights[1]+
        body->inverse_mass+body->inverse_inertia*normal_arm*normal_arm;
    if(denominator>0){
        double correction=fmax(0,manifold.penetration_depth-1e-6)/denominator;
        for(unsigned i=0;i<2;++i){V move=mul(in.normal,-in.inverse_mass[i]*weights[i]*correction);
            nodes[i]->position_x_m+=move.x;nodes[i]->position_y_m+=move.y;}
        body->position_m=add(body->position_m,mul(in.normal,body->inverse_mass*correction));
        body->angle_rad+=body->inverse_inertia*normal_arm*correction;
    }
    readback->edge_contacts++;
    readback->normal_impulse_kg_mps+=response.normal_impulse;
    readback->friction_impulse_kg_mps+=fabs(response.tangent_impulse);
    if(response.applied && friction>0){readback->friction_contacts++;if(!response.sliding)readback->sticking_contacts++;}
    readback->maximum_penetration_m=fmax(readback->maximum_penetration_m,manifold.penetration_depth);
    return true;
}

bool connected_mechanics_sim_mixed_edge_contact(const ConnectedMechanicsCompiledWorld *w,
    ConnectedMechanicsWorldState *state,CoreRigid2DBody *body,size_t ia,size_t ib,
    double friction,double dt,ConnectedMechanicsMixedContactReadback *readback){
    V a=position(&state->particles[ia]),b=position(&state->particles[ib]);
    double coordinate;CoreCollision2DManifold m;
    if(!connected_mechanics_sim_boundary_contact(a,b,w->particle_contact_radius_m,body,&coordinate,&m))return false;
    if(!m.contact_point_count)return true;
    if(body->shape.kind==CORE_COLLISION2D_SHAPE_BOX){
        V n=m.normal_from_a_to_b,tangent=core_collision2d_vec2(-n.y,n.x);
        V u=core_collision2d_rotate(core_collision2d_vec2(1,0),body->angle_rad);
        V v=core_collision2d_vec2(-u.y,u.x);
        double nu=core_collision2d_vec2_dot(n,u),nv=core_collision2d_vec2_dot(n,v);
        double ax=core_collision2d_vec2_dot(a,tangent),bx=core_collision2d_vec2_dot(b,tangent);
        if(fmax(fabs(nu),fabs(nv))>1-1e-10 && fabs(bx-ax)>1e-10){
            V centre=core_collision2d_transform_point(body->shape.offset,body->position_m,body->angle_rad);
            double extent=body->shape.data.box.half_width*fabs(core_collision2d_vec2_dot(u,tangent))+
                body->shape.data.box.half_height*fabs(core_collision2d_vec2_dot(v,tangent));
            double middle=core_collision2d_vec2_dot(centre,tangent);
            double lo=fmax(fmin(ax,bx),middle-extent),hi=fmin(fmax(ax,bx),middle+extent);
            if(hi-lo>1e-9){
                double coordinates[2]={(lo-ax)/(bx-ax),(hi-ax)/(bx-ax)};
                ConnectedMechanicsEdgeContactInput pair[2];ConnectedMechanicsEdgeContactResponse solved[2];
                memset(pair,0,sizeof(pair));bool supported=true;
                for(unsigned k=0;k<2;++k){
                    pair[k].t=fmax(0,fmin(1,coordinates[k]));pair[k].normal=n;pair[k].friction=friction;
                    pair[k].position[0]=a;pair[k].position[1]=b;
                    size_t ids[2]={ia,ib};
                    for(unsigned j=0;j<2;++j){const ConnectedMechanicsRuntimeNodeState *node=&state->particles[ids[j]];
                        pair[k].velocity[j]=core_collision2d_vec2(node->velocity_x_m_per_s,node->velocity_y_m_per_s);pair[k].inverse_mass[j]=inverse_mass(w,ids[j]);}
                    pair[k].point=add(add(mul(a,1-pair[k].t),mul(b,pair[k].t)),mul(n,w->particle_contact_radius_m));
                    pair[k].body_position=body->position_m;pair[k].body_velocity=body->velocity_mps;pair[k].body_omega=body->angular_velocity_radps;
                    pair[k].body_inverse_mass=body->inverse_mass;pair[k].body_inverse_inertia=body->inverse_inertia;
                    double support=core_collision2d_vec2_dot(centre,n)-body->shape.data.box.half_width*fabs(nu)-body->shape.data.box.half_height*fabs(nv);
                    if(core_collision2d_vec2_dot(pair[k].point,n)-support < -1e-6)supported=false;
                }
                bool sticking=supported && connected_mechanics_sim_edge_stick_pair(pair,solved);
                /* Both support features of an extended face are needed to
                 * balance friction torque. Re-evaluate their depth after each
                 * response; a separated endpoint cannot pull on the body. */
                for(unsigned i=0;i<2;++i){
                    double t=fmax(0,fmin(1,coordinates[i]));
                    V point=add(mul(position(&state->particles[ia]),1-t),mul(position(&state->particles[ib]),t));
                    centre=core_collision2d_transform_point(body->shape.offset,body->position_m,body->angle_rad);
                    u=core_collision2d_rotate(core_collision2d_vec2(1,0),body->angle_rad);v=core_collision2d_vec2(-u.y,u.x);
                    double support=core_collision2d_vec2_dot(centre,n)-body->shape.data.box.half_width*fabs(core_collision2d_vec2_dot(u,n))-
                        body->shape.data.box.half_height*fabs(core_collision2d_vec2_dot(v,n));
                    m.penetration_depth=core_collision2d_vec2_dot(point,n)+w->particle_contact_radius_m-support;
                    /* A coupled impulse was solved at the frozen configuration:
                     * apply both halves even if split correction opened a gap. */
                    if(sticking || m.penetration_depth>=-1e-6){m.penetration_depth=fmax(0,m.penetration_depth);
                        if(!respond(w,state,body,ia,ib,friction,dt,t,&m,readback,sticking?&pair[i]:NULL,sticking?&solved[i]:NULL))return false;}
                }
                return true;
            }
        }
    }
    return respond(w,state,body,ia,ib,friction,dt,coordinate,&m,readback,NULL,NULL);
}
