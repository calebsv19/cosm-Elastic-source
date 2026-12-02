#include "connected_mechanics_sim/mechanics/mechanics_coupled.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <math.h>
#include "connected_mechanics_sim/mechanics/mechanics_rigid_material_response.h"
#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#include <string.h>

typedef CoreCollision2DVec2 V;
static V pos(const ConnectedMechanicsRuntimeNodeState *p){return core_collision2d_vec2(p->position_x_m,p->position_y_m);}
static V vel(const ConnectedMechanicsRuntimeNodeState *p){return core_collision2d_vec2(p->velocity_x_m_per_s,p->velocity_y_m_per_s);}
static V add(V a,V b){return core_collision2d_vec2_add(a,b);}
static V sub(V a,V b){return core_collision2d_vec2_sub(a,b);}
static V mul(V a,double s){return core_collision2d_vec2_scale(a,s);}
static double dot(V a,V b){return core_collision2d_vec2_dot(a,b);}
static double weight(const ConnectedMechanicsCompiledWorld *w,size_t i) {
    if(w->particles[i].fixed)return 0;
    for(size_t j=0;j<w->constraint_count;++j)if(w->constraints[j].kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT && w->constraints[j].particle_a_index==i && w->constraints[j].compliance_m_per_n==0)return 0;
    return 1/w->particles[i].mass_kg;
}
static bool excluded(const ConnectedMechanicsMixedScene2D *s,size_t a,size_t b,size_t body) {
    for(size_t i=0;i<s->coupling_count;++i)if(s->couplings[i].body_index==body &&
        (s->couplings[i].particle_index==a || s->couplings[i].particle_index==b))return true;
    return false;
}
static bool deformable_contact(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *s,ConnectedMechanicsRigidWorldState *r,size_t ia,size_t ib,size_t bi,bool edge,CoreRigid2DBody *body) {
    if(excluded(scene,ia,ib,bi))return true;
    CoreCollision2DManifold m;double t;
    ConnectedMechanicsRuntimeNodeState *a=&s->particles[ia],*b=&s->particles[ib];
    if(!connected_mechanics_sim_boundary_contact(pos(a),pos(b),w->particle_contact_radius_m,body,&t,&m))return false;
    if(!m.contact_point_count)return true;
    double u=1-t,wa=weight(w,ia),wb=ia==ib?0:weight(w,ib),effective=wa*u*u+wb*t*t;
    V point=add(mul(pos(a),u),mul(pos(b),t));
    V velocity=add(mul(vel(a),u),mul(vel(b),t));
    CoreRigid2DBody proxy;CoreRigid2DAngularSolverResult result;
    if(!core_rigid2d_body_init_dynamic(&proxy,1001,core_collision2d_shape_circle(w->particle_contact_radius_m),point,velocity,1,core_rigid2d_material(0,0)))return false;
    proxy.inverse_mass=effective;proxy.inverse_inertia=0;proxy.lock_rotation=true;proxy.is_static=effective==0;
    if(effective==0){proxy.mass_kg=0;proxy.inertia_kg_m2=0;}
    if(effective+body->inverse_mass==0)return true;
    CoreRigid2DSolverConfig config=core_rigid2d_solver_config_default();
    config.restitution=0;config.positional_correction_percent=0;config.enable_friction=false;
    /* dt=0: rotation was already integrated once in prediction. */
    if(!core_rigid2d_solver_apply_contact_angular(&proxy,body,&m,config,0,&result))return false;
    V dv=sub(proxy.velocity_mps,velocity);
    if(effective>0) {
        a->velocity_x_m_per_s+=dv.x*wa*u/effective;a->velocity_y_m_per_s+=dv.y*wa*u/effective;
        if(ia!=ib){b->velocity_x_m_per_s+=dv.x*wb*t/effective;b->velocity_y_m_per_s+=dv.y*wb*t/effective;}
    }
    /* Split positional correction: inverse-mass/inertia weighted without
     * converting overlap removal into extra rebound energy. */
    V n=m.normal_from_a_to_b,offset=sub(m.contact_points[0],body->position_m);
    double angular=core_collision2d_vec2_cross(offset,n);
    double denominator=effective+body->inverse_mass+body->inverse_inertia*angular*angular;
    double correction=fmax(0,m.penetration_depth-1e-6)/denominator;
    a->position_x_m-=wa*u*correction*n.x;a->position_y_m-=wa*u*correction*n.y;
    if(ia!=ib){b->position_x_m-=wb*t*correction*n.x;b->position_y_m-=wb*t*correction*n.y;}
    body->position_m=add(body->position_m,mul(n,body->inverse_mass*correction));
    body->angle_rad+=body->inverse_inertia*angular*correction;
    if(edge)r->mixed_contact.edge_contacts++;else r->mixed_contact.point_contacts++;
    r->mixed_contact.maximum_penetration_m=fmax(r->mixed_contact.maximum_penetration_m,m.penetration_depth);
    r->mixed_contact.normal_impulse_kg_mps+=result.normal_impulse_kg_mps;
    return true;
}
static bool rigid_pair(const ConnectedMechanicsMixedScene2D *scene,CoreRigid2DBody *a,CoreRigid2DBody *b,
    uint64_t surface_a,uint64_t surface_b,ConnectedMechanicsMixedContactReadback *readback) {
    if(a->inverse_mass+b->inverse_mass==0)return true;
    CoreCollision2DManifold m;double t;
    if(a->shape.kind==CORE_COLLISION2D_SHAPE_CIRCLE) {
        V p=core_collision2d_transform_point(a->shape.offset,a->position_m,a->angle_rad);
        if(!connected_mechanics_sim_boundary_contact(p,p,a->shape.data.circle.radius,b,&t,&m))return false;
        if(!m.contact_point_count)return true;m.body_a_id=a->id;
    } else if(b->shape.kind==CORE_COLLISION2D_SHAPE_CIRCLE)return rigid_pair(scene,b,a,surface_b,surface_a,readback);
    else {
        V va[4],vb[4];double ax=a->shape.data.box.half_width,ay=a->shape.data.box.half_height;
        double bx=b->shape.data.box.half_width,by=b->shape.data.box.half_height;
        for(size_t i=0;i<4;++i) {int sx=(i==1||i==2)?1:-1,sy=i<2?-1:1;
            va[i]=add(a->shape.offset,core_collision2d_vec2(sx*ax,sy*ay));vb[i]=add(b->shape.offset,core_collision2d_vec2(sx*bx,sy*by));}
        int hit=core_collision2d_contact_convex_polygon_polygon(a->id,b->id,va,4,a->position_m,a->angle_rad,vb,4,b->position_m,b->angle_rad,&m);
        if(hit<0)return false;if(!hit)return true;
        /* The shared polygon query supplies the SAT normal/depth. Its paired
         * support midpoints are not a clipped face contact for unequal boxes.
         * Intersect the support features in tangent space before response. */
        V n=m.normal_from_a_to_b,tangent=core_collision2d_vec2(-n.y,n.x);
        V aw[4],bw[4];double an=-INFINITY,bn=INFINITY;
        for(size_t i=0;i<4;++i){aw[i]=core_collision2d_transform_point(va[i],a->position_m,a->angle_rad);
            bw[i]=core_collision2d_transform_point(vb[i],b->position_m,b->angle_rad);an=fmax(an,dot(aw[i],n));bn=fmin(bn,dot(bw[i],n));}
        double alo=INFINITY,ahi=-INFINITY,blo=INFINITY,bhi=-INFINITY;
        for(size_t i=0;i<4;++i){if(fabs(dot(aw[i],n)-an)<1e-5){alo=fmin(alo,dot(aw[i],tangent));ahi=fmax(ahi,dot(aw[i],tangent));}
            if(fabs(dot(bw[i],n)-bn)<1e-5){blo=fmin(blo,dot(bw[i],tangent));bhi=fmax(bhi,dot(bw[i],tangent));}}
        double lo=fmax(alo,blo),hi=fmin(ahi,bhi);
        m.contact_points[0]=add(mul(n,.5*(an+bn)),mul(tangent,lo));
        m.contact_points[1]=add(mul(n,.5*(an+bn)),mul(tangent,hi));m.contact_point_count=hi-lo>1e-8?2:1;
    }
    m.shape_a_kind=a->shape.kind;m.shape_b_kind=b->shape.kind;

    CoreRigid2DSolverConfig c=core_rigid2d_solver_config_default();CoreRigid2DAngularSolverResult result;
    c.restitution=0;c.enable_friction=false;c.positional_correction_percent=.8;c.positional_slop_m=1e-6;
    int count=m.contact_point_count;V points[2]={m.contact_points[0],m.contact_points[1]};m.contact_point_count=1;
    for(int i=0;i<count;++i){m.contact_points[0]=points[i];
        if(scene->version==5){
            ConnectedMechanicsCoulombResponse response;ConnectedMechanicsResolvedContactMaterial material;
            if(!connected_mechanics_sim_rigid_material_response(a,b,m.contact_points[0],m.normal_from_a_to_b,
                surface_a,surface_b,scene->contact_materials.pairs,scene->contact_materials.pair_count,
                (ConnectedMechanicsContactCoefficients){scene->edge_friction,0},&response,&material))return false;
            readback->normal_impulse_kg_mps+=response.normal_impulse;
            readback->friction_impulse_kg_mps+=fabs(response.tangent_impulse);
            readback->material_contacts++;readback->last_material=material;
            if(response.tangent_impulse!=0){readback->friction_contacts++;if(!response.sliding)readback->sticking_contacts++;}
            /* Split overlap correction changes geometry, never velocity. */
            if(i==0){double correction=.8*fmax(0,m.penetration_depth-1e-6)/(a->inverse_mass+b->inverse_mass);
                a->position_m=sub(a->position_m,mul(m.normal_from_a_to_b,a->inverse_mass*correction));
                b->position_m=add(b->position_m,mul(m.normal_from_a_to_b,b->inverse_mass*correction));}
        }else{
            if(!core_rigid2d_solver_apply_contact_angular(a,b,&m,c,0,&result))return false;
            readback->normal_impulse_kg_mps+=result.normal_impulse_kg_mps;c.positional_correction_percent=0;
        }
    }
    readback->rigid_contacts++;readback->maximum_penetration_m=fmax(readback->maximum_penetration_m,m.penetration_depth);
    return true;
}
static bool covered(const ConnectedMechanicsMixedScene2D *scene,size_t node){
    for(size_t i=0;i<scene->boundary_edge_count;++i)if(scene->boundary_edges[i][0]==node || scene->boundary_edges[i][1]==node)return true;
    return false;
}
static bool deformable_body(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *s,ConnectedMechanicsRigidWorldState *r,CoreRigid2DBody *body,size_t bi,uint64_t surface,double dt){
    for(size_t i=0;i<w->particle_count;++i)if(scene->version<5 && !(scene->contact_mode==3 && covered(scene,i)) &&
        !deformable_contact(scene,w,s,r,i,i,bi,false,body))return false;
    if(scene->contact_mode>=2)for(size_t i=0;i<scene->boundary_edge_count;++i){
        size_t a=scene->boundary_edges[i][0],b=scene->boundary_edges[i][1];
        if(scene->contact_mode==3){
            if(excluded(scene,a,b,bi))continue;
            if(scene->version==5){
                ConnectedMechanicsResolvedContactMaterial material;size_t prior=r->mixed_contact.edge_contacts;
                if(!connected_mechanics_sim_mixed_edge_contact_material(w,s,body,a,b,scene->contact_materials.nodes[a],surface,
                    scene->contact_materials.pairs,scene->contact_materials.pair_count,
                    (ConnectedMechanicsContactCoefficients){scene->edge_friction,0},dt,&r->mixed_contact,&material))return false;
                if(r->mixed_contact.edge_contacts>prior){r->mixed_contact.material_contacts++;r->mixed_contact.last_material=material;}
            }else if(!connected_mechanics_sim_mixed_edge_contact(w,s,body,a,b,scene->edge_friction,dt,&r->mixed_contact))return false;
        }else if(!deformable_contact(scene,w,s,r,a,b,bi,true,body))return false;
    }
    return true;
}
static bool contacts(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *s,ConnectedMechanicsRigidWorldState *r,double dt) {
    for(size_t bi=0;bi<scene->rigid.body_count;++bi) {
        if(!deformable_body(scene,w,s,r,&r->bodies[bi],bi,scene->rigid_surface_ids[bi],dt))return false;
        for(size_t j=bi+1;j<scene->rigid.body_count;++j)if(!rigid_pair(scene,&r->bodies[bi],&r->bodies[j],scene->rigid_surface_ids[bi],scene->rigid_surface_ids[j],&r->mixed_contact))return false;
        for(size_t j=0;j<w->static_collider_count;++j) {
            const ConnectedMechanicsDynamicStaticCollider *f=&w->static_colliders[j];CoreRigid2DBody floor;
            CoreCollision2DShape shape=f->kind==CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE?core_collision2d_shape_circle(f->radius_m):core_collision2d_shape_box(f->half_width_m,f->half_height_m);
            if(!core_rigid2d_body_init_static(&floor,2001+(int)j,shape,core_collision2d_vec2(f->center_x_m,f->center_y_m),0,core_rigid2d_material(0,0)) || !rigid_pair(scene,&r->bodies[bi],&floor,scene->rigid_surface_ids[bi],scene->contact_materials.static_colliders[j],&r->mixed_contact))return false;
        }
    }
    if(scene->contact_mode==3)for(size_t j=0;j<w->static_collider_count;++j){
        const ConnectedMechanicsDynamicStaticCollider *f=&w->static_colliders[j];CoreRigid2DBody floor;
        CoreCollision2DShape shape=f->kind==CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE?core_collision2d_shape_circle(f->radius_m):core_collision2d_shape_box(f->half_width_m,f->half_height_m);
        if(!core_rigid2d_body_init_static(&floor,2001+(int)j,shape,core_collision2d_vec2(f->center_x_m,f->center_y_m),0,core_rigid2d_material(0,0)) ||
            !deformable_body(scene,w,s,r,&floor,SIZE_MAX,scene->contact_materials.static_colliders[j],dt))return false;
    }
    return true;
}
static bool predict_rigid(const ConnectedMechanicsRigidWorld *w,ConnectedMechanicsRigidWorldState *s,double dt) {
    for(size_t i=0;i<w->body_count;++i) {
        CoreRigid2DBody *b=&s->bodies[i];const ConnectedMechanicsRigidBodyDefinition *d=&w->bodies[i];
        if(d->mode!=CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC)continue;
        b->velocity_mps.x+=(w->gravity_x_m_per_s2+d->force_x_n*b->inverse_mass)*dt;
        b->velocity_mps.y+=(w->gravity_y_m_per_s2+d->force_y_n*b->inverse_mass)*dt;
        b->angular_velocity_radps+=d->torque_nm*b->inverse_inertia*dt;
        if(!core_rigid2d_body_integrate(b,dt))return false;
    }
    return true;
}
double connected_mechanics_sim_mixed_contact_required_microsteps(const ConnectedMechanicsMixedScene2D *scene,
    const ConnectedMechanicsCompiledWorld *w, const ConnectedMechanicsWorldState *state,
    const ConnectedMechanicsRigidWorldState *rigid, double dt) {
    if(!scene || !w || !state || !rigid || !isfinite(dt) || dt<=0 ||
        !isfinite(w->particle_contact_radius_m) || w->particle_contact_radius_m<=0 ||
        w->particle_count>sizeof(state->particles)/sizeof(state->particles[0]) ||
        scene->rigid.body_count>sizeof(rigid->bodies)/sizeof(rigid->bodies[0]))return INFINITY;
    double speed=0;
    for(size_t i=0;i<w->particle_count;++i)speed=fmax(speed,hypot(state->particles[i].velocity_x_m_per_s,state->particles[i].velocity_y_m_per_s));
    for(size_t i=0;i<scene->rigid.body_count;++i){const CoreRigid2DBody *b=&rigid->bodies[i];
        double extent=b->shape.kind==CORE_COLLISION2D_SHAPE_CIRCLE?b->shape.data.circle.radius:hypot(b->shape.data.box.half_width,b->shape.data.box.half_height);
        speed=fmax(speed,hypot(b->velocity_mps.x,b->velocity_mps.y)+fabs(b->angular_velocity_radps)*extent);}
    return ceil((2*speed+100*dt)*dt/(.5*w->particle_contact_radius_m));
}

bool connected_mechanics_sim_mixed_contact_step(const ConnectedMechanicsMixedScene2D *scene,const ConnectedMechanicsCompiledWorld *w,
 ConnectedMechanicsWorldState *state,ConnectedMechanicsWorldScratch *scratch,ConnectedMechanicsDynamicRuntime *published,
 ConnectedMechanicsRigidWorldState *rigid,double dt) {
    if(scene && scene->version==6u)return cms_coupled_step(scene,w,state,scratch,published,rigid,dt,NULL);
    if(!scene||!w||!state||!scratch||!published||!rigid||!w->compiled||!state->initialized||!rigid->initialized||
       !isfinite(dt)||dt<=0||!connected_mechanics_sim_mixed_scene2d_validate(scene)||!scene->contact_mode)return false;
    if(scene->version==5 && !connected_mechanics_sim_contact_bindings_equal(&scene->contact_materials,&w->contact_materials))return false;
    ConnectedMechanicsWorldState p=*state;ConnectedMechanicsWorldScratch x=*scratch;
    ConnectedMechanicsDynamicRuntime out=*published;ConnectedMechanicsRigidWorldState r=*rigid;ConnectedMechanicsWorldDiagnostics d;
    memset(&r.mixed_contact,0,sizeof(r.mixed_contact));
    double required=connected_mechanics_sim_mixed_contact_required_microsteps(scene,w,&p,&r,dt);
    if(!isfinite(required)||required>32)return false;
    uint32_t steps=(uint32_t)fmax(4,required);double h=dt/steps;r.mixed_contact.microsteps=steps;
    for(uint32_t step=0;step<steps;++step) {
        double lambda[CONNECTED_MECHANICS_COUPLING_CAPACITY][2]={{0}};
        if(!connected_mechanics_sim_world_accumulate_forces(w,&p,h,&x,&d)||
           !connected_mechanics_sim_world_evaluate_connections(w,&p,&x,&d)||
           !connected_mechanics_sim_world_integrate(w,&p,&x,&d)||!predict_rigid(&scene->rigid,&r,h))return false;
        for(uint32_t iteration=0;iteration<20;++iteration) {
            x.stage=CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED;
            if(!connected_mechanics_sim_world_constraint_sweep(w,&p,&x,&d,iteration==0)||
               !connected_mechanics_sim_coupling_sweep(scene,w,&p,&r,h,lambda)||
               (scene->contact_mode!=3 && !connected_mechanics_sim_world_resolve_static_contacts(w,&p,&x,&d))||!contacts(scene,w,&p,&r,h))return false;
        }
        x.stage=CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED;
        if(!connected_mechanics_sim_world_measure(w,&p,&x,&d)||!connected_mechanics_sim_world_publish(w,&p,&x,&out,&d))return false;
    }
    for(size_t i=0;i<w->particle_count;++i){V v=vel(&p.particles[i]);double mass=w->particles[i].mass_kg;
        r.mixed_contact.kinetic_energy_j+=.5*mass*dot(v,v);r.mixed_contact.momentum_x_kg_mps+=mass*v.x;r.mixed_contact.momentum_y_kg_mps+=mass*v.y;}
    for(size_t i=0;i<scene->rigid.body_count;++i){CoreRigid2DBody *b=&r.bodies[i];if(!core_rigid2d_body_validate(b))return false;
        if(b->is_static)continue;r.mixed_contact.kinetic_energy_j+=.5*b->mass_kg*dot(b->velocity_mps,b->velocity_mps)+.5*b->inertia_kg_m2*b->angular_velocity_radps*b->angular_velocity_radps;
        r.mixed_contact.momentum_x_kg_mps+=b->mass_kg*b->velocity_mps.x;r.mixed_contact.momentum_y_kg_mps+=b->mass_kg*b->velocity_mps.y;}
    if(!isfinite(r.mixed_contact.kinetic_energy_j))return false;
    *state=p;*scratch=x;*published=out;*rigid=r;return true;
}
