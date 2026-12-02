#include "connected_mechanics_sim/session/session.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static ConnectedMechanicsSessionEntityId id(const ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionEntityKind kind,size_t index) {
    ConnectedMechanicsSessionEntityId value;
    memset(&value,0,sizeof(value));value.session_id=c->session.session_id;
    value.source_revision=c->command_system.applied_revision;value.kind=kind;value.index=index;
    return value;
}
static ConnectedMechanicsSessionMetric number(double value,const char *units) {
    ConnectedMechanicsSessionMetric m={0}; m.value=value; m.available=isfinite(value);
    (void)snprintf(m.units,sizeof(m.units),"%s",units);
    if(!m.available)(void)snprintf(m.reason,sizeof(m.reason),"Non-finite measurement");
    return m;
}
static void unavailable(ConnectedMechanicsSessionMetric *m,const char *reason) {
    memset(m,0,sizeof(*m));(void)snprintf(m->reason,sizeof(m->reason),"%s",reason);
}
static bool row(const ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionCollection collection,size_t index,ConnectedMechanicsSessionEntity *r) {
    ConnectedMechanicsSessionCapability cap=connected_mechanics_sim_session_capability(c);
    memset(r,0,sizeof(*r));
#define MISSING(field) unavailable(&r->field,"Not produced for this entity")
    MISSING(x);MISSING(y);MISSING(z);MISSING(velocity_z);MISSING(velocity_x);MISSING(velocity_y);MISSING(mass);
    MISSING(angle);MISSING(rest);MISSING(compliance);MISSING(residual);
#undef MISSING
    if(cap.backend==CMS_SESSION_SURFACE3D) {
        const CmsCloth3dWorld *w=&c->cloth3d_world;
        if(collection==CMS_SESSION_ENTITIES) {
            if(index>=w->point_count)return false;r->id=id(c,CMS_ENTITY_POINT,index);r->fixed=w->inverse_mass[index]==0;
            (void)snprintf(r->name,sizeof(r->name),"point/%zu/%zu",index/w->source.grid,index%w->source.grid);
            r->x=number(w->position[index].x,"m");r->y=number(w->position[index].y,"m");r->z=number(w->position[index].z,"m");
            r->velocity_x=number(w->velocity[index].x,"m/s");r->velocity_y=number(w->velocity[index].y,"m/s");r->velocity_z=number(w->velocity[index].z,"m/s");r->mass=number(w->mass_kg[index],"kg");
        } else {
            if(index>=3*w->triangle_count+w->hinge_count)return false;r->id=id(c,CMS_ENTITY_CONSTRAINT,index);
            (void)snprintf(r->name,sizeof(r->name),"surface_constraint/%zu",index);
            if(index<3*w->triangle_count) {unsigned family=(unsigned)(index%3);const CmsCloth3dTriangle *k=&w->triangles[index/3];CmsVec3 p[3],g[3];double value;
                r->endpoint_count=3;for(unsigned i=0;i<3;i++){r->endpoints[i]=id(c,CMS_ENTITY_POINT,k->v[i]);p[i]=w->position[k->v[i]];}
                if(!cms_c3_membrane(k,p,family,&value,g))return false;
                (void)snprintf(r->family,sizeof(r->family),"%s",family==0?"warp Green strain":family==1?"weft Green strain":"shear Green strain");
                double stiffness=family==0?w->source.warp_n_m:family==1?w->source.weft_n_m:w->source.shear_n_m;
                r->rest=number(0,"strain");r->residual=number(fabs(value),"strain");r->compliance=number(1/(stiffness*k->area_m2),"1/J");
            } else {const CmsCloth3dHinge *k=&w->hinges[index-3*w->triangle_count];CmsVec3 p[4],g[4];double angle;
                r->endpoint_count=4;for(unsigned i=0;i<4;i++){r->endpoints[i]=id(c,CMS_ENTITY_POINT,k->v[i]);p[i]=w->position[k->v[i]];}
                if(!cms_c3_dihedral(p,&angle,g))return false;(void)snprintf(r->family,sizeof(r->family),"dihedral bending");
                r->rest=number(k->rest_rad,"rad");r->residual=number(fabs(angle-k->rest_rad),"rad");r->compliance=number(1/(w->source.bend_nm*k->weight),"1/J");
            }
        }return true;
    }
    if(cap.backend==CMS_SESSION_CLOTH) {
        const ConnectedMechanicsScalableClothWorld *w=&c->scalable_cloth_world;
        if(collection==CMS_SESSION_ENTITIES) {
            if(index>=w->point_count)return false;
            const ConnectedMechanicsScalableClothPoint *p=&w->points[index];
            r->id=id(c,CMS_ENTITY_POINT,index); r->fixed=w->inverse_masses_per_kg[index]==0;
            (void)snprintf(r->name,sizeof(r->name),"point/%zu/%zu",index/w->source.columns,index%w->source.columns);
            r->x=number(p->x_m,"m");r->y=number(p->y_m,"m");r->mass=number(w->source.point_mass_kg,"kg");
            double dt=w->quality_diagnostics.substep_dt_seconds;
            if(w->step_count>0 && dt>0) {
                r->velocity_x=number((p->x_m-p->previous_x_m)/dt,"m/s");
                r->velocity_y=number((p->y_m-p->previous_y_m)/dt,"m/s");
            }
        } else {
            if(index>=w->constraint_count)return false;
            const ConnectedMechanicsScalableClothDistanceConstraint *k=&w->constraints[index];
            r->id=id(c,CMS_ENTITY_CONSTRAINT,index);r->endpoint_count=2;
            r->endpoints[0]=id(c,CMS_ENTITY_POINT,k->point_a_index);r->endpoints[1]=id(c,CMS_ENTITY_POINT,k->point_b_index);
            (void)snprintf(r->name,sizeof(r->name),"constraint/%zu",index);
            (void)snprintf(r->family,sizeof(r->family),"%s",k->family==CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL?"stretch":
                k->family==CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR?"shear":"bend");
            r->rest=number(k->rest_length_m,"m");r->compliance=number(k->compliance_m_per_n,"m/N");
            const ConnectedMechanicsScalableClothPoint *a=&w->points[k->point_a_index],*b=&w->points[k->point_b_index];
            r->residual=number(fabs(hypot(a->x_m-b->x_m,a->y_m-b->y_m)-k->rest_length_m),"m");
        }
        return true;
    }
    size_t points=cap.backend==CMS_SESSION_RIGID?0:c->dynamic_world.particle_count;
    size_t springs=cap.backend==CMS_SESSION_RIGID?0:c->dynamic_world.connection_count;
    size_t constraints=cap.backend==CMS_SESSION_RIGID?0:c->dynamic_world.constraint_count;
    if(collection==CMS_SESSION_ENTITIES) {
        if(index<points) {
            const ConnectedMechanicsWorldParticle *p=&c->dynamic_world.particles[index];
            const ConnectedMechanicsRuntimeNodeState *s=&c->dynamic_world_state.particles[index];
            r->id=id(c,CMS_ENTITY_POINT,index);r->fixed=p->fixed;
            (void)snprintf(r->name,sizeof(r->name),"%s",p->id);
            r->x=number(s->position_x_m,"m");r->y=number(s->position_y_m,"m");
            r->velocity_x=number(s->velocity_x_m_per_s,"m/s");r->velocity_y=number(s->velocity_y_m_per_s,"m/s");
            r->mass=number(p->mass_kg,"kg");
        } else {
            index-=points;if(!c->rigid_published || index>=c->rigid_world.body_count)return false;
            const CoreRigid2DBody *b=&c->rigid_world_state.bodies[index];
            r->id=id(c,CMS_ENTITY_BODY,index);r->fixed=b->is_static;
            (void)snprintf(r->name,sizeof(r->name),"%s",c->rigid_world.bodies[index].id);
            r->x=number(b->position_m.x,"m");r->y=number(b->position_m.y,"m");
            r->velocity_x=number(b->velocity_mps.x,"m/s");r->velocity_y=number(b->velocity_mps.y,"m/s");
            r->mass=number(b->mass_kg,"kg");r->angle=number(b->angle_rad,"rad");
        }
    } else if(index<springs) {
        const ConnectedMechanicsWorldConnection *k=&c->dynamic_world.connections[index];
        r->id=id(c,CMS_ENTITY_SPRING,index); r->endpoint_count=2;
        r->endpoints[0]=id(c,CMS_ENTITY_POINT,k->particle_a_index);r->endpoints[1]=id(c,CMS_ENTITY_POINT,k->particle_b_index);
        (void)snprintf(r->name,sizeof(r->name),"%s",k->id);(void)snprintf(r->family,sizeof(r->family),"spring-damper");
        r->rest=number(k->rest_length_m,"m");
        if(c->sim_loop.tick_index>0)r->residual=number(c->dynamic_world_state.connections[index].extension_m,"m");
    } else if((index-=springs)<constraints) {
        const ConnectedMechanicsWorldConstraint *k=&c->dynamic_world.constraints[index];
        r->id=id(c,CMS_ENTITY_CONSTRAINT,index); r->endpoint_count=k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT?1:
            k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA || k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE?3:2;
        r->endpoints[0]=id(c,CMS_ENTITY_POINT,k->particle_a_index);r->endpoints[1]=id(c,CMS_ENTITY_POINT,k->particle_b_index);
        r->endpoints[2]=id(c,CMS_ENTITY_POINT,k->particle_c_index);
        (void)snprintf(r->name,sizeof(r->name),"%s",k->id);
        static const char *const kinds[]={"pin","distance","area","tension","angle"};
        (void)snprintf(r->family,sizeof(r->family),"%s",kinds[k->kind-1]);
        const char *units=k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA?"m2":k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE?"rad":"m";
        double rest=k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA?k->rest_area_m2:k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE?k->rest_angle_rad:k->rest_length_m;
        if(k->kind!=CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT)r->rest=number(rest,units);
        if(k->kind!=CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA)
            r->compliance=number(k->compliance_m_per_n,k->kind==CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE?"rad/Nm":"m/N");
        else unavailable(&r->compliance,"Area compliance has legacy solver units; no SI conversion contract");
        if(c->dynamic_world_state.constraints[index].solved)r->residual=number(c->dynamic_world_state.constraints[index].residual_m,units);
    } else {
        index-=constraints;
        size_t joints=c->rigid_published?c->rigid_world.joint_count:0;
        if(index<joints) {
            const ConnectedMechanicsRigidJointDefinition *k=&c->rigid_world.joints[index];
            r->id=id(c,CMS_ENTITY_JOINT,index);r->endpoint_count=1;
            r->endpoints[0]=id(c,CMS_ENTITY_BODY,k->body_a_index);
            if(k->body_b_index<c->rigid_world.body_count){r->endpoint_count=2;r->endpoints[1]=id(c,CMS_ENTITY_BODY,k->body_b_index);}
            (void)snprintf(r->name,sizeof(r->name),"%s",k->id);(void)snprintf(r->family,sizeof(r->family),"rigid joint/%u",(unsigned)k->kind);
            if(k->kind==CONNECTED_MECHANICS_RIGID_JOINT_ROPE || k->kind==CONNECTED_MECHANICS_RIGID_JOINT_PULLEY)
                r->rest=number(k->target_length_m,"m");
            if(c->sim_loop.tick_index>0)r->residual=number(c->rigid_world_state.joint_residual_m[index],
                k->kind==CONNECTED_MECHANICS_RIGID_JOINT_MOTOR?"rad/s":"m");
        } else {
            index-=joints;
            const ConnectedMechanicsMixedScene2D *s=&c->project_session.document.mixed_scene;
            if(!c->project_session.document.mixed_scene_present || index>=s->coupling_count)return false;
            const ConnectedMechanicsCoupling *k=&s->couplings[index];
            r->id=id(c,CMS_ENTITY_ATTACHMENT,index);r->endpoint_count=2;
            r->endpoints[0]=id(c,CMS_ENTITY_POINT,k->particle_index);r->endpoints[1]=id(c,CMS_ENTITY_BODY,k->body_index);
            (void)snprintf(r->name,sizeof(r->name),"%s",k->id);(void)snprintf(r->family,sizeof(r->family),"bidirectional attachment");
            r->compliance=number(k->compliance_m_per_n,"m/N");
        }
    }
    return true;
}
ConnectedMechanicsSessionQueryReceipt connected_mechanics_sim_session_query(const ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionCollection collection,
    size_t offset,ConnectedMechanicsSessionEntity *rows,size_t capacity) {
    ConnectedMechanicsSessionQueryReceipt r={0};
    if(!c || !c->session.initialized || (capacity && !rows) || (unsigned)collection>(unsigned)CMS_SESSION_CONTACTS) {
        r.code=CMS_SESSION_INVALID;return r;
    }
    r.identity=connected_mechanics_sim_session_identity(c);r.accepted_tick=c->sim_loop.tick_index;r.accepted_time_seconds=c->sim_loop.simulation_time_seconds;
    ConnectedMechanicsSessionCapability cap=connected_mechanics_sim_session_capability(c);
    if(collection==CMS_SESSION_CONTACTS || cap.backend==CMS_SESSION_LIVE3D || cap.backend==CMS_SESSION_STATIC || cap.backend==CMS_SESSION_WORLD2D) {
        r.code=CMS_SESSION_UNSUPPORTED;
        (void)snprintf(r.reason,sizeof(r.reason),"%s",cap.backend==CMS_SESSION_LIVE3D?"Live3D uses accepted state/restart readback; entity query schema unavailable":collection==CMS_SESSION_CONTACTS?"Only aggregate contacts retained; pair ledger unavailable":"Static comparison has no dynamic entity runtime");return r;
    }
    r.available=true;
    if(cap.backend==CMS_SESSION_SURFACE3D)r.total=collection==CMS_SESSION_ENTITIES?c->cloth3d_world.point_count:3*c->cloth3d_world.triangle_count+c->cloth3d_world.hinge_count;
    else if(cap.backend==CMS_SESSION_CLOTH) r.total=collection==CMS_SESSION_ENTITIES?c->scalable_cloth_world.point_count:c->scalable_cloth_world.constraint_count;
    else {
        size_t points=cap.backend==CMS_SESSION_RIGID?0:c->dynamic_world.particle_count;
        size_t links=cap.backend==CMS_SESSION_RIGID?0:c->dynamic_world.connection_count+c->dynamic_world.constraint_count;
        if(collection==CMS_SESSION_ENTITIES)r.total=points+(c->rigid_published?c->rigid_world.body_count:0);
        else r.total=links+(c->rigid_published?c->rigid_world.joint_count:0)+
            (c->project_session.document.mixed_scene_present?c->project_session.document.mixed_scene.coupling_count:0);
    }
    size_t remaining=offset<r.total?r.total-offset:0;
    r.returned=remaining<capacity?remaining:capacity;r.truncated=r.returned<remaining;
    for(size_t i=0;i<r.returned;i++)if(!row(c,collection,offset+i,&rows[i])){r.code=CMS_SESSION_FAILED;r.returned=i;break;}
    return r;
}
ConnectedMechanicsSessionQueryReceipt connected_mechanics_sim_session_selected(const ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionEntityId target,ConnectedMechanicsSessionEntity *out) {
    ConnectedMechanicsSessionQueryReceipt r={0};
    if(!c || !out){r.code=CMS_SESSION_INVALID;return r;}
    r.identity=connected_mechanics_sim_session_identity(c);r.accepted_tick=c->sim_loop.tick_index;r.accepted_time_seconds=c->sim_loop.simulation_time_seconds;
    if(target.session_id!=r.identity.session_id || target.source_revision!=r.identity.source_revision){r.code=CMS_SESSION_STALE;return r;}
    ConnectedMechanicsSessionCollection collection=target.kind<=CMS_ENTITY_BODY?CMS_SESSION_ENTITIES:CMS_SESSION_LINKS;
    ConnectedMechanicsSessionQueryReceipt count=connected_mechanics_sim_session_query(c,collection,0,NULL,0);
    if(!count.available)return count;
    /* Fixed collection bounds (up to 5826), no allocation and no solver mutation. */
    for(size_t i=0;i<count.total;i++) {
        ConnectedMechanicsSessionEntity candidate;
        if(row(c,collection,i,&candidate) && candidate.id.kind==target.kind && candidate.id.index==target.index) {
            *out=candidate;r.available=true;r.total=r.returned=1;return r;
        }
    }
    r.code=CMS_SESSION_INVALID;(void)snprintf(r.reason,sizeof(r.reason),"Source-qualified entity does not exist");return r;
}
