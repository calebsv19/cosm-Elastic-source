#include "control_internal.h"
#include "connected_mechanics_sim/session/session.h"
void cms_world2d_object_ledger_json(const CmsWorld2DOwner *w,uint64_t id,CmsOutput *o)
{
    if(cms_world2d_definition(w)->schema!=CMS_WORLD2D_LEDGER_SCHEMA){cms_out(o,"null");return;}
    CmsWorld2DObjectLedger l;double initial=0;
    if(!cms_world2d_object_ledger(w,id,&l)||!cms_world2d_object_initial_energy(w,id,&initial)){o->valid=false;return;}
    cms_out(o,"{\"schema\":\"cms-world2d-object-ledger/v1\",\"interval_origin\":\"source compilation; exact continuation preserves totals\",\"initial_mechanical_j\":%.17g,\"external_work_j\":%.17g,\"material_loss_j\":%.17g,\"contact_energy_removed_j\":%.17g,\"exact_constraint_work_j\":%.17g,\"integration_defect_j\":%.17g,\"closure\":\"E-E0=W-D-C+Q+I; contact is signed transfer/removal, not heat; Q is exact-row kinetic/virtual work; sum(Q+I) equals world integration defect to roundoff\"}",initial,l.external_work_j,l.damping_loss_j,l.contact_loss_j,l.exact_work_j,l.integration_defect_j);
}
static const char *result_name(CmsWorld2DResult result)
{
    static const char *const names[]={"ok","invalid","capacity","reference","allocation","unsupported","work_limit","motion_limit","nonfinite","constraint_limit","material_limit"};
    return (unsigned)result<sizeof(names)/sizeof(names[0])?names[(unsigned)result]:"unknown";
}
static void key_json(CmsOutput *o,CmsWorld2DKey key)
{cms_out(o,"{\"object\":\"%llu\",\"element\":\"%llu\"}",(unsigned long long)key.object,(unsigned long long)key.element);}
void cms_world2d_history_json(const CmsWorld2DOwner *w,size_t offset,size_t capacity,CmsOutput *o)
{
    CmsWorld2DContactHistory h;if(!cms_world2d_contact_history(w,&h)){o->valid=false;return;}
    cms_out(o,"{\"available\":%s,\"coverage\":\"final microstep of committed outer ticks; not complete impact history\",\"retention_capacity\":%u,\"retained\":\"%llu\",\"dropped\":\"%llu\",\"first_sequence\":\"%llu\",\"next_sequence\":\"%llu\",\"accepted_tick\":\"%llu\",\"rows\":[",h.available?"true":"false",CMS_WORLD2D_HISTORY_CAPACITY,(unsigned long long)h.retained,(unsigned long long)h.dropped,(unsigned long long)h.first_sequence,(unsigned long long)h.next_sequence,(unsigned long long)h.accepted_tick);
    size_t count=0;if(h.available){if(offset>h.retained){o->valid=false;return;}count=(size_t)h.retained-offset;if(count>capacity)count=capacity;}
    for(size_t at=0;at<count;){
        CmsWorld2DContactRecord rows[32];size_t n=0,cap=count-at;if(cap>32)cap=32;
        if(!cms_world2d_contact_page(w,offset+at,rows,cap,&n)||n==0){o->valid=false;return;}
        for(size_t i=0;i<n;i++){
            const CmsWorld2DContactRecord *r=&rows[i];if(at+i)cms_out(o,",");
            double end=(double)r->tick/120.0;
            cms_out(o,"{\"sequence\":\"%llu\",\"tick\":\"%llu\",\"substeps\":%llu,\"interval_s\":[%.17g,%.17g],\"object_a\":\"%llu\",\"object_b\":\"%llu\",\"feature_a\":\"%llu\",\"feature_b\":\"%llu\",\"feature_kind_a\":%llu,\"feature_kind_b\":%llu,\"normal_a_to_b\":[%.17g,%.17g],\"normal_impulse_ns\":%.17g,\"tangent_impulse_ns\":%.17g,\"gap_m\":%.17g,\"normal_velocity_m_s\":%.17g,\"tangent_velocity_m_s\":%.17g,\"target_velocity_m_s\":%.17g,\"friction\":%.17g}",(unsigned long long)r->sequence,(unsigned long long)r->tick,(unsigned long long)r->substeps,end-1/(120*(double)r->substeps),end,(unsigned long long)r->object_a,(unsigned long long)r->object_b,(unsigned long long)r->feature_a,(unsigned long long)r->feature_b,(unsigned long long)r->feature_kind_a,(unsigned long long)r->feature_kind_b,r->normal_x,r->normal_y,r->normal_impulse_ns,r->tangent_impulse_ns,r->gap_m,r->normal_velocity_ms,r->tangent_velocity_ms,r->target_velocity_ms,r->friction);
        }
        at+=n;
    }
    cms_out(o,"],\"offset\":%zu,\"returned\":%zu,\"feature_kind_units\":\"0 rigid object, 1 boundary edge, 2 boundary vertex\",\"tangent\":\"(-normal_y,normal_x)\",\"unavailable\":[\"per_feature_work_partition\",\"certified_friction_heat\"]}",offset,count);
}
void cms_world2d_readback(const ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o)
{
    if(!c->world2d_owner){cms_error(o,"unsupported","Select a world source first");return;}
    if((q->expected.session_id||q->expected.run_id||q->expected.source_revision||q->expected.accepted_revision)&&!connected_mechanics_sim_session_identity_equal(q->expected,connected_mechanics_sim_session_identity(c))){cms_error(o,"stale","Diagnostic page expected identity changed; no mixed-state page returned");return;}
    const CmsWorld2DDefinition *d=cms_world2d_definition(c->world2d_owner);CmsWorld2DReport r;
    if(q->args[0]==3){
        CmsWorld2DContactHistory history;
        if(q->args[2]>32||!cms_world2d_contact_history(c->world2d_owner,&history)||q->args[1]>history.retained){cms_error(o,"invalid","Contact history page bounds invalid");return;}
        cms_out(o,"{\"code\":\"ok\",\"schema\":\"cms-world2d-contact-history/v1\",\"model\":\"%s\",\"identity\":",cms_world2d_model(c->world2d_owner));cms_identity_json(o,connected_mechanics_sim_session_identity(c));
        cms_out(o,",\"contact_history\":");cms_world2d_history_json(c->world2d_owner,(size_t)q->args[1],(size_t)q->args[2],o);cms_out(o,"}");return;
    }
    if(q->args[0]>2||q->args[2]>32||!cms_world2d_report(c->world2d_owner,&r)){cms_error(o,"invalid","World collection/page bounds invalid");return;}
    size_t total=q->args[0]==0?d->object_count:q->args[0]==1?d->point_count:d->constraint_count;
    if(q->args[1]>total){cms_error(o,"invalid","Offset beyond world collection");return;}
    size_t start=(size_t)q->args[1],count=total-start;if(count>q->args[2])count=(size_t)q->args[2];
    cms_out(o,"{\"code\":\"ok\",\"schema\":\"cms-world2d-readback/v1\",\"identity\":");cms_identity_json(o,connected_mechanics_sim_session_identity(c));
    cms_out(o,",\"ledger_origin\":\"source compilation; restored continuation preserves cumulative losses/work; mechanical energy is instantaneous\",\"last_tick_interval_s\":");if(r.accepted_tick)cms_out(o,"[%.17g,%.17g]",(double)(r.accepted_tick-1)/120.0,r.accepted_time);else cms_out(o,"null");
    cms_out(o,",\"units\":\"SI; XY +Y up; meters kilograms seconds radians\",\"tick\":\"%llu\",\"time_s\":%.17g,\"total\":%zu,\"returned\":%zu,\"world_energy_ledger\":{\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"mechanical_j\":%.17g,\"material_loss_j\":%.17g,\"contact_energy_removed_j\":%.17g,\"external_work_j\":%.17g,\"integration_defect_j\":%.17g},\"exact_residual_m\":%.17g,\"contact_count\":%llu,\"attempt\":{\"result_name\":\"%s\",\"result\":%u,\"work\":\"%llu\"},\"rows\":[",(unsigned long long)r.accepted_tick,r.accepted_time,total,count,r.kinetic_j,r.elastic_j,r.gravity_j,r.mechanical_j,r.damping_loss_j,r.contact_loss_j,r.external_work_j,r.integration_defect_j,r.exact_residual_m,(unsigned long long)r.contact_count,result_name(c->world2d_attempt.result),(unsigned)c->world2d_attempt.result,(unsigned long long)c->world2d_attempt.attempted_work);
    for(size_t i=start;i<start+count;i++){
        if(i!=start)cms_out(o,",");
        if(q->args[0]==0){const CmsWorld2DObject *a=&d->objects[i];cms_out(o,"{\"object\":\"%llu\",\"kind\":%u,\"mass_kg\":%.17g,\"radius_m\":%.17g,\"friction\":%.17g,\"restitution\":%.17g,\"per_object_energy_j\":",(unsigned long long)a->id,(unsigned)a->kind,a->mass,a->radius,a->friction,a->restitution);
            CmsWorld2DObjectEnergy energy;if(!cms_world2d_object_energy(c->world2d_owner,a->id,&energy)){o->valid=false;return;}
            cms_out(o,"%.17g,\"energy_components_j\":{\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"mechanical_j\":%.17g},\"cumulative_ledger\":",energy.mechanical_j,energy.kinetic_j,energy.elastic_j,energy.gravity_j,energy.mechanical_j);
            cms_world2d_object_ledger_json(c->world2d_owner,a->id,o);cms_out(o,",\"last_tick_row_reaction\":");
            CmsWorld2DObjectReaction reaction;if(!cms_world2d_object_reaction(c->world2d_owner,a->id,&reaction)){o->valid=false;return;}
            cms_out(o,"{\"linear_ns\":[%.17g,%.17g],\"angular_nms\":%.17g,\"angular_reference\":\"%s\",\"scope\":\"contact and exact constraint applied impulses; excludes material/gravity/authored loads and uncomputed holding forces\"},\"state\":",reaction.x_ns,reaction.y_ns,reaction.angular_nms,a->kind>CMS_WORLD2D_RIGID_BOX?"world_origin":"instantaneous_rigid_center");
            CmsWorld2DBodyState b;if(cms_world2d_body_state(c->world2d_owner,a->id,&b))cms_out(o,"{\"x_m\":%.17g,\"y_m\":%.17g,\"angle_rad\":%.17g,\"vx_m_s\":%.17g,\"vy_m_s\":%.17g,\"omega_rad_s\":%.17g,\"last_tick_reaction_ns\":[%.17g,%.17g],\"last_tick_angular_reaction_nms\":%.17g}",b.x,b.y,b.angle,b.vx,b.vy,b.omega,b.reaction_x_ns,b.reaction_y_ns,b.reaction_angular_nms);
            else cms_out(o,"null");cms_out(o,"}");
        }else if(q->args[0]==1){const CmsWorld2DPoint *a=&d->points[i];CmsWorld2DPointState b;if(!cms_world2d_point_state(c->world2d_owner,a->key,&b)){o->valid=false;return;}
            cms_out(o,"{\"key\":");key_json(o,a->key);cms_out(o,",\"x_m\":%.17g,\"y_m\":%.17g,\"vx_m_s\":%.17g,\"vy_m_s\":%.17g,\"mass_kg\":%.17g,\"fixed\":%s}",b.x,b.y,b.vx,b.vy,a->mass,a->fixed?"true":"false");
        }else{const CmsWorld2DConstraint *a=&d->constraints[i];cms_out(o,"{\"object\":\"%llu\",\"element\":\"%llu\",\"kind\":%u,\"points\":[",(unsigned long long)a->object,(unsigned long long)a->id,(unsigned)a->kind);
            size_t arity=a->kind==CMS_WORLD2D_EDGE||a->kind==CMS_WORLD2D_TENSION?2:a->kind==CMS_WORLD2D_BEND||(a->kind==CMS_WORLD2D_TRIANGLE||a->kind==CMS_WORLD2D_NEO_TRIANGLE)?3:1;for(size_t j=0;j<arity;j++){if(j)cms_out(o,",");key_json(o,a->point[j]);}cms_out(o,"],\"coefficient_units\":");cms_string(o,a->kind==CMS_WORLD2D_EDGE||a->kind==CMS_WORLD2D_TENSION?"rest m; stiffness N/m; damping N s/m":a->kind==CMS_WORLD2D_BEND?"rest rad; stiffness N m/rad; damping N m s/rad":a->kind==CMS_WORLD2D_TRIANGLE?"plane-stress-stvk/v1; Young Pa; Poisson dimensionless; thickness m; damping Pa s":a->kind==CMS_WORLD2D_NEO_TRIANGLE?"planar-neo-hookean/v1; small-strain E Pa and Poisson; thickness m; Green-strain viscosity Pa s":"exact constraint; target m; stiffness/damping not applicable");cms_out(o,",\"rigid\":\"%llu\",\"rest\":%.17g,\"stiffness\":%.17g,\"damping\":%.17g,\"young_pa\":%.17g,\"poisson\":%.17g,\"thickness_m\":%.17g,\"target_m\":[%.17g,%.17g]}",(unsigned long long)a->rigid,a->rest,a->stiffness,a->damping,a->young,a->poisson,a->thickness,a->target_x,a->target_y);
        }
    }
    cms_out(o,"],\"unavailable\":[%s%s\"certified_friction_heat\"]}",d->schema==CMS_WORLD2D_LEDGER_SCHEMA?"":"\"per_object_cumulative_work_loss_partition\",",d->schema>=CMS_WORLD2D_HISTORY_SCHEMA?"":"\"accepted_contact_feature_history\",");
}
