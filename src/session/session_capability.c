#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include <stdio.h>
#include <string.h>
ConnectedMechanicsSessionCapability connected_mechanics_sim_session_capability(const ConnectedMechanicsAppContext *c) {
    ConnectedMechanicsSessionCapability d={0};
    d.backend=CMS_SESSION_STATIC;
    if(c&&c->live3d)d.backend=CMS_SESSION_LIVE3D;
    else if(c&&c->world2d_owner)d.backend=CMS_SESSION_WORLD2D;
    else if(c && c->mechanics_published && !c->dynamic_published) d.backend=CMS_SESSION_STATIC;
    else if(c && c->cloth3d_active)d.backend=CMS_SESSION_SURFACE3D;
    else if(c && c->scalable_cloth_active)d.backend=CMS_SESSION_CLOTH;
    else if(c && c->rigid_published) d.backend=connected_mechanics_sim_coupling_active(c) ||
        c->project_session.document.mixed_scene.contact_mode>0 ? CMS_SESSION_MIXED : CMS_SESSION_RIGID;
    else if(c && c->dynamic_published)d.backend=CMS_SESSION_SMALL;
    static const char *const names[]={"Static comparison","Small deformable","Rigid 2D","Mixed 2D","Scalable cloth","Surface cloth 3D","Multi-object world 2D","Live connected 3D"};
    (void)snprintf(d.backend_name,sizeof(d.backend_name),"%s",names[d.backend]);
    bool live=c && c->sim_initialized && d.backend!=CMS_SESSION_STATIC;
    d.play=d.step=d.reset=d.exact_horizon=live;
    d.apply_source=c && c->sim_initialized;
    d.edit_draft=live &&
        (d.backend!=CMS_SESSION_MIXED || connected_mechanics_sim_mixed_edit_supported(c));
    d.maximum_horizon_ticks=CONNECTED_MECHANICS_MAX_OFFLINE_HORIZON_TICKS;
    if(d.backend==CMS_SESSION_LIVE3D){
        d.edit_draft=false;d.point_capacity=25;d.body_capacity=1;d.source_version=1;
        snprintf(d.profile,sizeof(d.profile),"exploratory_sphere_patch_v1");
        snprintf(d.restriction,sizeof(d.restriction),"Step=2ticks/1 joint window; nominated triangle10 only; paused parameter edits; .cms restart");
        snprintf(d.calibration,sizeof(d.calibration),"Exploratory duration; diagnostic0.2s qualification is separate");
    } else if(d.backend==CMS_SESSION_WORLD2D) {
        d.play=c->run_mode==CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE;d.edit_draft=false;d.point_capacity=CMS_WORLD2D_MAX_POINTS;d.body_capacity=CMS_WORLD2D_MAX_RIGID;d.constraint_capacity=CMS_WORLD2D_MAX_CONSTRAINTS;d.source_version=cms_world2d_definition(c->world2d_owner)->schema;
        const CmsWorld2DDefinition *world=cms_world2d_definition(c->world2d_owner);
        for(size_t i=0;i<world->object_count;i++)for(size_t j=i+1;j<world->object_count;j++)
            if(cms_world2d_collision_pair(c->world2d_owner,world->objects[i].id,world->objects[j].id))d.contact_mode=1u;
        (void)snprintf(d.profile,sizeof(d.profile),"%s",cms_world2d_model(c->world2d_owner));
        (void)snprintf(d.restriction,sizeof(d.restriction),"Bounded 2D world; agent candidates validate and Apply while paused; no .cms save");
        (void)snprintf(d.calibration,sizeof(d.calibration),"Selected representative worlds; wider materials and contacts remain exploratory");
    } else if(d.backend==CMS_SESSION_SURFACE3D) {
        d.edit_draft=false;d.point_capacity=81;d.constraint_capacity=560;
        d.maximum_horizon_ticks=cms_c3_horizon(&c->cloth3d_world.source);d.source_version=c->cloth3d_world.source.version;d.contact_mode=c->cloth3d_world.source.plane_enabled?1u:0u;
        (void)snprintf(d.profile,sizeof(d.profile),"%s",CMS_C3_PROFILE);
        (void)snprintf(d.restriction,sizeof(d.restriction),"5/9 grids; CPU double; frictionless static plane; no self-contact/rigid coupling; physical editor only");
        (void)snprintf(d.calibration,sizeof(d.calibration),"%s; P6 baseline preserved; five-second admission requires exact qualified source",cms_c3_qualified_case(&c->cloth3d_world.source));
    } else if(d.backend==CMS_SESSION_CLOTH) {
        d.point_capacity=CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A_MAX_POINTS;
        d.constraint_capacity=5826u;
        d.source_version=c->scalable_cloth_world.source.version;
        d.contact_mode=(uint32_t)c->scalable_cloth_world.contact_quality;
        (void)snprintf(d.profile,sizeof(d.profile),"%s",c->scalable_cloth_world.source.solve_profile.profile_id);
        (void)snprintf(d.restriction,sizeof(d.restriction),"Tier A only; structural/standard; preview/standard contact; no interactive topology edit");
        (void)snprintf(d.calibration,sizeof(d.calibration),"Selected P4 noncontact references qualified; other combinations unqualified");
    } else if(live) {
        if(d.backend!=CMS_SESSION_RIGID) {
            d.point_capacity=CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
            d.connection_capacity=CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY;
            d.constraint_capacity=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY;
        }
        if(c->rigid_published) {
            d.body_capacity=CONNECTED_MECHANICS_RIGID_BODY_CAPACITY;
            d.joint_capacity=CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY;
        }
        d.source_version=c->project_session.document.mixed_scene_present?c->project_session.document.mixed_scene.version:0;
        d.contact_mode=c->project_session.document.mixed_scene_present?c->project_session.document.mixed_scene.contact_mode:0;
        (void)snprintf(d.profile,sizeof(d.profile),"%.9g Hz; %u substeps/tick",1.0 / c->sim_loop.policy.fixed_dt_seconds,c->mechanics_substeps_per_tick);
        (void)snprintf(d.restriction,sizeof(d.restriction),"Fixed capacities; typed paused edits; aggregate contacts only; no 3D");
        (void)snprintf(d.calibration,sizeof(d.calibration),"Fixture contracts qualified; experimental material/contact probes remain bounded");
        if(d.source_version==6u){
            (void)snprintf(d.profile,sizeof(d.profile),"%s",CMS_COUPLED_PROFILE);
            (void)snprintf(d.restriction,sizeof(d.restriction),"Bounded implicit 2D; exact constraints; accumulated Coulomb contacts; no wind/joints/kinematics/self-contact/rebound");
            (void)snprintf(d.calibration,sizeof(d.calibration),"Selected BE1 2D corpus qualified; edited source combinations require separate proof");
        }
    } else {
        (void)snprintf(d.profile,sizeof(d.profile),"Static reference solve");
        (void)snprintf(d.restriction,sizeof(d.restriction),"Read-only comparison; no session transport or entity runtime");
        (void)snprintf(d.calibration,sizeof(d.calibration),"Protected K0 comparison; no dynamic application backend");
    }
    return d;
}
