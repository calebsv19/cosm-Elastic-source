#include "test_support/test_harness.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include <math.h>
#include <unistd.h>
#include <sys/stat.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#define identity connected_mechanics_sim_session_identity
#define equal connected_mechanics_sim_session_identity_equal
#define execute connected_mechanics_sim_session_execute
#define query connected_mechanics_sim_session_query
#define readback connected_mechanics_sim_session_read
#define selected connected_mechanics_sim_session_selected
#define preset connected_mechanics_sim_session_select_preset
static ConnectedMechanicsSessionReceipt operation(ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionOperation op,uint64_t ticks) {
    ConnectedMechanicsSessionRequest q={op,identity(c),ticks,NULL};return execute(c,&q);
}
static void initialize(CmsTestSuite *s,ConnectedMechanicsAppContext *c) {
    connected_mechanics_sim_app_context_init(c);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(c)));
}
static void release(ConnectedMechanicsAppContext *c) {
    connected_mechanics_sim_scalable_cloth_session_shutdown(c);
    core_trace_session_reset(&c->sim_trace); c->trace_initialized=false;c->sim_initialized=false;
}
static size_t find_preset(const char *name) {
    for(size_t i=0;i<connected_mechanics_sim_mechanics_preset_count();i++)
        if(strcmp(connected_mechanics_sim_mechanics_preset_at(i)->id,name)==0)return i;
    return SIZE_MAX;
}
static void test_identity_and_guards(CmsTestSuite *s) {
    ConnectedMechanicsAppContext c,other,before;
    initialize(s,&c);initialize(s,&other);
    ConnectedMechanicsSessionIdentity first=identity(&c);
    CMS_TEST_CHECK(s,first.session_id!=identity(&other).session_id && first.run_id==1 && first.source_revision==1 && first.accepted_revision==1);
    ConnectedMechanicsSessionReadback read;
    before=c;
    for(size_t i=0;i<4;i++)CMS_TEST_CHECK(s,readback(&c,&read));
    CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_PLAY,0).code==CMS_SESSION_OK);
    CMS_TEST_CHECK(s,equal(first,identity(&c)));
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_PAUSE,0).code==CMS_SESSION_OK);
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_STEP,0).code==CMS_SESSION_OK);
    ConnectedMechanicsSessionIdentity after=identity(&c);
    CMS_TEST_CHECK(s,after.accepted_revision==first.accepted_revision+1 && after.run_id==first.run_id && after.source_revision==first.source_revision);
    ConnectedMechanicsSessionRequest stale={CMS_SESSION_RESET,first,0,NULL};before=c;
    CMS_TEST_CHECK(s,execute(&c,&stale).code==CMS_SESSION_STALE);
    CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    for(size_t i=0;i<4;i++) {
        ConnectedMechanicsSessionRequest q={CMS_SESSION_PLAY,identity(&c),0,NULL};
        if(i==0)q.expected.session_id++;if(i==1)q.expected.run_id++;
        if(i==2)q.expected.source_revision++;if(i==3)q.expected.accepted_revision++;
        CMS_TEST_CHECK(s,execute(&c,&q).code==CMS_SESSION_STALE);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    }
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_HORIZON,0).code==CMS_SESSION_INVALID);
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_HORIZON,1000001).code==CMS_SESSION_INVALID);
    CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    c.sim_loop.policy.fixed_dt_seconds=1.0/240.0;
    ConnectedMechanicsSessionCapability rate=connected_mechanics_sim_session_capability(&c);
    CMS_TEST_CHECK(s,strstr(rate.profile,"240 Hz")!=NULL);
    c.sim_loop.policy.max_ticks_per_frame=3;
    CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_RESET,0).code==CMS_SESSION_OK);
    CMS_TEST_CHECK(s,c.sim_loop.policy.max_ticks_per_frame==3 && c.mechanics_substeps_per_tick==4 && c.sim_loop.policy.fixed_dt_seconds==1.0/240.0);
    ConnectedMechanicsSessionIdentity reset=identity(&c);
    CMS_TEST_CHECK(s,reset.run_id==after.run_id+1 && reset.accepted_revision==after.accepted_revision+1 && reset.source_revision==after.source_revision);
    CMS_TEST_CHECK(s,c.sim_loop.tick_index==0 && c.sim_loop.simulation_time_seconds==0 && c.sim_loop.paused);
    CMS_TEST_REQUIRE(s,preset(&c,false,find_preset("vertical_spring_weight_v1")));
    CMS_TEST_CHECK(s,c.sim_loop.policy.max_ticks_per_frame==3);
    ConnectedMechanicsSessionIdentity replaced=identity(&c);
    CMS_TEST_CHECK(s,replaced.run_id==reset.run_id+1 && replaced.accepted_revision==reset.accepted_revision+1 && replaced.source_revision==reset.source_revision+1);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_command_initialize(&c));
    CMS_TEST_CHECK(s,equal(replaced,identity(&c)));
    /* Reset invalid source used to clear accepted time before validation. */
    CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_HORIZON,3).code==CMS_SESSION_OK);
    c.dynamic_assembly.nodes[1].mass_kg=-1;
    c.project_session.document.mixed_scene_present=false;before=c;
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_RESET,0).code==CMS_SESSION_FAILED);
    CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    release(&c);release(&other);
}
static void test_parity(CmsTestSuite *s) {
    const char *const ids[]={"vertical_spring_weight_v1","rigid_pulley_counterweight_v1","rope_rigid_load_v1"};
    for(size_t backend=0;backend<4;backend++) {
        ConnectedMechanicsAppContext ui,direct;
        initialize(s,&ui);initialize(s,&direct);
        size_t index=backend==3?0:find_preset(ids[backend]);
        CMS_TEST_REQUIRE(s,preset(&ui,backend==3,index));CMS_TEST_REQUIRE(s,preset(&direct,backend==3,index));
        ConnectedMechanicsSessionReadback status;CMS_TEST_REQUIRE(s,readback(&direct,&status));
        ConnectedMechanicsSessionBackend expected=backend==0?CMS_SESSION_SMALL:backend==1?CMS_SESSION_RIGID:backend==2?CMS_SESSION_MIXED:CMS_SESSION_CLOTH;
        CMS_TEST_CHECK(s,status.capability.backend==expected && status.capability.exact_horizon);
        for(size_t i=0;i<12;i++) {
            CMS_TEST_REQUIRE(s,connected_mechanics_sim_command_enqueue_current_revision(&ui,CONNECTED_MECHANICS_COMMAND_STEP));
            CMS_TEST_REQUIRE(s,connected_mechanics_sim_command_drain(&ui));
        }
        ConnectedMechanicsSessionReceipt r=operation(&direct,CMS_SESSION_HORIZON,12);
        CMS_TEST_REQUIRE(s,r.code==CMS_SESSION_OK);
        CMS_TEST_CHECK(s,r.horizon.exact && r.horizon.executed_ticks==12 && r.horizon.requested_ticks==12);
        CMS_TEST_CHECK(s,direct.sim_loop.tick_index==12 && fabs(direct.sim_loop.simulation_time_seconds-0.1)<1e-14);
        CMS_TEST_CHECK(s,memcmp(&ui.dynamic_world_state,&direct.dynamic_world_state,sizeof(ui.dynamic_world_state))==0);
        CMS_TEST_CHECK(s,memcmp(&ui.rigid_world_state,&direct.rigid_world_state,sizeof(ui.rigid_world_state))==0);
        CMS_TEST_CHECK(s,identity(&ui).accepted_revision==identity(&direct).accepted_revision);
        if(backend==3) CMS_TEST_CHECK(s,connected_mechanics_sim_scalable_cloth_world_state_digest(&ui.scalable_cloth_world)==connected_mechanics_sim_scalable_cloth_world_state_digest(&direct.scalable_cloth_world));
        ConnectedMechanicsSessionQueryReceipt count=query(&direct,CMS_SESSION_ENTITIES,0,NULL,0);
        CMS_TEST_CHECK(s,count.available && count.total>0 && count.returned==0 && count.truncated);
        ConnectedMechanicsSessionEntity one;CMS_TEST_CHECK(s,query(&direct,CMS_SESSION_ENTITIES,0,&one,1).returned==1);
        CMS_TEST_CHECK(s,one.x.available && strcmp(one.x.units,"m")==0 && one.mass.available);
        ConnectedMechanicsSessionEntity copied=one;
        CMS_TEST_CHECK(s,selected(&direct,one.id,&one).code==CMS_SESSION_OK);
        CMS_TEST_CHECK(s,memcmp(&copied,&one,sizeof(one))==0);
        CMS_TEST_CHECK(s,query(&direct,CMS_SESSION_ENTITIES,SIZE_MAX,&one,1).returned==0);
        CMS_TEST_CHECK(s,query(&direct,CMS_SESSION_ENTITIES,0,NULL,1).code==CMS_SESSION_INVALID);
        CMS_TEST_CHECK(s,query(&direct,CMS_SESSION_CONTACTS,0,NULL,0).code==CMS_SESSION_UNSUPPORTED);
        CMS_TEST_REQUIRE(s,readback(&direct,&status));
        if(backend>0) CMS_TEST_CHECK(s,!status.energy.available && status.energy.reason[0]);
        CMS_TEST_REQUIRE(s,preset(&direct,backend==3,index));
        CMS_TEST_CHECK(s,selected(&direct,copied.id,&one).code==CMS_SESSION_STALE);
        release(&ui);release(&direct);
    }
    ConnectedMechanicsAppContext c;initialize(s,&c);c.dynamic_published=false;c.mechanics_published=true;
    ConnectedMechanicsAppContext before=c;
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_PLAY,0).code==CMS_SESSION_UNSUPPORTED);
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_RESET,0).code==CMS_SESSION_UNSUPPORTED);
    CMS_TEST_CHECK(s,memcmp(&c,&before,sizeof(c))==0);release(&c);
}
static void test_dense_copied_queries(CmsTestSuite *s) {
    for(size_t profile=0;profile<4;profile++) {
        ConnectedMechanicsAppContext c,before;initialize(s,&c);
        CMS_TEST_REQUIRE(s,preset(&c,true,profile));
        CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_HORIZON,2).code==CMS_SESSION_OK);
        CMS_TEST_CHECK(s,c.scalable_cloth_world.point_count==1024 && c.scalable_cloth_world.constraint_count==5826);
        size_t bytes=c.scalable_cloth_world.point_count*sizeof(*c.scalable_cloth_world.points);
        unsigned char *points=malloc(bytes);CMS_TEST_REQUIRE(s,points!=NULL);
        memcpy(points,c.scalable_cloth_world.points,bytes);before=c;
        uint64_t digest=connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world);
        ConnectedMechanicsSessionEntity page[7],last,chosen;
        for(size_t offset=0;offset<5826;offset+=7) {
            ConnectedMechanicsSessionQueryReceipt r=query(&c,CMS_SESSION_LINKS,offset,page,7);
            size_t expected=5826-offset<7?5826-offset:7;
            CMS_TEST_CHECK(s,r.code==CMS_SESSION_OK && r.total==5826 && r.returned==expected && r.truncated==(offset+expected<5826));
            for(size_t i=0;i<r.returned;i++) {
                CMS_TEST_CHECK(s,page[i].id.index==offset+i && page[i].id.kind==CMS_ENTITY_CONSTRAINT);
                CMS_TEST_CHECK(s,page[i].endpoint_count==2 && page[i].endpoints[0].index<1024 && page[i].endpoints[1].index<1024);
                CMS_TEST_CHECK(s,page[i].rest.available && page[i].residual.available && strcmp(page[i].rest.units,"m")==0);
            }
        }
        CMS_TEST_REQUIRE(s,query(&c,CMS_SESSION_ENTITIES,1023,&last,1).returned==1);
        CMS_TEST_CHECK(s,last.id.index==1023 && strcmp(last.name,"point/31/31")==0);
        CMS_TEST_REQUIRE(s,selected(&c,last.id,&chosen).returned==1);
        CMS_TEST_CHECK(s,memcmp(&chosen,&last,sizeof(last))==0);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0 && memcmp(points,c.scalable_cloth_world.points,bytes)==0);
        CMS_TEST_CHECK(s,digest==connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world));
        ConnectedMechanicsProjectDocument invalid=c.project_session.document;
        invalid.scalable_cloth_source.point_mass_kg=-1;
        ConnectedMechanicsSessionRequest q={CMS_SESSION_APPLY_SOURCE,identity(&c),0,&invalid};
        CMS_TEST_CHECK(s,execute(&c,&q).code==CMS_SESSION_INVALID);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
        invalid=c.project_session.document;invalid.scalable_cloth_source.tier=CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B;
        invalid.scalable_cloth_source.rows=33; /* 1056 points: valid research-tier source */
        q.source=&invalid;
        CMS_TEST_CHECK(s,execute(&c,&q).code==CMS_SESSION_UNSUPPORTED);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
        CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_APPLY_DRAFT,0).code==CMS_SESSION_INVALID);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
        q.operation=(ConnectedMechanicsSessionOperation)-1;
        CMS_TEST_CHECK(s,execute(&c,&q).code==CMS_SESSION_INVALID);
        CMS_TEST_CHECK(s,query(&c,(ConnectedMechanicsSessionCollection)-1,0,NULL,0).code==CMS_SESSION_INVALID);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
        q.source=&c.project_session.document;q.operation=CMS_SESSION_VALIDATE_SOURCE;
        CMS_TEST_CHECK(s,execute(&c,&q).code==CMS_SESSION_OK);
        CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
        free(points);release(&c);
    }
}
static void test_fault_and_post_commit(CmsTestSuite *s) {
    ConnectedMechanicsAppContext c;initialize(s,&c);CMS_TEST_REQUIRE(s,preset(&c,true,0));
    ConnectedMechanicsSessionIdentity initial=identity(&c);
    /* Invalid clock rejects before any accepted solver work. */
    CMS_TEST_CHECK(s,!connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c,NAN)));
    CMS_TEST_CHECK(s,equal(initial,identity(&c)));
    ConnectedMechanicsSessionReadback status;CMS_TEST_REQUIRE(s,readback(&c,&status));
    CMS_TEST_CHECK(s,status.run_state==CONNECTED_MECHANICS_RUN_FAULTED && status.fault[0] && status.recovery[0]);
    char cause[CMS_SESSION_TEXT_CAPACITY];memcpy(cause,status.fault,sizeof(cause));
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_PLAY,0).code==CMS_SESSION_BLOCKED);
    CMS_TEST_CHECK(s,readback(&c,&status) && strcmp(cause,status.fault)==0);
    CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_RESET,0).code==CMS_SESSION_OK);
    /* Trace failure follows a committed physical tick. */
    c.sim_trace.finalized=true;
    initial=identity(&c);
    CMS_TEST_CHECK(s,operation(&c,CMS_SESSION_STEP,0).code==CMS_SESSION_FAILED);
    CMS_TEST_CHECK(s,identity(&c).accepted_revision==initial.accepted_revision+1 && c.sim_loop.tick_index==1);
    CMS_TEST_CHECK(s,readback(&c,&status) && status.advance.failed_stage==CONNECTED_MECHANICS_ADVANCE_TRACE && status.accepted_tick==1);
    CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_RESET,0).code==CMS_SESSION_OK);
    CMS_TEST_CHECK(s,readback(&c,&status) && !status.fault[0]);release(&c);
}
static void test_project_identity_and_extension(CmsTestSuite *s) {
    ConnectedMechanicsAppContext c,before;
    char directory[512];(void)snprintf(directory,sizeof(directory),"%s/cms-p2-project-XXXXXX",cms_test_temporary_root());
    CMS_TEST_REQUIRE(s,mkdtemp(directory)!=NULL);
    connected_mechanics_sim_app_context_init(&c);
    char resources[CONNECTED_MECHANICS_PATH_CAPACITY];
    (void)snprintf(resources,sizeof(resources),"%s/resources",directory);
    CMS_TEST_REQUIRE(s,mkdir(resources,0700)==0);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_roots_initialize(&c.roots,resources));
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_root_set(&c.roots,CONNECTED_MECHANICS_ROOT_PROJECT,directory));
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_project_session_initialize(&c.project_session,&c.roots));
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_project_new(&c.project_session,"p2_persistence").code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(&c)));
    CMS_TEST_REQUIRE(s,preset(&c,true,0));
    char duplicate[CONNECTED_MECHANICS_PATH_CAPACITY],normalized[CONNECTED_MECHANICS_PATH_CAPACITY];
    (void)snprintf(duplicate,sizeof(duplicate),"%s/review.cms.cms",directory);
    (void)snprintf(normalized,sizeof(normalized),"%s/review.cms",directory);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_project_save_selected(&c,duplicate));
    CMS_TEST_CHECK(s,access(normalized,F_OK)==0 && access(duplicate,F_OK)!=0);
    CMS_TEST_CHECK(s,strcmp(c.project_session.current_path,normalized)==0 &&
        strcmp(c.command_system.message,"Saved review.cms")==0);
    ConnectedMechanicsSessionIdentity initial=identity(&c);
    CMS_TEST_REQUIRE(s,operation(&c,CMS_SESSION_HORIZON,4).code==CMS_SESSION_OK);
    initial=identity(&c);
    CMS_TEST_REQUIRE(s,connected_mechanics_sim_project_open_interactive(&c,normalized,true).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(s,identity(&c).session_id==initial.session_id && identity(&c).run_id==initial.run_id+1 &&
        identity(&c).source_revision==initial.source_revision+1 && identity(&c).accepted_revision==initial.accepted_revision+1);
    CMS_TEST_CHECK(s,c.sim_loop.tick_index==0 && c.command_system.saved_revision==c.command_system.applied_revision && !c.project_session.dirty);
    before=c;
    CMS_TEST_CHECK(s,connected_mechanics_sim_project_open_interactive(&c,"/private/tmp/cms-p2-no-such-file.cms",true).code!=CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(s,memcmp(&before,&c,sizeof(c))==0);
    release(&c);CMS_TEST_CHECK(s,unlink(normalized)==0 && rmdir(resources)==0 && rmdir(directory)==0);
}
int main(void) {
    CmsTestSuite suite;cms_test_suite_init(&suite,"CMS P2 session contracts");
    test_identity_and_guards(&suite);test_parity(&suite);test_dense_copied_queries(&suite);test_fault_and_post_commit(&suite);test_project_identity_and_extension(&suite);
    return cms_test_suite_finish(&suite);
}
