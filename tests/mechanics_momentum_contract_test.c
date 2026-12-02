#include "connected_mechanics_sim/mechanics/mechanics_momentum.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "test_support/test_harness.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct Run {ConnectedMechanicsCompiledWorld w;ConnectedMechanicsWorldState s;ConnectedMechanicsWorldScratch x;ConnectedMechanicsDynamicRuntime p;ConnectedMechanicsWorldDiagnostics d;} Run;
typedef struct Moment {double x,y,px,py,l;} Moment;
static Moment measure(const Run *r,size_t start) {
    Moment z={0};double mass=0;
    for(size_t i=start;i<start+3;++i){double m=r->w.particles[i].mass_kg;mass+=m;z.x+=m*r->s.particles[i].position_x_m;z.y+=m*r->s.particles[i].position_y_m;z.px+=m*r->s.particles[i].velocity_x_m_per_s;z.py+=m*r->s.particles[i].velocity_y_m_per_s;}
    z.x/=mass;z.y/=mass;
    for(size_t i=start;i<start+3;++i){const ConnectedMechanicsRuntimeNodeState *p=&r->s.particles[i];z.l+=r->w.particles[i].mass_kg*((p->position_x_m-z.x)*p->velocity_y_m_per_s-(p->position_y_m-z.y)*p->velocity_x_m_per_s);}
    return z;
}
static bool seed(ConnectedMechanicsDynamicAssembly *a) {
    memset(a,0,sizeof(*a));snprintf(a->fixture_id,sizeof(a->fixture_id),"momentum_contract");a->node_count=6;a->constraint_count=8;a->constraint_iterations=20;a->momentum_policy=1;
    for(size_t island=0;island<2;++island) {
        size_t n=island*3,k=island*4;
        for(size_t i=0;i<3;++i){snprintf(a->nodes[n+i].id,sizeof(a->nodes[n+i].id),"p%zu",n+i);a->nodes[n+i].mass_kg=(double)(i+1);a->nodes[n+i].authored_x_m=4*(double)island+(i==1?.75:0);a->nodes[n+i].authored_y_m=i==2?1:0;}
        for(size_t i=0;i<4;++i){ConnectedMechanicsDynamicConstraint *c=&a->constraints[k+i];snprintf(c->id,sizeof(c->id),"c%zu",k+i);c->kind=i==3?CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA:CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;c->family=i==3?CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA:CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH;c->node_a_index=(uint32_t)(n+(i==1?1:0));c->node_b_index=(uint32_t)(n+(i==0 || i==3?1:2));c->node_c_index=i==3?(uint32_t)(n+2):0;c->rest_length_m=i==3?0:i==1?sqrt(2):1;c->rest_area_m2=i==3?.5:0;c->compliance_m_per_n=i==3?1e-6:.004;}
    }
    return connected_mechanics_sim_dynamic_assembly_validate(a);
}
static bool reset(Run *r,const ConnectedMechanicsDynamicAssembly *a) {return connected_mechanics_sim_world_runtime_reset(a,&r->w,&r->s,&r->x,&r->p,&r->d);}
static bool step(Run *r) {return connected_mechanics_sim_world_step(&r->w,&r->s,&r->x,1./480,&r->p,&r->d);}
static void independent(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly a;Run r;CMS_TEST_REQUIRE(suite,seed(&a));CMS_TEST_REQUIRE(suite,reset(&r,&a));
    for(size_t island=0;island<2;++island){Moment m=measure(&r,island*3);double spin=island?-2:1;for(size_t i=island*3;i<island*3+3;++i){r.s.particles[i].velocity_x_m_per_s=3-spin*(r.s.particles[i].position_y_m-m.y);r.s.particles[i].velocity_y_m_per_s=-2+spin*(r.s.particles[i].position_x_m-m.x);}}
    Moment initial[2]={measure(&r,0),measure(&r,3)};double max_error=0;
    for(size_t t=0;t<480;++t){CMS_TEST_REQUIRE(suite,step(&r));for(size_t island=0;island<2;++island){Moment m=measure(&r,island*3);max_error=fmax(max_error,fabs(m.l-initial[island].l));CMS_TEST_CHECK(suite,fabs(m.l-initial[island].l)<1e-10);CMS_TEST_CHECK(suite,hypot(m.px-initial[island].px,m.py-initial[island].py)<1e-10);}}
    for(size_t island=0;island<2;++island){Moment m=measure(&r,island*3);CMS_TEST_CHECK(suite,hypot(m.x-initial[island].x-3,m.y-initial[island].y+2)<1e-10);}
    printf("CMS_MOMENTUM independent_opposite_spins max_error=%.12g\n",max_error);
}
static void anchors(CmsTestSuite *suite) {
    for(unsigned pin=0;pin<2;++pin){ConnectedMechanicsDynamicAssembly a;Run r,legacy;CMS_TEST_REQUIRE(suite,seed(&a));
        if(!pin)a.nodes[0].fixed=true;
        else {ConnectedMechanicsDynamicConstraint *c=&a.constraints[a.constraint_count++];memset(c,0,sizeof(*c));snprintf(c->id,sizeof(c->id),"world_pin");c->kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT;c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT;}
        CMS_TEST_REQUIRE(suite,reset(&r,&a));a.momentum_policy=0;CMS_TEST_REQUIRE(suite,reset(&legacy,&a));
        for(size_t t=0;t<60;++t){CMS_TEST_REQUIRE(suite,step(&r));CMS_TEST_REQUIRE(suite,step(&legacy));CMS_TEST_CHECK(suite,memcmp(r.s.particles,legacy.s.particles,3*sizeof(r.s.particles[0]))==0);}
    }
}
static void external_and_rollback(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly a;Run r,integrated;CMS_TEST_REQUIRE(suite,seed(&a));a.nodes[0].external_force_y_n=.7;CMS_TEST_REQUIRE(suite,reset(&r,&a));integrated=r;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_accumulate_forces(&integrated.w,&integrated.s,1./480,&integrated.x,&integrated.d));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_evaluate_connections(&integrated.w,&integrated.s,&integrated.x,&integrated.d));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_integrate(&integrated.w,&integrated.s,&integrated.x,&integrated.d));
    Moment expected=measure(&integrated,0);CMS_TEST_CHECK(suite,fabs(expected.l)>1e-6);CMS_TEST_REQUIRE(suite,step(&r));Moment actual=measure(&r,0);
    CMS_TEST_CHECK(suite,fabs(actual.l-expected.l)<1e-10 && fabs(actual.py-expected.py)<1e-10);
    ConnectedMechanicsMomentumFrame frame;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_momentum_capture(&r.w,&r.s,&frame));ConnectedMechanicsWorldState before=r.s;
    frame.angular[frame.root[0]]=NAN;CMS_TEST_CHECK(suite,!connected_mechanics_sim_momentum_restore(&r.w,&r.s,&frame));CMS_TEST_CHECK(suite,memcmp(&before,&r.s,sizeof(before))==0);
    r.w.momentum_policy=2;CMS_TEST_CHECK(suite,!step(&r));CMS_TEST_CHECK(suite,memcmp(&before,&r.s,sizeof(before))==0);
}
static void contact_and_topology(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly a;Run r;CMS_TEST_REQUIRE(suite,seed(&a));
    a.particle_contact_radius_m=.05;a.contact_iterations=8;a.static_collider_count=1;
    ConnectedMechanicsDynamicStaticCollider *floor=&a.static_colliders[0];snprintf(floor->id,sizeof(floor->id),"floor");floor->kind=CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;floor->center_y_m=-.1;floor->half_width_m=10;floor->half_height_m=.1;floor->restitution=.5;
    CMS_TEST_REQUIRE(suite,reset(&r,&a));for(size_t i=0;i<a.node_count;++i)r.s.particles[i].velocity_y_m_per_s=-1;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_accumulate_forces(&r.w,&r.s,1./480,&r.x,&r.d));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_evaluate_connections(&r.w,&r.s,&r.x,&r.d));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_integrate(&r.w,&r.s,&r.x,&r.d));Moment before=measure(&r,0);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_project_constraints(&r.w,&r.s,&r.x,&r.d));Moment projected=measure(&r,0);CMS_TEST_CHECK(suite,fabs(projected.l-before.l)<1e-10);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_resolve_static_contacts(&r.w,&r.s,&r.x,&r.d));Moment contacted=measure(&r,0);CMS_TEST_CHECK(suite,contacted.py>projected.py);CMS_TEST_CHECK(suite,fabs(contacted.l-projected.l)>1e-6);
    CMS_TEST_REQUIRE(suite,seed(&a));a.connector_count=1;ConnectedMechanicsSpringDamper *spring=&a.connectors[0];snprintf(spring->id,sizeof(spring->id),"joining_spring");spring->node_a_index=2;spring->node_b_index=3;spring->rest_length_m=4;spring->stiffness_n_per_m=1;
    CMS_TEST_REQUIRE(suite,reset(&r,&a));ConnectedMechanicsMomentumFrame f;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_momentum_capture(&r.w,&r.s,&f));CMS_TEST_CHECK(suite,f.root[0]==f.root[5]);
    a.nodes[5].fixed=true;CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_momentum_capture(&r.w,&r.s,&f));CMS_TEST_CHECK(suite,!f.free_component[f.root[0]]);
    ConnectedMechanicsScene2D scene;ConnectedMechanicsDynamicAssembly compiled;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scene2d_from_assembly("momentum_scene",&a,&scene));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scene2d_compile(&scene,&compiled));CMS_TEST_CHECK(suite,compiled.momentum_policy==1);
}
static void persistence(CmsTestSuite *suite) {
    ConnectedMechanicsRootState roots;ConnectedMechanicsProjectSession session;ConnectedMechanicsProjectDocument parsed;char text[65536];size_t length;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_roots_initialize(&roots,"/tmp"));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_session_initialize(&session,&roots));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_new(&session,"momentum").code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_model_seed_four_beams(&session.document.mechanics_model));session.document.scene_count=(uint32_t)session.document.mechanics_model.node_count;session.document.experiment_count=(uint32_t)session.document.mechanics_model.experiment_count;
    CMS_TEST_REQUIRE(suite,seed(&session.document.dynamic_assembly));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite,strstr(text,"dynamic.momentum=1\n")!=NULL);CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_OK);CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&session.document,&parsed));
    const char *bad_records[]={"dynamic.momentum=0\n","dynamic.momentum=2\n","dynamic.momentum=-4294967295\n","dynamic.momentum=1junk\n","dynamic.momentum=1\ndynamic.momentum=1\n"};
    for(size_t i=0;i<sizeof(bad_records)/sizeof(bad_records[0]);++i){char invalid[65536];const char *record=strstr(text,"dynamic.momentum=1\n");CMS_TEST_REQUIRE(suite,record!=NULL);size_t prefix=(size_t)(record-text);memcpy(invalid,text,prefix);int written=snprintf(invalid+prefix,sizeof(invalid)-prefix,"%s%s",bad_records[i],record+strlen("dynamic.momentum=1\n"));CMS_TEST_REQUIRE(suite,written>=0 && (size_t)written<sizeof(invalid)-prefix);ConnectedMechanicsProjectDocument unchanged=parsed;CMS_TEST_CHECK(suite,connected_mechanics_sim_project_parse(invalid,strlen(invalid),&parsed).code==CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID);CMS_TEST_CHECK(suite,memcmp(&parsed,&unchanged,sizeof(parsed))==0);}
    ConnectedMechanicsProjectDocument before=parsed;text[14]='1';text[15]='7';CMS_TEST_CHECK(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID);CMS_TEST_CHECK(suite,memcmp(&before,&parsed,sizeof(before))==0);
    session.document.dynamic_assembly.momentum_policy=0;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);CMS_TEST_CHECK(suite,strstr(text,"dynamic.momentum=")==NULL);text[14]='1';text[15]='7';CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_OK);CMS_TEST_CHECK(suite,parsed.dynamic_assembly.momentum_policy==0);
    ConnectedMechanicsAppContext c;connected_mechanics_sim_app_context_init(&c);c.dynamic_edit_mode=true;c.sim_loop.paused=true;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_soft_patch(&c.dynamic_draft_assembly));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY,1));CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.momentum_policy==1);CMS_TEST_CHECK(suite,!connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY,.5));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY,0));
}
int main(void){CmsTestSuite suite;cms_test_suite_init(&suite,"momentum");independent(&suite);anchors(&suite);external_and_rollback(&suite);contact_and_topology(&suite);persistence(&suite);return cms_test_suite_finish(&suite);}
