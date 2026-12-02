#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "test_support/test_harness.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct Run {ConnectedMechanicsCompiledWorld w;ConnectedMechanicsWorldState s;ConnectedMechanicsWorldScratch x;ConnectedMechanicsDynamicRuntime p;ConnectedMechanicsWorldDiagnostics d;} Run;
static bool reset(Run *r,const ConnectedMechanicsDynamicAssembly *a) {return connected_mechanics_sim_world_runtime_reset(a,&r->w,&r->s,&r->x,&r->p,&r->d);}
static bool advance(Run *r,size_t n,double dt) {for(size_t i=0;i<n;++i)if(!connected_mechanics_sim_world_step(&r->w,&r->s,&r->x,dt,&r->p,&r->d))return false;return true;}
static double angle(const Run *r) {double ux=r->s.particles[1].position_x_m-r->s.particles[0].position_x_m,uy=r->s.particles[1].position_y_m-r->s.particles[0].position_y_m;
 double vx=r->s.particles[2].position_x_m-r->s.particles[1].position_x_m,vy=r->s.particles[2].position_y_m-r->s.particles[1].position_y_m;return atan2(ux*vy-uy*vx,ux*vx+uy*vy);}
static double area(const Run *r,double *min_ratio) {double total=0;*min_ratio=1e9;for(size_t i=0;i<r->w.constraint_count;++i) {const ConnectedMechanicsWorldConstraint *c=&r->w.constraints[i];if(c->kind!=CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA)continue;
 const ConnectedMechanicsRuntimeNodeState *a=&r->s.particles[c->particle_a_index],*b=&r->s.particles[c->particle_b_index],*d=&r->s.particles[c->particle_c_index];
 double ar=.5*((b->position_x_m-a->position_x_m)*(d->position_y_m-a->position_y_m)-(b->position_y_m-a->position_y_m)*(d->position_x_m-a->position_x_m));total+=ar;*min_ratio=fmin(*min_ratio,ar/c->rest_area_m2);}return total;}
static void rope(CmsTestSuite *suite) {
 ConnectedMechanicsDynamicAssembly a;Run r;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_tension_rope(&a));
 a.node_count=2;a.constraint_count=1;a.gravity_y_m_per_s2=0;a.linear_damping_n_s_per_m=0;
 a.nodes[0].authored_x_m=0;a.nodes[0].authored_y_m=0;a.nodes[1].authored_x_m=.5;a.nodes[1].authored_y_m=0;
 a.constraints[0].rest_length_m=1;a.constraints[0].compliance_m_per_n=0;
 CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,advance(&r,480,1./480));
 CMS_TEST_CHECK(suite,r.s.particles[1].position_x_m==.5 && r.s.constraints[0].lambda==0);
 r.s.particles[1].position_x_m=0;CMS_TEST_REQUIRE(suite,advance(&r,1,1./480));CMS_TEST_CHECK(suite,r.s.particles[1].position_x_m==0);
 CMS_TEST_REQUIRE(suite,reset(&r,&a));r.s.particles[1].position_x_m=1.2;
 CMS_TEST_REQUIRE(suite,advance(&r,1,1./480));CMS_TEST_CHECK(suite,fabs(r.s.particles[1].position_x_m-1)<1e-12 && r.s.constraints[0].lambda<0);
 /* Slack free fall agrees with symplectic Euler before tension engages. */
 a.gravity_y_m_per_s2=-9.81;a.constraints[0].rest_length_m=2;CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,advance(&r,48,1./480));
 CMS_TEST_CHECK(suite,fabs(r.s.particles[1].position_y_m-(-9.81*48*49/(2.*480*480)))<1e-12);
 CMS_TEST_CHECK(suite,r.s.particles[0].position_y_m==0);
 printf("CMS_FAMILY_ROPE slack_freefall_y=%.12g compression_force=0 status=ok\n",r.s.particles[1].position_y_m);
}
static void bend(CmsTestSuite *suite) {
 ConnectedMechanicsDynamicAssembly a;Run r;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_bending_strand(&a));
 a.node_count=3;a.constraint_count=3;a.gravity_y_m_per_s2=0;a.linear_damping_n_s_per_m=.15;
 /* constructor order: two edge distances followed by one angle */
 a.constraints[2].angular_compliance_rad_per_nm=.01;a.constraints[2].rest_angle_rad=.35;
 CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,advance(&r,2400,1./480));
 CMS_TEST_CHECK(suite,fabs(angle(&r)-.35)<.002);
 double positive=angle(&r);a.constraints[2].rest_angle_rad=-.35;CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,advance(&r,2400,1./480));
 CMS_TEST_CHECK(suite,fabs(angle(&r)+.35)<.002);CMS_TEST_CHECK(suite,fabs(angle(&r)+positive)<1e-10);
 Run unchanged=r;a.constraints[2].rest_angle_rad=NAN;CMS_TEST_CHECK(suite,!connected_mechanics_sim_world_compile(&a,&r.w,&r.d));CMS_TEST_CHECK(suite,memcmp(&r.w,&unchanged.w,sizeof(r.w))==0);
 printf("CMS_FAMILY_BEND rest_positive=%.9g rest_negative=%.9g status=ok\n",positive,angle(&r));
}
static void patch(CmsTestSuite *suite) {
 ConnectedMechanicsDynamicAssembly a;Run r;double min_ratio,rest,settled;CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_soft_patch(&a));
 CMS_TEST_REQUIRE(suite,reset(&r,&a));rest=area(&r,&min_ratio);CMS_TEST_CHECK(suite,fabs(min_ratio-1)<1e-12);
 CMS_TEST_REQUIRE(suite,advance(&r,1440,1./480));settled=area(&r,&min_ratio);
 printf("CMS_FAMILY_PATCH area_ratio=%.9g min_triangle_ratio=%.9g center_y=%.9g contacts=%zu\n",settled/rest,min_ratio,r.s.particles[0].position_y_m,r.s.measurements.peak_contact_count);
 CMS_TEST_CHECK(suite,min_ratio>.75 && fabs(settled/rest-1)<.08 && r.s.measurements.peak_contact_count>0);
 CMS_TEST_CHECK(suite,r.s.particles[0].position_y_m<1.0 && r.s.particles[0].position_y_m>0);
 a.gravity_y_m_per_s2=0;a.static_collider_count=0;CMS_TEST_REQUIRE(suite,reset(&r,&a));
 for(size_t i=0;i<a.node_count;++i)r.s.particles[i].position_x_m*=.75;
 CMS_TEST_REQUIRE(suite,advance(&r,1440,1./480));CMS_TEST_CHECK(suite,fabs(area(&r,&min_ratio)/rest-1)<.005 && min_ratio>.99);
}
static void replay(CmsTestSuite *suite) {
 const char *ids[]={"tension_rope_v1","bending_strand_v1","soft_patch_drop_v1"};
 for(size_t i=0;i<3;++i) {ConnectedMechanicsDynamicAssembly a;Run l,r;
 CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mechanics_preset_seed(connected_mechanics_sim_mechanics_preset_find(ids[i]),&a));
 CMS_TEST_REQUIRE(suite,reset(&l,&a));CMS_TEST_REQUIRE(suite,reset(&r,&a));CMS_TEST_REQUIRE(suite,advance(&l,960,1./480));CMS_TEST_REQUIRE(suite,advance(&r,960,1./480));
 CMS_TEST_CHECK(suite,memcmp(&l.s,&r.s,sizeof(l.s))==0);
 CMS_TEST_CHECK(suite,l.s.particles[a.node_count-1].position_y_m<a.nodes[a.node_count-1].authored_y_m);
 printf("CMS_FAMILY_REPLAY family=%s time=%.9g tip_y=%.9g residual=%.9g exact=1\n",ids[i],l.s.measurements.simulation_time_s,l.s.particles[a.node_count-1].position_y_m,l.s.constraint_diagnostics.maximum_residual_m);
 }
}

static void coupling(CmsTestSuite *suite) {
    ConnectedMechanicsDynamicAssembly a;ConnectedMechanicsRigidWorld body;ConnectedMechanicsMixedScene2D scene;
    ConnectedMechanicsRigidWorldState rs,rr;ConnectedMechanicsRigidWorldDiagnostics rd;Run l,r;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_coupled_rope(&a));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_coupled_body(&body));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mixed_scene2d_from_domains("coupled_test","Coupled test",&a,&body,&scene));
    connected_mechanics_sim_coupling_seed_attachment(&scene);
    CMS_TEST_REQUIRE(suite,reset(&l,&a));CMS_TEST_REQUIRE(suite,reset(&r,&a));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_rigid_world_reset(&body,&rs,&rd));rr=rs;
    bool ok=true;for(size_t i=0;i<960 && ok;++i)ok=connected_mechanics_sim_coupled_step(&scene,&l.w,&l.s,&l.x,&l.p,&rs,1./480) &&
        connected_mechanics_sim_coupled_step(&scene,&r.w,&r.s,&r.x,&r.p,&rr,1./480);
    CMS_TEST_REQUIRE(suite,ok);CMS_TEST_CHECK(suite,memcmp(&l.s,&r.s,sizeof(l.s))==0 && memcmp(&rs,&rr,sizeof(rs))==0);
    double rx=cos(rs.bodies[0].angle_rad)*.12-sin(rs.bodies[0].angle_rad)*.08;
    double ry=sin(rs.bodies[0].angle_rad)*.12+cos(rs.bodies[0].angle_rad)*.08;
    double error=hypot(l.s.particles[7].position_x_m-rs.bodies[0].position_m.x-rx,l.s.particles[7].position_y_m-rs.bodies[0].position_m.y-ry);
    printf("CMS_COUPLING time=%.9g attachment_error=%.9g body_y=%.9g angle=%.9g rope_tip_y=%.9g replay=exact\n",l.s.measurements.simulation_time_s,error,rs.bodies[0].position_m.y,rs.bodies[0].angle_rad,l.s.particles[7].position_y_m);
    CMS_TEST_CHECK(suite,fabs(l.s.measurements.simulation_time_s-2)<1e-10 && error<.001);
    CMS_TEST_CHECK(suite,l.s.particles[0].position_y_m==a.nodes[0].authored_y_m && rs.bodies[0].position_m.y>0 && fabs(rs.bodies[0].angle_rad)>.1);
    /* Isolated center attachment: exact equal and opposite linear corrections. */
    CMS_TEST_REQUIRE(suite,reset(&l,&a));CMS_TEST_REQUIRE(suite,connected_mechanics_sim_rigid_world_reset(&body,&rs,&rd));
    scene.couplings[0].local_x_m=0;scene.couplings[0].local_y_m=0;scene.couplings[0].compliance_m_per_n=0;
    rs.bodies[0].position_m.x=.3;rs.bodies[0].position_m.y=l.s.particles[7].position_y_m;
    double before=.08*l.s.particles[7].position_x_m+.5*rs.bodies[0].position_m.x;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_coupling_project(&scene,&l.w,&l.s,&rs,1./480));
    CMS_TEST_CHECK(suite,l.s.particles[7].position_x_m>0 && rs.bodies[0].position_m.x<.3);
    CMS_TEST_CHECK(suite,fabs(.08*l.s.particles[7].position_x_m+.5*rs.bodies[0].position_m.x-before)<1e-12);
    CMS_TEST_CHECK(suite,fabs(.08*l.s.particles[7].velocity_x_m_per_s+.5*rs.bodies[0].velocity_mps.x)<1e-12);
    Run prior=l;ConnectedMechanicsRigidWorldState prior_r=rs;scene.couplings[0].body_index=999;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_mixed_scene2d_validate(&scene));
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_coupled_step(&scene,&l.w,&l.s,&l.x,&l.p,&rs,1./480));
    CMS_TEST_CHECK(suite,memcmp(&prior.s,&l.s,sizeof(l.s))==0 && memcmp(&prior_r,&rs,sizeof(rs))==0);
}

static void persistence(CmsTestSuite *suite) {
    const char *ids[]={"tension_rope_v1","bending_strand_v1","soft_patch_drop_v1","rope_rigid_load_v1","mixed_circle_patch_v1","mixed_patch_box_v1","mixed_rope_floor_v1","mixed_edge_rope_v1","mixed_edge_patch_v1"};
    for(size_t i=0;i<9;++i) {
        ConnectedMechanicsRootState roots;ConnectedMechanicsProjectSession session;ConnectedMechanicsProjectDocument reopened;
        char text[65536];size_t length;const ConnectedMechanicsMechanicsPreset *preset=connected_mechanics_sim_mechanics_preset_find(ids[i]);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_roots_initialize(&roots,"/tmp"));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_root_set(&roots,CONNECTED_MECHANICS_ROOT_PROJECT,"/tmp"));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_session_initialize(&session,&roots));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_new(&session,"family_contract").code==CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_model_seed_four_beams(&session.document.mechanics_model));
        session.document.scene_count=(uint32_t)session.document.mechanics_model.node_count;
        session.document.experiment_count=(uint32_t)session.document.mechanics_model.experiment_count;
        CMS_TEST_REQUIRE(suite,preset->seed(&session.document.dynamic_assembly));
        if(preset->rigid_seed) {CMS_TEST_REQUIRE(suite,preset->rigid_seed(&session.document.rigid_world));session.document.rigid_present=true;}
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mixed_scene2d_from_preset(ids[i],preset->label,&session.document.dynamic_assembly,
            session.document.rigid_present?&session.document.rigid_world:NULL,&session.document.mixed_scene));
        session.document.mixed_scene_present=true;
        if(preset->rigid_seed)CMS_TEST_REQUIRE(suite,connected_mechanics_sim_coupling_configure_preset(&session.document.mixed_scene));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&reopened).code==CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&session.document,&reopened));
        if(i!=2) {ConnectedMechanicsProjectDocument before=reopened;char *v=strstr(text,"CMS_PROJECT 1.24");CMS_TEST_REQUIRE(suite,v!=NULL);v[14]='1';v[15]=i>=4?'6':'4';
            CMS_TEST_CHECK(suite,connected_mechanics_sim_project_parse(text,length,&reopened).code!=CONNECTED_MECHANICS_PROJECT_OK);
            CMS_TEST_CHECK(suite,memcmp(&before,&reopened,sizeof(before))==0);}
    }
}
static void edited_compliance_response(CmsTestSuite *suite) {
    for(int family=0;family<3;++family) {
        double error[2];
        for(int variant=0;variant<2;++variant) {
            ConnectedMechanicsAppContext c;Run r;
            connected_mechanics_sim_app_context_init(&c);
            c.dynamic_edit_mode=true;c.sim_loop.paused=true;
            ConnectedMechanicsDynamicAssembly *a=&c.dynamic_draft_assembly;
            if(family==0) {
                CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_tension_rope(a));
                a->node_count=2;a->constraint_count=1;
                a->nodes[0].authored_x_m=0;a->nodes[0].authored_y_m=0;
                a->nodes[1].authored_x_m=1.2;a->nodes[1].authored_y_m=0;
                a->constraints[0].rest_length_m=1;a->constraints[0].compliance_m_per_n=.001;
            } else if(family==1) {
                CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_bending_strand(a));
                a->node_count=3;a->constraint_count=3;a->constraints[2].rest_angle_rad=.35;
            } else CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_soft_patch(a));
            a->gravity_y_m_per_s2=0;a->linear_damping_n_s_per_m=0;a->static_collider_count=0;
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,
                (ConnectedMechanicsDeformableProperty)(CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE+family),variant?10.0:0.1));
            CMS_TEST_REQUIRE(suite,reset(&r,a));
            double min_ratio=0,rest=family==2?area(&r,&min_ratio):0;
            if(family==2)for(size_t i=0;i<a->node_count;++i)r.s.particles[i].position_x_m*=.75;
            CMS_TEST_REQUIRE(suite,advance(&r,1,1./480));
            error[variant]=family==0?fabs(r.s.particles[1].position_x_m-1):family==1?fabs(angle(&r)-.35):fabs(area(&r,&min_ratio)/rest-1);
        }
        printf("CMS_EDIT_COMPLIANCE family=%d stiff_error=%.12g soft_error=%.12g\n",family,error[0],error[1]);
        CMS_TEST_CHECK(suite,isfinite(error[0]) && isfinite(error[1]) && error[0]<error[1]);
    }
}
int main(void) {CmsTestSuite s;cms_test_suite_init(&s,"deformable_families");edited_compliance_response(&s);rope(&s);bend(&s);patch(&s);replay(&s);coupling(&s);persistence(&s);return cms_test_suite_finish(&s);}
