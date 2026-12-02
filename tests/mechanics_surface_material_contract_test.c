#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_surface_material.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "test_support/test_harness.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct Case {const char *name;size_t grid;bool area_normalized;} Case;
static void grid_link(ConnectedMechanicsDynamicAssembly *a,size_t i,size_t j) {
    size_t k=a->constraint_count++;
    ConnectedMechanicsDynamicConstraint *c=&a->constraints[k];
    snprintf(c->id,sizeof(c->id),"edge_%02zu",k);
    c->kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE;
    c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH;
    c->node_a_index=(uint32_t)i;c->node_b_index=(uint32_t)j;
    c->rest_length_m=hypot(a->nodes[j].authored_x_m-a->nodes[i].authored_x_m,
                          a->nodes[j].authored_y_m-a->nodes[i].authored_y_m);
    c->compliance_m_per_n=.004;
}
static void grid_area(ConnectedMechanicsDynamicAssembly *a,size_t i,size_t j,size_t l,double area,bool normalized) {
    size_t k=a->constraint_count++;
    ConnectedMechanicsDynamicConstraint *c=&a->constraints[k];
    snprintf(c->id,sizeof(c->id),"area_%02zu",k);
    c->kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA;
    c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA;
    c->node_a_index=(uint32_t)i;c->node_b_index=(uint32_t)j;c->node_c_index=(uint32_t)l;
    c->rest_area_m2=area;c->compliance_m_per_n=1e-6*(normalized?area/.045:1);
}
static bool seed_grid(const Case *spec,ConnectedMechanicsDynamicAssembly *a) {
    size_t n=spec->grid;
    if(n<2 || n>3)return false;
    memset(a,0,sizeof(*a));snprintf(a->fixture_id,sizeof(a->fixture_id),"%s",spec->name);a->node_count=n*n;a->constraint_iterations=20;
    double h=.6/(double)(n-1);
    for(size_t y=0;y<n;++y)for(size_t x=0;x<n;++x) {
        size_t i=y*n+x;snprintf(a->nodes[i].id,sizeof(a->nodes[i].id),"point_%02zu",i);
        a->nodes[i].authored_x_m=-.3+h*(double)x;
        a->nodes[i].authored_y_m=.9+h*(double)y;
        a->nodes[i].mass_kg=.72/(double)(n*n);
    }
    for(size_t y=0;y<n;++y)for(size_t x=0;x<n;++x) {
        size_t i=y*n+x;
        if(x+1<n)grid_link(a,i,i+1);
        if(y+1<n)grid_link(a,i,i+n);
        if(x+1<n && y+1<n) {
            grid_link(a,i,i+n+1);
            grid_area(a,i,i+1,i+n+1,.5*h*h,spec->area_normalized);
            grid_area(a,i,i+n+1,i+n,.5*h*h,spec->area_normalized);
        }
    }
    return true;
}

static double energy(const ConnectedMechanicsDynamicAssembly *a,double sx,double shear) {
    double result=0;
    for(size_t i=0;i<a->constraint_count;++i) {
        const ConnectedMechanicsDynamicConstraint *c=&a->constraints[i];
        const ConnectedMechanicsDynamicNode *x=&a->nodes[c->node_a_index],*y=&a->nodes[c->node_b_index];
        double dx=y->authored_x_m-x->authored_x_m,dy=y->authored_y_m-x->authored_y_m;
        double value=0;
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE)value=hypot(sx*dx+shear*dy,dy)-c->rest_length_m;
        else if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA) {
            const ConnectedMechanicsDynamicNode *z=&a->nodes[c->node_c_index];
            value=.5*sx*(dx*(z->authored_y_m-x->authored_y_m)-dy*(z->authored_x_m-x->authored_x_m))-c->rest_area_m2;
        } else continue;
        result+=value*value/(2*c->compliance_m_per_n);
    }
    return result;
}
static void affine(CmsTestSuite *suite) {
    const ConnectedMechanicsSurfaceMaterial material={1,250,1000};
    double reference[5]={0};
    for(size_t n=2;n<=3;++n) {
        /* Keep both node and constraint counts inside the protected world. */
        Case c={"surface",n,true};ConnectedMechanicsDynamicAssembly a,b;
        CMS_TEST_REQUIRE(suite,seed_grid(&c,&a));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_surface_material_compile(&a,&material,&b));
        for(size_t k=0;k<5;++k) {
            double sx=k==0?1:k==1?1.1:k==2?.9:1,shear=k==3?.1:k==4?-.1:0;
            double expected=.36*250/6*((sx-1)*(sx-1)+(hypot(shear,1)-1)*(hypot(shear,1)-1)+
                (hypot(sx+shear,1)/sqrt(2)-1)*(hypot(sx+shear,1)/sqrt(2)-1))+.36*1000/2*(sx-1)*(sx-1);
            double actual=energy(&b,sx,shear);
            CMS_TEST_CHECK(suite,fabs(actual-expected)<1e-10);
            if(n==2)reference[k]=actual;else CMS_TEST_CHECK(suite,fabs(actual-reference[k])<1e-10);
            /* Generalized stretch load = derivative of independent energy density. */
            double q=hypot(sx+shear,1),expected_force=.36*250/3*((sx-1)+(q/sqrt(2)-1)*(sx+shear)/(sqrt(2)*q))+.36*1000*(sx-1);
            double numerical_force=(energy(&b,sx+1e-6,shear)-energy(&b,sx-1e-6,shear))/2e-6;
            CMS_TEST_CHECK(suite,fabs(numerical_force-expected_force)<1e-7);
        }
        for(size_t i=0;i<a.constraint_count;++i)b.constraints[i].compliance_m_per_n=a.constraints[i].compliance_m_per_n;
        memset(&b.surface_material,0,sizeof(b.surface_material));
        CMS_TEST_CHECK(suite,memcmp(&a,&b,sizeof(a))==0);
        /* Applying to a strained current geometry uses the retained rest metrics. */
        a.nodes[1].authored_x_m+=.03;
        CMS_TEST_CHECK(suite,connected_mechanics_sim_surface_material_compile(&a,&material,&a));
    }
}
static void reject(CmsTestSuite *suite) {
    Case c={"invalid",2,true};ConnectedMechanicsDynamicAssembly a,out,before;
    ConnectedMechanicsSurfaceMaterial m={1,250,1000};CMS_TEST_REQUIRE(suite,seed_grid(&c,&a));
    memset(&out,0x5a,sizeof(out));before=out;
    for(unsigned k=0;k<7;++k) {
        ConnectedMechanicsDynamicAssembly bad=a;ConnectedMechanicsSurfaceMaterial invalid=m;
        if(k==0)invalid.version=2;
        if(k==1)invalid.edge_modulus_n_per_m=NAN;
        if(k==2)invalid.area_modulus_n_per_m=0;
        if(k==3)bad.constraints[0].rest_length_m*=2;
        if(k==4)bad.constraints[3].rest_area_m2*=2;
        if(k==5){bad.constraints[bad.constraint_count]=bad.constraints[0];snprintf(bad.constraints[bad.constraint_count++].id,sizeof(bad.constraints[0].id),"duplicate");}
        if(k==6){bad.constraints[bad.constraint_count]=bad.constraints[3];snprintf(bad.constraints[bad.constraint_count++].id,sizeof(bad.constraints[0].id),"duplicate_triangle");}
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_surface_material_compile(&bad,&invalid,&out));
        CMS_TEST_CHECK(suite,memcmp(&out,&before,sizeof(out))==0);
    }
}
static void loaded(CmsTestSuite *suite) {
    Case c={"loaded",2,true};ConnectedMechanicsDynamicAssembly a,target;
    ConnectedMechanicsSurfaceMaterial m={1,250,1000};
    CMS_TEST_REQUIRE(suite,seed_grid(&c,&a));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_surface_material_compile(&a,&m,&a));
    for(size_t i=0;i<3;++i)a.nodes[i].fixed=true;
    a.linear_damping_n_s_per_m=2;
    target=a;target.nodes[3].authored_x_m+=.01;target.nodes[3].authored_y_m-=.01;
    double h=1e-6;
    target.nodes[3].authored_x_m+=h;double plus=energy(&target,1,0);
    target.nodes[3].authored_x_m-=2*h;double minus=energy(&target,1,0);
    target.nodes[3].authored_x_m+=h;a.nodes[3].external_force_x_n=(plus-minus)/(2*h);
    target.nodes[3].authored_y_m+=h;plus=energy(&target,1,0);
    target.nodes[3].authored_y_m-=2*h;minus=energy(&target,1,0);
    target.nodes[3].authored_y_m+=h;a.nodes[3].external_force_y_n=(plus-minus)/(2*h);
    for(unsigned rate=480;rate<=960;rate*=2) {
        ConnectedMechanicsCompiledWorld w;ConnectedMechanicsWorldState state;ConnectedMechanicsWorldScratch scratch;
        ConnectedMechanicsDynamicRuntime published;ConnectedMechanicsWorldDiagnostics diagnostics;
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_runtime_reset(&a,&w,&state,&scratch,&published,&diagnostics));
        for(unsigned step=0;step<8*rate;++step)
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_world_step(&w,&state,&scratch,1./rate,&published,&diagnostics));
        double error=hypot(state.particles[3].position_x_m-target.nodes[3].authored_x_m,
                           state.particles[3].position_y_m-target.nodes[3].authored_y_m);
        printf("CMS_SURFACE_LOAD rate=%u duration=8 position_error_m=%.12g kinetic_j=%.12g\n",rate,error,state.measurements.kinetic_energy_j);
        CMS_TEST_CHECK(suite,error<2e-4);
        CMS_TEST_CHECK(suite,state.measurements.kinetic_energy_j<1e-8);
    }
}
static void authoring(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;connected_mechanics_sim_app_context_init(&c);
    Case grid={"surface_edit",2,true};CMS_TEST_REQUIRE(suite,seed_grid(&grid,&c.dynamic_draft_assembly));
    c.dynamic_edit_mode=true;c.sim_loop.paused=true;
    ConnectedMechanicsDynamicAssembly original=c.dynamic_draft_assembly;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE,1));
    CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.surface_material.version==1);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE,.5));
    CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.surface_material.edge_modulus_n_per_m==500);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE,2));
    CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.surface_material.area_modulus_n_per_m==500);
    ConnectedMechanicsDynamicAssembly material=c.dynamic_draft_assembly;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE,0));
    CMS_TEST_CHECK(suite,memcmp(material.constraints,c.dynamic_draft_assembly.constraints,sizeof(material.constraints))==0);
    CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.surface_material.version==0);
    for(size_t i=0;i<original.node_count;++i)CMS_TEST_CHECK(suite,memcmp(&original.nodes[i],&material.nodes[i],sizeof(original.nodes[i]))==0);
    ConnectedMechanicsRootState roots;ConnectedMechanicsProjectSession session;ConnectedMechanicsProjectDocument parsed;
    char text[65536];size_t length;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_roots_initialize(&roots,"/tmp"));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_session_initialize(&session,&roots));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_new(&session,"surface").code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_model_seed_four_beams(&session.document.mechanics_model));
    session.document.scene_count=(uint32_t)session.document.mechanics_model.node_count;
    session.document.experiment_count=(uint32_t)session.document.mechanics_model.experiment_count;
    session.document.dynamic_assembly=material;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&session.document,&parsed));
    const char *record=strstr(text,"dynamic.surface=1,500,500\n");CMS_TEST_REQUIRE(suite,record!=NULL);
    const char *bad[]={"dynamic.surface=0,500,500\n","dynamic.surface=2,500,500\n","dynamic.surface=1,nan,500\n",
        "dynamic.surface=1,0,500\n","dynamic.surface=1,500,500junk\n","dynamic.surface=1,250,500\n",
        "dynamic.surface=1,500,500\ndynamic.surface=1,500,500\n"};
    for(size_t i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        char invalid[65536];size_t prefix=(size_t)(record-text);memcpy(invalid,text,prefix);
        int n=snprintf(invalid+prefix,sizeof(invalid)-prefix,"%s%s",bad[i],record+strlen("dynamic.surface=1,500,500\n"));
        CMS_TEST_REQUIRE(suite,n>0 && (size_t)n<sizeof(invalid)-prefix);
        ConnectedMechanicsProjectDocument before=parsed;
        CMS_TEST_CHECK(suite,connected_mechanics_sim_project_parse(invalid,strlen(invalid),&parsed).code==CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID);
        CMS_TEST_CHECK(suite,memcmp(&before,&parsed,sizeof(before))==0);
    }
    text[14]='1';text[15]='8';CMS_TEST_CHECK(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID);
    session.document.dynamic_assembly=original;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);
    text[14]='1';text[15]='8';CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&parsed).code==CONNECTED_MECHANICS_PROJECT_OK);
    CMS_TEST_CHECK(suite,parsed.dynamic_assembly.surface_material.version==0);
    ConnectedMechanicsScene2D scene;ConnectedMechanicsDynamicAssembly rebuilt;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scene2d_from_assembly("surface_scene",&material,&scene));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scene2d_compile(&scene,&rebuilt));
    CMS_TEST_CHECK(suite,rebuilt.surface_material.edge_modulus_n_per_m==500 && rebuilt.surface_material.area_modulus_n_per_m==500);
}
int main(void){CmsTestSuite suite;cms_test_suite_init(&suite,"surface_material");affine(&suite);reject(&suite);loaded(&suite);authoring(&suite);return cms_test_suite_finish(&suite);}
