#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/project/project.h"
#include "../src/project/project_mechanics_format.h"
#include "test_support/test_harness.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool small_source(ConnectedMechanicsScalableClothSource *s, unsigned side) {
    if (!connected_mechanics_sim_scalable_cloth_preset_at(1u, s) ||
        !connected_mechanics_sim_scalable_cloth_make_material_explicit(s)) return false;
    s->rows = side; s->columns = side; s->spacing_m = 0.3 / (side - 1u);
    s->point_mass_kg = 0.09 / (side * side); s->top_y_m = 0.3;
    s->anchors[0] = (ConnectedMechanicsScalableClothAnchor){0,0,-0.15,0.3};
    s->anchors[1] = (ConnectedMechanicsScalableClothAnchor){0,side-1u,0.15,0.3};
    return connected_mechanics_sim_scalable_cloth_source_validate(s);
}
static bool advance(ConnectedMechanicsScalableClothWorld *w, unsigned count, double dt) {
    for (unsigned i = 0; i < count; ++i)
        if (!connected_mechanics_sim_scalable_cloth_world_step(w, dt)) return false;
    return true;
}
static double center_y(const ConnectedMechanicsScalableClothWorld *w) {
    double y = 0; for (size_t i = 0; i < w->point_count; ++i) y += w->points[i].y_m;
    return y / (double)w->point_count;
}
static double max_delta(const ConnectedMechanicsScalableClothWorld *a, const ConnectedMechanicsScalableClothWorld *b) {
    double d = 0; for (size_t i = 0; i < a->point_count; ++i) {
        d = fmax(d, fabs(a->points[i].x_m-b->points[i].x_m));
        d = fmax(d, fabs(a->points[i].y_m-b->points[i].y_m));
    } return d;
}
static void test_legacy_and_names(CmsTestSuite *suite) {
    for (size_t preset = 0; preset < 4; ++preset) {
        ConnectedMechanicsScalableClothSource legacy, explicit_source, renamed;
        ConnectedMechanicsScalableClothWorld a={0}, b={0}, c={0};
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(preset,&legacy));
        explicit_source=legacy;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_make_material_explicit(&explicit_source));
        renamed=explicit_source; strcpy(renamed.scene_id,"renamed_material_test");
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&legacy,&a));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&explicit_source,&b));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&renamed,&c));
        CMS_TEST_REQUIRE(suite, advance(&a,120,1.0/480) && advance(&b,120,1.0/480) && advance(&c,120,1.0/480));
        CMS_TEST_CHECK_MSG(suite,max_delta(&a,&b)==0 && max_delta(&b,&c)==0,"explicit defaults preserve physical trajectory; names no longer select rest physics");
        printf("CMS_B1_PARITY preset=%zu max_delta=%.17g rename_delta=%.17g\n",preset,max_delta(&a,&b),max_delta(&b,&c));
        const uint64_t frozen[] = {UINT64_C(0xc88e5e5977394989), UINT64_C(0x3f8133ec70ed21eb), UINT64_C(0x59a9966cc2ca14d8), UINT64_C(0x5d796f7dd7309f57)};
        CMS_TEST_REQUIRE(suite,advance(&a,1320,1.0/480));
        CMS_TEST_CHECK_MSG(suite,connected_mechanics_sim_scalable_cloth_world_state_digest(&a)==frozen[preset],"legacy three-second state digest remains frozen");
        explicit_source.gravity_y_m_per_s2=0;
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&explicit_source,&b));
        CMS_TEST_REQUIRE(suite,advance(&b,4,1.0/480));
        CMS_TEST_CHECK_MSG(suite,fabs(b.quality_diagnostics.total_signed_area_ratio-1)<1e-12,"area diagnostics use explicit rest geometry");
        connected_mechanics_sim_scalable_cloth_world_destroy(&a); connected_mechanics_sim_scalable_cloth_world_destroy(&b); connected_mechanics_sim_scalable_cloth_world_destroy(&c);
    }
}
static void test_source_and_persistence(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource s, parsed, preserved;
    ConnectedMechanicsScalableClothWorld world={0};
    char text[4096]; size_t size=0;
    CMS_TEST_REQUIRE(suite,small_source(&s,3));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_scalable_cloth_serialize(&s,text,sizeof(text),&size));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_scalable_cloth_parse(text,14,&parsed));
    CMS_TEST_CHECK(suite,memcmp(&s,&parsed,sizeof(s))==0);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_scalable_cloth_source_digest(&s)==connected_mechanics_sim_scalable_cloth_source_digest(&parsed));
    preserved=parsed;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_scalable_cloth_parse(text,13,&parsed) && memcmp(&parsed,&preserved,sizeof(parsed))==0);
    char *record=strstr(text,"material,1,"); CMS_TEST_REQUIRE(suite,record!=NULL); record[9]='9';
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_project_scalable_cloth_parse(text,14,&parsed) && memcmp(&parsed,&preserved,sizeof(parsed))==0);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&world));
    uint64_t before=connected_mechanics_sim_scalable_cloth_world_state_digest(&world);
    s.material.stretch_compliance_m_per_n=NAN;
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_scalable_cloth_world_compile(&s,&world));
    CMS_TEST_CHECK(suite,before==connected_mechanics_sim_scalable_cloth_world_state_digest(&world));
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
    static const char request[]="CMS_COMPOSABLE_2D_PRESET_REQUEST 1.2\nfamily,cloth_sheet\nscene_id,material_grid\nlabel,Material Grid\ntier,A\nquality,standard\ngrid,3,3,0.15,0.3,0.01\nanchor,0,0,-0.15,0.3\nanchor,0,2,0.15,0.3\nmaterial,1,0.0001,0.001,0.05,0.997,0.15\nrest,1,1,0.95\ngravity,-9.81\n";
    ConnectedMechanicsComposablePresetResult result;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_parse_composable_request(request,&s,&result));
    CMS_TEST_CHECK(suite,s.version==3 && s.material.version==1 && s.rest.kind==CONNECTED_MECHANICS_REST_FLAT_GRID);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_scalable_cloth_serialize(&s,text,sizeof(text),&size));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_scalable_cloth_parse(text,14,&parsed));
    CMS_TEST_CHECK(suite,memcmp(&s,&parsed,sizeof(s))==0);
}
static void test_rest_and_load(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource s;
    ConnectedMechanicsScalableClothWorld rest={0}, soft={0}, stiff={0}, heavy={0};
    CMS_TEST_REQUIRE(suite,small_source(&s,3)); s.gravity_y_m_per_s2=0;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&rest));
    double y0=center_y(&rest);
    CMS_TEST_REQUIRE(suite,advance(&rest,480,1.0/480));
    CMS_TEST_CHECK_MSG(suite,fabs(center_y(&rest)-y0)<1e-12 && rest.maximum_constraint_residual_m<1e-12,"unloaded rest remains at rest");
    /* Displace a free point without velocity, then release under zero load. */
    rest.points[7].y_m-=0.02; rest.points[7].previous_y_m=rest.points[7].y_m;
    CMS_TEST_REQUIRE(suite,advance(&rest,2400,1.0/480));
    double recovered=fabs(rest.points[7].y_m);
    CMS_TEST_CHECK_MSG(suite,recovered<0.01,"displaced cloth returns toward its explicit rest geometry");
    s.gravity_y_m_per_s2=-9.81;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&soft));
    s.material.stretch_compliance_m_per_n*=0.1; s.material.shear_compliance_m_per_n*=0.1; s.material.bend_compliance_m_per_n*=0.1;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&stiff));
    s.point_mass_kg*=3;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&heavy));
    CMS_TEST_REQUIRE(suite,advance(&soft,1440,1.0/480) && advance(&stiff,1440,1.0/480) && advance(&heavy,1440,1.0/480));
    CMS_TEST_CHECK_MSG(suite,center_y(&soft)<center_y(&stiff),"more compliant sheet deforms further under equal load");
    CMS_TEST_CHECK_MSG(suite,center_y(&heavy)<center_y(&stiff),"higher point mass deforms further with fixed discrete-link compliance");
    CMS_TEST_CHECK(suite,soft.quality_diagnostics.maximum_anchor_position_error_m==0 && soft.quality_diagnostics.inverted_triangle_count==0);
    printf("CMS_B1_RESPONSE rest_error=%.9g recovery_error=%.9g soft_y=%.9g stiff_y=%.9g heavy_y=%.9g\n",fabs(y0-0.15),recovered,center_y(&soft),center_y(&stiff),center_y(&heavy));
    connected_mechanics_sim_scalable_cloth_world_destroy(&rest); connected_mechanics_sim_scalable_cloth_world_destroy(&soft); connected_mechanics_sim_scalable_cloth_world_destroy(&stiff); connected_mechanics_sim_scalable_cloth_world_destroy(&heavy);
}
static void test_cloth_sensitivity(CmsTestSuite *suite) {
    for (unsigned side=3;side<=5;side+=2) {
        ConnectedMechanicsScalableClothSource s;
        ConnectedMechanicsScalableClothWorld a={0},b={0},c={0};
        CMS_TEST_REQUIRE(suite,small_source(&s,side));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&a) && connected_mechanics_sim_scalable_cloth_world_compile(&s,&b) && connected_mechanics_sim_scalable_cloth_world_compile(&s,&c));
        CMS_TEST_REQUIRE(suite,advance(&a,480,1.0/480) && advance(&b,960,1.0/960) && advance(&c,480,1.0/480));
        CMS_TEST_CHECK(suite,max_delta(&a,&c)==0 && fabs(center_y(&a)-center_y(&b))<0.1);
        printf("CMS_B1_SENSITIVITY side=%u total_mass=0.09 dt_a=%.9g dt_b=%.9g center_a=%.9g center_b=%.9g work_a=%llu work_b=%llu\n",side,1.0/480,1.0/960,center_y(&a),center_y(&b),(unsigned long long)a.quality_diagnostics.constraint_evaluation_count*480,(unsigned long long)b.quality_diagnostics.constraint_evaluation_count*960);
        /* Work changes need a new named solve profile; do not silently accept one. */
        s.solve_profile.projection_iterations_per_substep=7;
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_scalable_cloth_source_validate(&s));
        connected_mechanics_sim_scalable_cloth_world_destroy(&a);connected_mechanics_sim_scalable_cloth_world_destroy(&b);connected_mechanics_sim_scalable_cloth_world_destroy(&c);
    }
}
static void test_iteration_work(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource s;
    ConnectedMechanicsScalableClothWorld low={0}, high={0};
    CMS_TEST_REQUIRE(suite,small_source(&s,5));
    s.solve_profile.projection_iterations_per_substep=5;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&low));
    s.solve_profile.projection_iterations_per_substep=20;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_scalable_cloth_world_compile(&s,&high));
    CMS_TEST_REQUIRE(suite,advance(&low,480,1.0/480) && advance(&high,480,1.0/480));
    CMS_TEST_CHECK(suite,high.quality_diagnostics.constraint_evaluation_count==4*low.quality_diagnostics.constraint_evaluation_count);
    CMS_TEST_CHECK(suite,high.maximum_constraint_residual_m<low.maximum_constraint_residual_m);
    printf("CMS_B1_WORK iterations_low=5 iterations_high=20 residual_low=%.9g residual_high=%.9g center_low=%.9g center_high=%.9g\n",low.maximum_constraint_residual_m,high.maximum_constraint_residual_m,center_y(&low),center_y(&high));
    connected_mechanics_sim_scalable_cloth_world_destroy(&low);connected_mechanics_sim_scalable_cloth_world_destroy(&high);
}
static double spring_run(CmsTestSuite *suite,double gravity,double damping,double initial_extension,double dt,double duration) {
    ConnectedMechanicsDynamicAssembly a;
    ConnectedMechanicsCompiledWorld w;
    ConnectedMechanicsWorldState s;
    ConnectedMechanicsWorldScratch scratch;
    ConnectedMechanicsDynamicRuntime pub;
    ConnectedMechanicsWorldDiagnostics d;
    if (!connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(&a)) return NAN;
    a.gravity_y_m_per_s2=gravity; a.connectors[0].damping_n_s_per_m=damping;
    a.nodes[1].authored_y_m=a.nodes[0].authored_y_m-a.connectors[0].rest_length_m-initial_extension;
    if (!connected_mechanics_sim_world_runtime_reset(&a,&w,&s,&scratch,&pub,&d)) return NAN;
    for(unsigned i=0;i<(unsigned)llround(duration/dt);++i)
        if(!connected_mechanics_sim_world_step(&w,&s,&scratch,dt,&pub,&d)) return NAN;
    CMS_TEST_CHECK(suite,isfinite(s.particles[1].position_y_m));
    return a.nodes[0].authored_y_m-s.particles[1].position_y_m-a.connectors[0].rest_length_m;
}
static void test_spring_physics(CmsTestSuite *suite) {
    double rest=spring_run(suite,0,1.4,0,1.0/480,1);
    double equilibrium=spring_run(suite,-9.81,8,0,1.0/480,5);
    double release=spring_run(suite,0,8,0.2,1.0/480,5);
    double compression=spring_run(suite,0,8,-0.2,1.0/480,5);
    double undamped=spring_run(suite,0,0,0.2,1.0/480,5);
    double refined=spring_run(suite,-9.81,8,0,1.0/960,5);
    CMS_TEST_CHECK_MSG(suite,fabs(rest)<1e-12,"spring unloaded rest");
    CMS_TEST_CHECK_MSG(suite,fabs(equilibrium-9.81/35)<1e-5,"spring load agrees with mg/k");
    CMS_TEST_CHECK_MSG(suite,fabs(release)<1e-5 && fabs(compression)<1e-5,"both signs return toward rest");
    CMS_TEST_CHECK_MSG(suite,fabs(undamped)>0.01,"damping changes recovery envelope");
    CMS_TEST_CHECK(suite,fabs(equilibrium-refined)<1e-5);
    printf("CMS_B1_SPRING equilibrium=%.12g expected=%.12g release=%.12g compression=%.12g undamped=%.12g refined=%.12g\n",equilibrium,9.81/35,release,compression,undamped,refined);
}
int main(void) {
    CmsTestSuite suite; cms_test_suite_init(&suite,"mechanics_material_contract");
    test_legacy_and_names(&suite);test_source_and_persistence(&suite);test_rest_and_load(&suite);test_cloth_sensitivity(&suite);test_iteration_work(&suite);test_spring_physics(&suite);
    return cms_test_suite_finish(&suite);
}
