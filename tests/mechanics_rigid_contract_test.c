#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_k11_rigid_rotation(CmsTestSuite *suite) {
    ConnectedMechanicsRigidWorld world;
    ConnectedMechanicsRigidWorldState state;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_rotor_contact(&world));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&world, &state, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, state.bodies[0].inverse_mass == 0.0 &&
        state.bodies[1].inverse_inertia > 0.0 && state.bodies[1].inverse_mass > 0.0,
        "K11 uses a static pivot plus shared shape-derived dynamic inertia");
    for (step = 0u; step < 240u; ++step) CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_rigid_world_step(&world, &state, 1.0 / 480.0, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, diagnostics.finite && fabs(state.bodies[1].angle_rad) > 1e-5 &&
        diagnostics.maximum_joint_residual_m < 0.08 &&
        fabs((state.bodies[1].velocity_mps.x - state.bodies[0].velocity_mps.x) *
             (state.bodies[1].position_m.x - state.bodies[0].position_m.x) +
             (state.bodies[1].velocity_mps.y - state.bodies[0].velocity_mps.y) *
             (state.bodies[1].position_m.y - state.bodies[0].position_m.y)) < 1e-6,
        "torque creates angular response while the hinge removes only forbidden radial velocity");
}

static void test_k11_body_modes_and_shared_contact(CmsTestSuite *suite) {
    ConnectedMechanicsRigidWorld world;
    ConnectedMechanicsRigidWorldState state;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    memset(&world, 0, sizeof(world));
    world.solver_iterations = 1u;
    world.body_count = 3u;
    for (size_t i = 0u; i < world.body_count; ++i) {
        (void)snprintf(world.bodies[i].id, sizeof(world.bodies[i].id), "mode_%zu", i);
        world.bodies[i].shape = core_collision2d_shape_circle(0.10);
        world.bodies[i].material = core_rigid2d_material(0.0, 0.25);
        world.bodies[i].mass_kg = 1.0;
    }
    world.bodies[0].mode = CONNECTED_MECHANICS_RIGID_BODY_STATIC;
    world.bodies[0].position_x_m = -0.15;
    world.bodies[1].mode = CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC;
    world.bodies[1].position_x_m = 0.15;
    world.bodies[1].kinematic_velocity_x_m_per_s = 0.5;
    world.bodies[2].mode = CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC;
    world.bodies[2].position_x_m = 0.32;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&world, &state, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_step(&world, &state, 0.02, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, state.bodies[0].inverse_mass == 0.0 &&
        fabs(state.bodies[1].position_m.x - 0.16) < 1e-9 &&
        diagnostics.contact_count > 0u && diagnostics.finite,
        "static, kinematic, and dynamic bodies use the shared angular circle-contact solver");
}

static void test_k12_pulley_replay(CmsTestSuite *suite) {
    ConnectedMechanicsRigidWorld world;
    ConnectedMechanicsRigidWorldState first, second;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    size_t step;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(&world));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&world, &first, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&world, &second, &diagnostics));
    for (step = 0u; step < 360u; ++step) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_step(&world, &first, 1.0 / 480.0, &diagnostics));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_step(&world, &second, 1.0 / 480.0, &diagnostics));
    }
    CMS_TEST_CHECK_MSG(suite, memcmp(&first, &second, sizeof(first)) == 0 && diagnostics.finite &&
        diagnostics.maximum_joint_residual_m < 0.08 &&
        first.bodies[1].position_m.y < first.bodies[0].position_m.y &&
        fabs(first.bodies[0].position_m.x + world.joints[0].pulley_radius_m) < 1e-9 &&
        fabs(first.bodies[1].position_m.x - world.joints[0].pulley_radius_m) < 1e-9 &&
        hypot(first.bodies[0].position_m.x - world.joints[0].anchor_x_m,
              first.bodies[0].position_m.y - world.joints[0].anchor_y_m) >=
            world.joints[0].pulley_radius_m + first.bodies[0].shape.data.circle.radius - 1e-9,
        "K12 fixed-axis pulley preserves exact replay, guided spans, wheel clearance, and heavier descent");
}

static void test_k12_joint_families(CmsTestSuite *suite) {
    ConnectedMechanicsRigidWorld world;
    ConnectedMechanicsRigidWorldState state;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    memset(&world, 0, sizeof(world));
    world.solver_iterations = 8u;
    world.body_count = 2u;
    for (size_t i = 0u; i < world.body_count; ++i) {
        (void)snprintf(world.bodies[i].id, sizeof(world.bodies[i].id), "body_%zu", i);
        world.bodies[i].mode = CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC;
        world.bodies[i].shape = core_collision2d_shape_circle(0.05);
        world.bodies[i].position_x_m = i == 0u ? 0.0 : 0.42;
        world.bodies[i].position_y_m = i == 0u ? 0.0 : 0.18;
        world.bodies[i].mass_kg = 1.0;
        world.bodies[i].material = core_rigid2d_material(0.0, 0.2);
    }
    world.joint_count = 3u;
    world.joints[0] = (ConnectedMechanicsRigidJointDefinition){.id = "slider", .kind = CONNECTED_MECHANICS_RIGID_JOINT_SLIDER, .body_a_index = 0u, .body_b_index = 1u, .axis_x = 1.0, .lower_limit = 0.20, .upper_limit = 0.40};
    world.joints[1] = (ConnectedMechanicsRigidJointDefinition){.id = "motor", .kind = CONNECTED_MECHANICS_RIGID_JOINT_MOTOR, .body_a_index = 0u, .body_b_index = 1u, .target_speed_radps = 1.25};
    world.joints[2] = (ConnectedMechanicsRigidJointDefinition){.id = "rope", .kind = CONNECTED_MECHANICS_RIGID_JOINT_ROPE, .body_a_index = 0u, .body_b_index = 1u, .target_length_m = 0.28};
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&world, &state, &diagnostics));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_step(&world, &state, 1.0 / 480.0, &diagnostics));
    CMS_TEST_CHECK_MSG(suite, fabs(state.bodies[1].position_m.y - state.bodies[0].position_m.y) < 1e-6 &&
        hypot(state.bodies[1].position_m.x - state.bodies[0].position_m.x,
              state.bodies[1].position_m.y - state.bodies[0].position_m.y) <= 0.280001 &&
        fabs(state.bodies[1].angular_velocity_radps - state.bodies[0].angular_velocity_radps - 1.25) < 1e-6,
        "slider limits, speed motor, and rope-length constraint have deterministic observable outcomes");
}

static void test_rigid_authoring_transaction(CmsTestSuite *suite) {
    static const char valid[] = "CMS_RIGID_AUTHORING_REQUEST 1.0\nset_body=rotor,1.75,0.60\n";
    static const char rejected[] = "CMS_RIGID_AUTHORING_REQUEST 1.0\nset_body=pulley_fixed_axis,1.75,0.60\n";
    ConnectedMechanicsRigidWorld source, static_source, result;
    ConnectedMechanicsRigidBodyDefinition body;
    ConnectedMechanicsRigidJointDefinition joint;
    char body_request[256];
    char joint_request[256];
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_rotor_contact(&source));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_authoring_apply_request(&source, valid, &result));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(&static_source));
    CMS_TEST_CHECK_MSG(suite, result.bodies[1].mass_kg == 1.75 && result.bodies[1].torque_nm == 0.60 &&
        source.bodies[1].mass_kg == 1.0 && !connected_mechanics_sim_rigid_authoring_apply_request(
            &static_source, rejected, &result),
        "bounded rigid authoring is validated and source-preserving");
    body = source.bodies[1];
    body.shape = core_collision2d_shape_circle(0.12);
    body.mode = CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC;
    body.angle_rad = 0.45;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_authoring_build_body_request(&body, body_request, sizeof(body_request)));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_authoring_apply_request(&source, body_request, &result));
    CMS_TEST_CHECK_MSG(suite, result.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE &&
        result.bodies[1].mode == CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC && result.bodies[1].angle_rad == 0.45 &&
        source.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_BOX,
        "K13 typed body request atomically preserves source and updates shape mode and angle");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(&source));
    joint = source.joints[0]; joint.target_length_m = 1.35; joint.pulley_radius_m = 0.18;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_authoring_build_joint_request(&joint, joint_request, sizeof(joint_request)) &&
        connected_mechanics_sim_rigid_authoring_apply_request(&source, joint_request, &result));
    CMS_TEST_CHECK_MSG(suite, result.joints[0].target_length_m == 1.35 && result.joints[0].pulley_radius_m == 0.18 &&
        source.joints[0].target_length_m == 1.16,
        "K13 typed pulley request updates applicable joint parameters atomically");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "mechanics_rigid_contract");
    test_k11_rigid_rotation(&suite);
    test_k11_body_modes_and_shared_contact(&suite);
    test_k12_pulley_replay(&suite);
    test_k12_joint_families(&suite);
    test_rigid_authoring_transaction(&suite);
    return cms_test_suite_finish(&suite);
}
