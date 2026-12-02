#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool finite_body(const CoreRigid2DBody *body) {
    return body != NULL && core_rigid2d_body_validate(body) && isfinite(body->angle_rad) &&
        isfinite(body->angular_velocity_radps);
}

static bool definition_valid(const ConnectedMechanicsRigidBodyDefinition *body) {
    return body != NULL && body->id[0] != '\0' && core_collision2d_shape_validate(&body->shape) &&
        isfinite(body->position_x_m) && isfinite(body->position_y_m) && isfinite(body->angle_rad) &&
        isfinite(body->velocity_x_m_per_s) && isfinite(body->velocity_y_m_per_s) &&
        isfinite(body->angular_velocity_radps) && isfinite(body->force_x_n) &&
        isfinite(body->force_y_n) && isfinite(body->torque_nm) &&
        (body->mode != CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC || body->mass_kg > 0.0);
}

bool connected_mechanics_sim_rigid_world_validate(const ConnectedMechanicsRigidWorld *world) {
    size_t i;
    if (world == NULL || world->body_count > CONNECTED_MECHANICS_RIGID_BODY_CAPACITY ||
        world->joint_count > CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY ||
        !isfinite(world->gravity_x_m_per_s2) || !isfinite(world->gravity_y_m_per_s2) ||
        world->solver_iterations == 0u) return false;
    for (i = 0u; i < world->body_count; ++i) if (!definition_valid(&world->bodies[i])) return false;
    for (i = 0u; i < world->joint_count; ++i) {
        const ConnectedMechanicsRigidJointDefinition *joint = &world->joints[i];
        if (joint->id[0] == '\0' || joint->body_a_index >= world->body_count ||
            joint->body_b_index >= world->body_count || joint->body_a_index == joint->body_b_index ||
            !isfinite(joint->anchor_x_m) || !isfinite(joint->anchor_y_m) ||
            !isfinite(joint->axis_x) || !isfinite(joint->axis_y) || !isfinite(joint->target_length_m) ||
            !isfinite(joint->pulley_radius_m) || joint->pulley_radius_m < 0.0 || !isfinite(joint->target_speed_radps) || !isfinite(joint->lower_limit) ||
            !isfinite(joint->upper_limit) || joint->lower_limit > joint->upper_limit) return false;
        if ((joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_ROPE ||
             joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) && joint->target_length_m <= 0.0) return false;
    }
    return true;
}

bool connected_mechanics_sim_rigid_world_reset(const ConnectedMechanicsRigidWorld *world,
    ConnectedMechanicsRigidWorldState *state, ConnectedMechanicsRigidWorldDiagnostics *diagnostics) {
    size_t i;
    if (state == NULL || diagnostics == NULL || !connected_mechanics_sim_rigid_world_validate(world)) return false;
    memset(state, 0, sizeof(*state)); memset(diagnostics, 0, sizeof(*diagnostics));
    diagnostics->within_capacity = true; diagnostics->body_count = world->body_count; diagnostics->joint_count = world->joint_count;
    for (i = 0u; i < world->body_count; ++i) {
        const ConnectedMechanicsRigidBodyDefinition *definition = &world->bodies[i];
        CoreRigid2DBody *body = &state->bodies[i];
        if (definition->mode == CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC) {
            if (!core_rigid2d_body_init_dynamic(body, (int)i + 1, definition->shape,
                    core_collision2d_vec2(definition->position_x_m, definition->position_y_m),
                    core_collision2d_vec2(definition->velocity_x_m_per_s, definition->velocity_y_m_per_s),
                    definition->mass_kg, definition->material)) return false;
        } else if (!core_rigid2d_body_init_static(body, (int)i + 1, definition->shape,
                core_collision2d_vec2(definition->position_x_m, definition->position_y_m),
                definition->angle_rad, definition->material)) return false;
        body->angle_rad = definition->angle_rad;
        body->angular_velocity_radps = definition->angular_velocity_radps;
    }
    state->initialized = true; diagnostics->finite = true;
    return true;
}

static void project_pair(CoreRigid2DBody *a, CoreRigid2DBody *b, double error, double nx, double ny) {
    const double total = a->inverse_mass + b->inverse_mass;
    if (total <= 0.0) return;
    if (a->inverse_mass > 0.0) { a->position_m.x += error * nx * a->inverse_mass / total; a->position_m.y += error * ny * a->inverse_mass / total; }
    if (b->inverse_mass > 0.0) { b->position_m.x -= error * nx * b->inverse_mass / total; b->position_m.y -= error * ny * b->inverse_mass / total; }
}

static double distance_to_anchor(const CoreRigid2DBody *body, double x, double y, double *nx, double *ny) {
    const double dx = body->position_m.x - x, dy = body->position_m.y - y, length = hypot(dx, dy);
    *nx = length > 1e-12 ? dx / length : 0.0; *ny = length > 1e-12 ? dy / length : -1.0;
    return length;
}

static double body_radius(const CoreRigid2DBody *body) {
    return body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? body->shape.data.circle.radius :
        hypot(body->shape.data.box.half_width, body->shape.data.box.half_height);
}

static void remove_pair_velocity(CoreRigid2DBody *a, CoreRigid2DBody *b, double nx, double ny, bool unilateral) {
    const double total = a->inverse_mass + b->inverse_mass;
    const double normal_speed = (b->velocity_mps.x - a->velocity_mps.x) * nx + (b->velocity_mps.y - a->velocity_mps.y) * ny;
    if (total <= 0.0 || (unilateral && normal_speed <= 0.0)) return;
    if (a->inverse_mass > 0.0) { a->velocity_mps.x += normal_speed * nx * a->inverse_mass / total; a->velocity_mps.y += normal_speed * ny * a->inverse_mass / total; }
    if (b->inverse_mass > 0.0) { b->velocity_mps.x -= normal_speed * nx * b->inverse_mass / total; b->velocity_mps.y -= normal_speed * ny * b->inverse_mass / total; }
}

static void pulley_guide(const ConnectedMechanicsRigidWorld *world,
    const ConnectedMechanicsRigidJointDefinition *joint, CoreRigid2DBody *body, uint32_t body_index) {
    const ConnectedMechanicsRigidBodyDefinition *source = &world->bodies[body_index];
    const double axis_length = hypot(joint->axis_x, joint->axis_y);
    const double dx = axis_length > 1e-12 ? joint->axis_x / axis_length : 0.0;
    const double dy = axis_length > 1e-12 ? joint->axis_y / axis_length : -1.0;
    const double px = -dy, py = dx;
    const double authored_transverse = (source->position_x_m - joint->anchor_x_m) * px + (source->position_y_m - joint->anchor_y_m) * py;
    const double side = authored_transverse < 0.0 ? -1.0 : 1.0;
    const double clearance = joint->pulley_radius_m + body_radius(body);
    double rx = body->position_m.x - joint->anchor_x_m, ry = body->position_m.y - joint->anchor_y_m;
    double along = rx * dx + ry * dy;
    const double transverse = rx * px + ry * py;
    if (joint->pulley_radius_m > 0.0 && body->inverse_mass > 0.0) {
        body->position_m.x += (side * joint->pulley_radius_m - transverse) * px;
        body->position_m.y += (side * joint->pulley_radius_m - transverse) * py;
        rx = body->position_m.x - joint->anchor_x_m; ry = body->position_m.y - joint->anchor_y_m; along = rx * dx + ry * dy;
        if (along < clearance) { body->position_m.x += (clearance - along) * dx; body->position_m.y += (clearance - along) * dy; }
        { const double transverse_speed = body->velocity_mps.x * px + body->velocity_mps.y * py;
          const double along_speed = body->velocity_mps.x * dx + body->velocity_mps.y * dy;
          body->velocity_mps.x -= transverse_speed * px; body->velocity_mps.y -= transverse_speed * py;
          if (along <= clearance + 1e-9 && along_speed < 0.0) { body->velocity_mps.x -= along_speed * dx; body->velocity_mps.y -= along_speed * dy; } }
    }
}

static double solve_joint(const ConnectedMechanicsRigidWorld *world, const ConnectedMechanicsRigidJointDefinition *joint,
                          CoreRigid2DBody *a, CoreRigid2DBody *b) {
    double nx, ny, error;
    if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_HINGE) {
        const double dx = b->position_m.x - a->position_m.x, dy = b->position_m.y - a->position_m.y;
        const double length = hypot(dx, dy); nx = length > 1e-12 ? dx / length : 1.0; ny = length > 1e-12 ? dy / length : 0.0;
        error = length - joint->target_length_m; project_pair(a, b, error, nx, ny); remove_pair_velocity(a, b, nx, ny, false); return fabs(error);
    }
    if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_SLIDER) {
        const double axis_length = hypot(joint->axis_x, joint->axis_y); const double ux = axis_length > 0.0 ? joint->axis_x / axis_length : 1.0; const double uy = axis_length > 0.0 ? joint->axis_y / axis_length : 0.0;
        const double transverse = (b->position_m.x - a->position_m.x) * -uy + (b->position_m.y - a->position_m.y) * ux;
        const double along = (b->position_m.x - a->position_m.x) * ux + (b->position_m.y - a->position_m.y) * uy;
        project_pair(a, b, transverse, -uy, ux);
        error = along < joint->lower_limit ? along - joint->lower_limit :
            along > joint->upper_limit ? along - joint->upper_limit : 0.0;
        if (error != 0.0) project_pair(a, b, error, ux, uy);
        return fmax(fabs(transverse), fabs(error));
    }
    if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_MOTOR) {
        error = (b->angular_velocity_radps - a->angular_velocity_radps) - joint->target_speed_radps;
        if (a->inverse_inertia > 0.0) a->angular_velocity_radps += error * 0.5;
        if (b->inverse_inertia > 0.0) b->angular_velocity_radps -= error * 0.5;
        return fabs(error);
    }
    if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_ROPE) {
        const double dx = b->position_m.x - a->position_m.x, dy = b->position_m.y - a->position_m.y, length = hypot(dx, dy);
        nx = length > 1e-12 ? dx / length : 1.0; ny = length > 1e-12 ? dy / length : 0.0; error = length - joint->target_length_m;
        if (error > 0.0) { project_pair(a, b, error, nx, ny); remove_pair_velocity(a, b, nx, ny, true); } return fabs(error > 0.0 ? error : 0.0);
    }
    /* K12 pulley: two spans from one fixed axis retain a shared massless length. */
    {
        double ax, ay, bx, by; pulley_guide(world, joint, a, joint->body_a_index); pulley_guide(world, joint, b, joint->body_b_index);
        const double length_a = distance_to_anchor(a, joint->anchor_x_m, joint->anchor_y_m, &ax, &ay);
        const double length_b = distance_to_anchor(b, joint->anchor_x_m, joint->anchor_y_m, &bx, &by); const double total_inverse = a->inverse_mass + b->inverse_mass;
        error = length_a + length_b - joint->target_length_m;
        if (error > 0.0 && total_inverse > 0.0) {
            if (a->inverse_mass > 0.0) { a->position_m.x -= error * ax * a->inverse_mass / total_inverse; a->position_m.y -= error * ay * a->inverse_mass / total_inverse; }
            if (b->inverse_mass > 0.0) { b->position_m.x -= error * bx * b->inverse_mass / total_inverse; b->position_m.y -= error * by * b->inverse_mass / total_inverse; }
        }
        if (error >= -1e-8) {
            const double span_speed = a->velocity_mps.x * ax + a->velocity_mps.y * ay + b->velocity_mps.x * bx + b->velocity_mps.y * by;
            if (span_speed > 0.0) { if (a->inverse_mass > 0.0) { a->velocity_mps.x -= span_speed * ax * a->inverse_mass / total_inverse; a->velocity_mps.y -= span_speed * ay * a->inverse_mass / total_inverse; } if (b->inverse_mass > 0.0) { b->velocity_mps.x -= span_speed * bx * b->inverse_mass / total_inverse; b->velocity_mps.y -= span_speed * by * b->inverse_mass / total_inverse; } }
        }
        return fabs(error > 0.0 ? error : 0.0);
    }
}

bool connected_mechanics_sim_rigid_world_step(const ConnectedMechanicsRigidWorld *world,
    ConnectedMechanicsRigidWorldState *state, double dt_seconds,
    ConnectedMechanicsRigidWorldDiagnostics *diagnostics) {
    size_t i, iteration;
    if (state == NULL || diagnostics == NULL || !state->initialized || !connected_mechanics_sim_rigid_world_validate(world) || !isfinite(dt_seconds) || dt_seconds <= 0.0) return false;
    memset(diagnostics, 0, sizeof(*diagnostics)); diagnostics->within_capacity = true; diagnostics->body_count = world->body_count; diagnostics->joint_count = world->joint_count;
    for (i = 0u; i < world->body_count; ++i) {
        const ConnectedMechanicsRigidBodyDefinition *definition = &world->bodies[i]; CoreRigid2DBody *body = &state->bodies[i];
        if (definition->mode == CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC) {
            body->position_m.x += definition->kinematic_velocity_x_m_per_s * dt_seconds; body->position_m.y += definition->kinematic_velocity_y_m_per_s * dt_seconds; body->angle_rad += definition->kinematic_angular_velocity_radps * dt_seconds;
        } else if (definition->mode == CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC) {
            body->velocity_mps.x += (world->gravity_x_m_per_s2 + definition->force_x_n * body->inverse_mass) * dt_seconds;
            body->velocity_mps.y += (world->gravity_y_m_per_s2 + definition->force_y_n * body->inverse_mass) * dt_seconds;
            body->angular_velocity_radps += definition->torque_nm * body->inverse_inertia * dt_seconds;
            if (!core_rigid2d_body_integrate(body, dt_seconds)) return false;
        }
    }
    /* Reuse the shared manifold plus angular impulse solver whenever the
     * bounded rigid world has two circle carriers in contact. Shape pair
     * policy and scenario topology remain CMS-local. */
    for (i = 0u; i < world->body_count; ++i) {
        size_t j;
        for (j = i + 1u; j < world->body_count; ++j) {
            CoreRigid2DBody *a = &state->bodies[i];
            CoreRigid2DBody *b = &state->bodies[j];
            CoreCollision2DManifold manifold = core_collision2d_manifold_zero();
            CoreRigid2DAngularSolverResult result;
            CoreRigid2DSolverConfig config;
            if (a->shape.kind != CORE_COLLISION2D_SHAPE_CIRCLE ||
                b->shape.kind != CORE_COLLISION2D_SHAPE_CIRCLE) continue;
            if (core_collision2d_contact_circle_circle(a->id, b->id, a->position_m,
                    a->shape.data.circle.radius, b->position_m, b->shape.data.circle.radius,
                    &manifold) <= 0) continue;
            config = core_rigid2d_solver_config_default();
            config.restitution = 0.05;
            config.enable_friction = true;
            config.friction_coefficient = 0.25;
            if (!core_rigid2d_solver_apply_contact_angular(a, b, &manifold, config,
                    dt_seconds, &result)) return false;
            state->contact_count += 1u;
        }
    }
    for (iteration = 0u; iteration < world->solver_iterations; ++iteration) for (i = 0u; i < world->joint_count; ++i) {
        const ConnectedMechanicsRigidJointDefinition *joint = &world->joints[i]; const double residual = solve_joint(world, joint, &state->bodies[joint->body_a_index], &state->bodies[joint->body_b_index]);
        state->joint_residual_m[i] = residual; if (residual > state->maximum_joint_residual_m) state->maximum_joint_residual_m = residual;
    }
    for (i = 0u; i < world->body_count; ++i) if (!finite_body(&state->bodies[i])) return false;
    diagnostics->finite = true; diagnostics->contact_count = state->contact_count;
    diagnostics->maximum_joint_residual_m = state->maximum_joint_residual_m; return true;
}

static void body(ConnectedMechanicsRigidBodyDefinition *out, const char *id, double x, double y, double mass) {
    memset(out, 0, sizeof(*out)); (void)snprintf(out->id, sizeof(out->id), "%s", id); out->mode = CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC; out->shape = core_collision2d_shape_circle(0.08); out->position_x_m = x; out->position_y_m = y; out->mass_kg = mass; out->material = core_rigid2d_material(0.0, 0.25);
}

bool connected_mechanics_sim_rigid_seed_rotor_contact(ConnectedMechanicsRigidWorld *world) {
    if (world == NULL) return false;
    memset(world, 0, sizeof(*world));
    world->gravity_y_m_per_s2 = -9.81;
    world->solver_iterations = 12u;
    world->body_count = 2u;
    (void)snprintf(world->bodies[0].id, sizeof(world->bodies[0].id), "%s", "rotor_pivot");
    world->bodies[0].mode = CONNECTED_MECHANICS_RIGID_BODY_STATIC;
    world->bodies[0].shape = core_collision2d_shape_circle(0.06);
    world->bodies[0].position_y_m = 1.22;
    world->bodies[0].material = core_rigid2d_material(0.0, 0.25);
    body(&world->bodies[1], "rotor", 0.38, 1.22, 1.0);
    world->bodies[1].shape = core_collision2d_shape_box(0.18, 0.055);
    world->bodies[1].torque_nm = 0.90;
    world->joint_count = 1u;
    (void)snprintf(world->joints[0].id, sizeof(world->joints[0].id), "%s", "hinge_link");
    world->joints[0].kind = CONNECTED_MECHANICS_RIGID_JOINT_HINGE;
    world->joints[0].body_a_index = 0u;
    world->joints[0].body_b_index = 1u;
    world->joints[0].target_length_m = 0.38;
    return connected_mechanics_sim_rigid_world_validate(world);
}

bool connected_mechanics_sim_rigid_seed_pulley_counterweight(ConnectedMechanicsRigidWorld *world) {
    if (world == NULL) return false; memset(world, 0, sizeof(*world)); world->gravity_y_m_per_s2 = -9.81; world->solver_iterations = 16u; world->body_count = 3u; body(&world->bodies[0], "pulley_left_mass", -0.14, 0.72, 0.95); body(&world->bodies[1], "pulley_right_mass", 0.14, 0.72, 1.05);
    memset(&world->bodies[2], 0, sizeof(world->bodies[2])); (void)snprintf(world->bodies[2].id, sizeof(world->bodies[2].id), "%s", "pulley_fixed_axis"); world->bodies[2].mode = CONNECTED_MECHANICS_RIGID_BODY_STATIC; world->bodies[2].shape = core_collision2d_shape_circle(0.14); world->bodies[2].position_x_m = 0.0; world->bodies[2].position_y_m = 1.30; world->bodies[2].material = core_rigid2d_material(0.0, 0.25);
    world->joint_count = 1u; (void)snprintf(world->joints[0].id, sizeof(world->joints[0].id), "%s", "fixed_axis_pulley"); world->joints[0].kind = CONNECTED_MECHANICS_RIGID_JOINT_PULLEY; world->joints[0].body_a_index = 0u; world->joints[0].body_b_index = 1u; world->joints[0].anchor_x_m = 0.0; world->joints[0].anchor_y_m = 1.30; world->joints[0].axis_y = -1.0; world->joints[0].pulley_radius_m = 0.14; world->joints[0].target_length_m = 1.16; return connected_mechanics_sim_rigid_world_validate(world);
}

bool connected_mechanics_sim_rigid_run_proofs(void) {
    ConnectedMechanicsRigidWorld world; ConnectedMechanicsRigidWorldState first, second; ConnectedMechanicsRigidWorldDiagnostics diagnostics; size_t step;
    if (!connected_mechanics_sim_rigid_seed_rotor_contact(&world) || !connected_mechanics_sim_rigid_world_reset(&world, &first, &diagnostics)) return false;
    for (step = 0u; step < 240u; ++step) if (!connected_mechanics_sim_rigid_world_step(&world, &first, 1.0 / 480.0, &diagnostics)) return false;
    if (fabs(first.bodies[1].angle_rad) < 1e-5 || diagnostics.maximum_joint_residual_m > 0.08) return false;
    if (!connected_mechanics_sim_rigid_seed_pulley_counterweight(&world) || !connected_mechanics_sim_rigid_world_reset(&world, &first, &diagnostics) || !connected_mechanics_sim_rigid_world_reset(&world, &second, &diagnostics)) return false;
    for (step = 0u; step < 360u; ++step) { if (!connected_mechanics_sim_rigid_world_step(&world, &first, 1.0 / 480.0, &diagnostics) || !connected_mechanics_sim_rigid_world_step(&world, &second, 1.0 / 480.0, &diagnostics)) return false; }
    return memcmp(&first, &second, sizeof(first)) == 0 && diagnostics.finite && diagnostics.maximum_joint_residual_m < 0.08;
}

bool connected_mechanics_sim_rigid_authoring_apply_request(
    const ConnectedMechanicsRigidWorld *source, const char *request,
    ConnectedMechanicsRigidWorld *result) {
    char buffer[256]; char *line; char *save = NULL; size_t index;
    if (source == NULL || request == NULL || result == NULL ||
        !connected_mechanics_sim_rigid_world_validate(source) || strlen(request) >= sizeof(buffer)) return false;
    *result = *source; (void)snprintf(buffer, sizeof(buffer), "%s", request);
    line = strtok_r(buffer, "\n", &save);
    if (line == NULL) return false;
    if (strcmp(line, "CMS_RIGID_AUTHORING_REQUEST 1.1") == 0) {
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL) return false;
        if (strncmp(line, "body=", 5u) == 0) {
            ConnectedMechanicsRigidBodyDefinition body = {0};
            unsigned int mode, kind;
            double a, b;
            if (sscanf(line, "body=%31[^,],%u,%u,%lf,%lf,%lf,%lf,%lf", body.id,
                    &mode, &kind, &a, &b, &body.mass_kg, &body.torque_nm,
                    &body.angle_rad) != 8 ||
                mode < CONNECTED_MECHANICS_RIGID_BODY_STATIC ||
                mode > CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC ||
                !isfinite(a) || !isfinite(b) || !isfinite(body.mass_kg) ||
                !isfinite(body.torque_nm) || !isfinite(body.angle_rad)) return false;
            body.mode = (ConnectedMechanicsRigidBodyMode)mode;
            body.shape = kind == CORE_COLLISION2D_SHAPE_CIRCLE ? core_collision2d_shape_circle(a) :
                kind == CORE_COLLISION2D_SHAPE_BOX ? core_collision2d_shape_box(a, b) :
                (CoreCollision2DShape){0};
            for (index = 0u; index < result->body_count; ++index) {
                if (strcmp(result->bodies[index].id, body.id) == 0) {
                    ConnectedMechanicsRigidBodyDefinition candidate = result->bodies[index];
                    candidate.mode = body.mode; candidate.shape = body.shape;
                    candidate.mass_kg = body.mass_kg; candidate.torque_nm = body.torque_nm;
                    candidate.angle_rad = body.angle_rad;
                    result->bodies[index] = candidate;
                    return strtok_r(NULL, "\n", &save) == NULL &&
                        connected_mechanics_sim_rigid_world_validate(result);
                }
            }
        } else if (strncmp(line, "joint=", 6u) == 0) {
            ConnectedMechanicsRigidJointDefinition joint = {0};
            unsigned int kind;
            if (sscanf(line, "joint=%31[^,],%u,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                    joint.id, &kind, &joint.anchor_x_m, &joint.anchor_y_m,
                    &joint.axis_x, &joint.axis_y, &joint.target_length_m,
                    &joint.pulley_radius_m, &joint.target_speed_radps,
                    &joint.lower_limit, &joint.upper_limit) != 11 ||
                kind < CONNECTED_MECHANICS_RIGID_JOINT_HINGE ||
                kind > CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) return false;
            joint.kind = (ConnectedMechanicsRigidJointKind)kind;
            for (index = 0u; index < result->joint_count; ++index) {
                if (strcmp(result->joints[index].id, joint.id) == 0) {
                    ConnectedMechanicsRigidJointDefinition candidate = result->joints[index];
                    candidate.kind = joint.kind; candidate.anchor_x_m = joint.anchor_x_m;
                    candidate.anchor_y_m = joint.anchor_y_m; candidate.axis_x = joint.axis_x;
                    candidate.axis_y = joint.axis_y; candidate.target_length_m = joint.target_length_m;
                    candidate.pulley_radius_m = joint.pulley_radius_m;
                    candidate.target_speed_radps = joint.target_speed_radps;
                    candidate.lower_limit = joint.lower_limit; candidate.upper_limit = joint.upper_limit;
                    result->joints[index] = candidate;
                    return strtok_r(NULL, "\n", &save) == NULL &&
                        connected_mechanics_sim_rigid_world_validate(result);
                }
            }
        }
        return false;
    }
    if (strcmp(line, "CMS_RIGID_AUTHORING_REQUEST 1.0") != 0) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL) return false;
    if (strncmp(line, "set_body=", 9u) == 0) {
        char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY]; double mass, torque;
        if (sscanf(line, "set_body=%31[^,],%lf,%lf", id, &mass, &torque) != 3 ||
            !isfinite(mass) || mass <= 0.0 || !isfinite(torque)) return false;
        for (index = 0u; index < result->body_count; ++index) if (strcmp(result->bodies[index].id, id) == 0) {
            if (result->bodies[index].mode != CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC) return false;
            result->bodies[index].mass_kg = mass; result->bodies[index].torque_nm = torque;
            return strtok_r(NULL, "\n", &save) == NULL && connected_mechanics_sim_rigid_world_validate(result);
        }
    } else if (strncmp(line, "set_joint=", 10u) == 0) {
        char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY]; double target_length;
        if (sscanf(line, "set_joint=%31[^,],%lf", id, &target_length) != 2 ||
            !isfinite(target_length) || target_length <= 0.0) return false;
        for (index = 0u; index < result->joint_count; ++index) if (strcmp(result->joints[index].id, id) == 0 &&
            (result->joints[index].kind == CONNECTED_MECHANICS_RIGID_JOINT_ROPE || result->joints[index].kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY)) {
            result->joints[index].target_length_m = target_length;
            return strtok_r(NULL, "\n", &save) == NULL && connected_mechanics_sim_rigid_world_validate(result);
        }
    }
    return false;
}

bool connected_mechanics_sim_rigid_authoring_build_body_request(
    const ConnectedMechanicsRigidBodyDefinition *body, char *output,
    size_t output_capacity) {
    double a;
    double b;
    int written;
    if (!definition_valid(body) || output == NULL || output_capacity == 0u) return false;
    a = body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? body->shape.data.circle.radius : body->shape.data.box.half_width;
    b = body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? 0.0 : body->shape.data.box.half_height;
    written = snprintf(output, output_capacity,
        "CMS_RIGID_AUTHORING_REQUEST 1.1\nbody=%s,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        body->id, (unsigned int)body->mode, (unsigned int)body->shape.kind, a, b,
        body->mass_kg, body->torque_nm, body->angle_rad);
    return written >= 0 && (size_t)written < output_capacity;
}

bool connected_mechanics_sim_rigid_authoring_build_joint_request(
    const ConnectedMechanicsRigidJointDefinition *joint, char *output,
    size_t output_capacity) {
    int written;
    if (joint == NULL || joint->id[0] == '\0' || output == NULL || output_capacity == 0u) return false;
    written = snprintf(output, output_capacity,
        "CMS_RIGID_AUTHORING_REQUEST 1.1\njoint=%s,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        joint->id, (unsigned int)joint->kind, joint->anchor_x_m, joint->anchor_y_m,
        joint->axis_x, joint->axis_y, joint->target_length_m, joint->pulley_radius_m,
        joint->target_speed_radps, joint->lower_limit, joint->upper_limit);
    return written >= 0 && (size_t)written < output_capacity;
}
