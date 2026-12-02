#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#include "connected_mechanics_sim/mechanics/mechanics_particle_response.h"
#include "connected_mechanics_sim/mechanics/mechanics_contact.h"

#include "core_collision2d.h"
#include "core_rigid2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool fail(ConnectedMechanicsWorldDiagnostics *diagnostics, const char *id, const char *message) {
    if (diagnostics != NULL) {
        diagnostics->code = CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE;
        (void)snprintf(diagnostics->entity_id, sizeof(diagnostics->entity_id), "%s", id);
        (void)snprintf(diagnostics->message, sizeof(diagnostics->message), "%s", message);
    }
    return false;
}

static CoreCollision2DShape collider_shape(const ConnectedMechanicsDynamicStaticCollider *collider) {
    return collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
        ? core_collision2d_shape_circle(collider->radius_m)
        : core_collision2d_shape_box(collider->half_width_m, collider->half_height_m);
}

static bool particle_is_attachment_held(const ConnectedMechanicsCompiledWorld *world,
                                        size_t particle_index) {
    size_t index;
    if (world == NULL) return false;
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsWorldConstraint *constraint = &world->constraints[index];
        if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT &&
            constraint->particle_a_index == particle_index) return true;
    }
    return false;
}

static bool sweep_kinematic_against_attachments(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    const ConnectedMechanicsWorldScratch *scratch,
    size_t body_index) {
    const ConnectedMechanicsDynamicKinematicBody *body = &world->kinematic_bodies[body_index];
    ConnectedMechanicsRuntimeKinematicBodyState *runtime = &state->kinematic_bodies[body_index];
    const double start_x = scratch->kinematic_previous_x_m[body_index];
    const double start_y = scratch->kinematic_previous_y_m[body_index];
    const double delta_x = runtime->position_x_m - start_x;
    const double delta_y = runtime->position_y_m - start_y;
    double earliest = 2.0;
    size_t index;
    for (index = 0u; index < world->particle_count; ++index) {
        const ConnectedMechanicsRuntimeNodeState *particle = &state->particles[index];
        const double radius = body->radius_m + world->particle_contact_radius_m;
        const double offset_x = start_x - particle->position_x_m;
        const double offset_y = start_y - particle->position_y_m;
        const double a = delta_x * delta_x + delta_y * delta_y;
        const double b = 2.0 * (offset_x * delta_x + offset_y * delta_y);
        const double c = offset_x * offset_x + offset_y * offset_y - radius * radius;
        double discriminant;
        double time;
        if (!particle_is_attachment_held(world, index)) continue;
        state->contact_diagnostics.protected_candidate_count++;
        if (c <= 0.0) {
            earliest = 0.0;
            continue;
        }
        if (a <= 1e-16) continue;
        discriminant = b * b - 4.0 * a * c;
        if (discriminant < 0.0) continue;
        time = (-b - sqrt(discriminant)) / (2.0 * a);
        if (time >= 0.0 && time <= 1.0 && time < earliest) earliest = time;
    }
    if (earliest > 1.0) return false;
    runtime->position_x_m = start_x + delta_x * earliest;
    runtime->position_y_m = start_y + delta_y * earliest;
    runtime->velocity_x_m_per_s = 0.0;
    runtime->velocity_y_m_per_s = 0.0;
    state->kinematic_body_blocked[body_index] = true;
    state->contact_diagnostics.kinematic_block_count++;
    return true;
}

/* K6 policy: pairs directly bound by a connector/distance constraint, or by
 * one cloth triangle, are structural neighbours rather than collision pairs.
 * This prevents the contact pass from fighting the topology it follows. */
static bool self_pair_is_excluded(const ConnectedMechanicsCompiledWorld *world,
                                  size_t a, size_t b) {
    size_t index;
    for (index = 0u; index < world->connection_count; ++index) {
        const ConnectedMechanicsWorldConnection *connection = &world->connections[index];
        if ((connection->particle_a_index == a && connection->particle_b_index == b) ||
            (connection->particle_a_index == b && connection->particle_b_index == a)) return true;
    }
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsWorldConstraint *constraint = &world->constraints[index];
        if ((constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE || constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION) &&
            ((constraint->particle_a_index == a && constraint->particle_b_index == b) ||
             (constraint->particle_a_index == b && constraint->particle_b_index == a))) return true;
        if (constraint->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA &&
            (constraint->particle_a_index == a || constraint->particle_b_index == a ||
             constraint->particle_c_index == a) &&
            (constraint->particle_a_index == b || constraint->particle_b_index == b ||
             constraint->particle_c_index == b)) return true;
    }
    return false;
}

static bool build_self_contact_pairs(const ConnectedMechanicsCompiledWorld *world,
                                     ConnectedMechanicsWorldState *state,
                                     ConnectedMechanicsWorldScratch *scratch,
                                     ConnectedMechanicsWorldDiagnostics *diagnostics) {
    const double cell_size = world->particle_contact_radius_m * 2.0;
    size_t a;
    scratch->self_contact_pair_count = 0u;
    if (!world->self_contact_enabled) return true;
    if (!isfinite(cell_size) || cell_size <= 0.0) return fail(diagnostics, "", "invalid self-contact cell size");
    for (a = 0u; a < world->particle_count; ++a) {
        const ConnectedMechanicsRuntimeNodeState *left = &state->particles[a];
        const long left_x = (long)floor(left->position_x_m / cell_size);
        const long left_y = (long)floor(left->position_y_m / cell_size);
        size_t b;
        for (b = a + 1u; b < world->particle_count; ++b) {
            const ConnectedMechanicsRuntimeNodeState *right = &state->particles[b];
            const long right_x = (long)floor(right->position_x_m / cell_size);
            const long right_y = (long)floor(right->position_y_m / cell_size);
            if (self_pair_is_excluded(world, a, b)) {
                state->contact_diagnostics.self_excluded_pair_count++;
                continue;
            }
            if (labs(left_x - right_x) > 1L || labs(left_y - right_y) > 1L) continue;
            state->contact_diagnostics.broadphase_pair_count++;
            if (scratch->self_contact_pair_count >= CONNECTED_MECHANICS_DYNAMIC_SELF_CONTACT_PAIR_CAPACITY)
                return fail(diagnostics, "", "self-contact pair capacity exceeded");
            scratch->self_contact_pair_a[scratch->self_contact_pair_count] = (uint32_t)a;
            scratch->self_contact_pair_b[scratch->self_contact_pair_count] = (uint32_t)b;
            scratch->self_contact_pair_count++;
            state->contact_diagnostics.self_candidate_count++;
        }
    }
    return true;
}

static bool resolve_self_contact_pair(const ConnectedMechanicsCompiledWorld *world,
                                      ConnectedMechanicsWorldState *state,
                                      size_t a_index, size_t b_index,double dt,
                                      ConnectedMechanicsWorldDiagnostics *diagnostics) {
    const ConnectedMechanicsWorldParticle *a = &world->particles[a_index];
    const ConnectedMechanicsWorldParticle *b = &world->particles[b_index];
    ConnectedMechanicsRuntimeNodeState *a_state = &state->particles[a_index];
    ConnectedMechanicsRuntimeNodeState *b_state = &state->particles[b_index];
    const bool a_protected = a->fixed || particle_is_attachment_held(world, a_index);
    const bool b_protected = b->fixed || particle_is_attachment_held(world, b_index);
    CoreCollision2DManifold manifold = core_collision2d_manifold_zero();
    CoreRigid2DBody body_a;
    CoreRigid2DBody body_b;
    CoreRigid2DSolverConfig config;
    CoreRigid2DSolverResult result;
    int contact_result;
    if (a_protected && b_protected) return true;
    contact_result = core_collision2d_contact_circle_circle((int)a_index + 1, (int)b_index + 1,
        core_collision2d_vec2(a_state->position_x_m, a_state->position_y_m), world->particle_contact_radius_m,
        core_collision2d_vec2(b_state->position_x_m, b_state->position_y_m), world->particle_contact_radius_m,
        &manifold);
    if (contact_result < 0) return fail(diagnostics, "", "shared self-contact generation failed");
    if (contact_result == 0) return true;
    if ((a_protected ? !core_rigid2d_body_init_static(&body_a, (int)a_index + 1,
             core_collision2d_shape_circle(world->particle_contact_radius_m),
             core_collision2d_vec2(a_state->position_x_m, a_state->position_y_m), 0.0,
             core_rigid2d_material(0.0, 0.25)) : !core_rigid2d_body_init_dynamic(&body_a, (int)a_index + 1,
             core_collision2d_shape_circle(world->particle_contact_radius_m),
             core_collision2d_vec2(a_state->position_x_m, a_state->position_y_m),
             core_collision2d_vec2(a_state->velocity_x_m_per_s, a_state->velocity_y_m_per_s), a->mass_kg,
             core_rigid2d_material(0.0, 0.25))) ||
        (b_protected ? !core_rigid2d_body_init_static(&body_b, (int)b_index + 1,
             core_collision2d_shape_circle(world->particle_contact_radius_m),
             core_collision2d_vec2(b_state->position_x_m, b_state->position_y_m), 0.0,
             core_rigid2d_material(0.0, 0.25)) : !core_rigid2d_body_init_dynamic(&body_b, (int)b_index + 1,
             core_collision2d_shape_circle(world->particle_contact_radius_m),
             core_collision2d_vec2(b_state->position_x_m, b_state->position_y_m),
             core_collision2d_vec2(b_state->velocity_x_m_per_s, b_state->velocity_y_m_per_s), b->mass_kg,
             core_rigid2d_material(0.0, 0.25)))) return fail(diagnostics, "", "shared self-contact body initialization failed");
    config = core_rigid2d_solver_config_default();
    config.restitution = 0.0;
    config.positional_correction_percent = 1.0;
    config.enable_friction = true;
    config.friction_coefficient = 0.25;
    if (!connected_mechanics_sim_particle_response(0,&body_a, &body_b, &manifold, config, dt, &result))
        return fail(diagnostics, "", "shared self-contact solve failed");
    if (!a_protected) { a_state->position_x_m = body_a.position_m.x; a_state->position_y_m = body_a.position_m.y; a_state->velocity_x_m_per_s = body_a.velocity_mps.x; a_state->velocity_y_m_per_s = body_a.velocity_mps.y; }
    if (!b_protected) { b_state->position_x_m = body_b.position_m.x; b_state->position_y_m = body_b.position_m.y; b_state->velocity_x_m_per_s = body_b.velocity_mps.x; b_state->velocity_y_m_per_s = body_b.velocity_mps.y; }
    state->contact_diagnostics.contact_count++;
    state->contact_diagnostics.self_contact_count++;
    if (result.impulse_applied) state->contact_diagnostics.impulse_count++;
    if (result.positional_correction_applied) state->contact_diagnostics.correction_count++;
    if (manifold.penetration_depth > state->contact_diagnostics.maximum_penetration_m)
        state->contact_diagnostics.maximum_penetration_m = manifold.penetration_depth;
    if (result.normal_impulse_kg_mps > state->contact_diagnostics.maximum_impulse_kg_mps)
        state->contact_diagnostics.maximum_impulse_kg_mps = result.normal_impulse_kg_mps;
    return true;
}

bool connected_mechanics_sim_contact_resolve_static(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    size_t iteration;
    if (world == NULL || state == NULL || scratch == NULL) return fail(diagnostics, "", "null static contact input");
    if(!connected_mechanics_sim_contact_bindings_validate(&world->contact_materials,world->particle_count,world->static_collider_count,world->kinematic_body_count))return fail(diagnostics,"","invalid contact material bindings");
    memset(&state->contact_diagnostics, 0, sizeof(state->contact_diagnostics));
    if(world->friction_policy>1u)return fail(diagnostics,"","invalid obstacle friction policy");
    if (world->static_collider_count == 0u && world->kinematic_body_count == 0u && !world->self_contact_enabled) return true;
    for (size_t body_index = 0u; body_index < world->kinematic_body_count; ++body_index) {
        (void)sweep_kinematic_against_attachments(world, state, scratch, body_index);
    }
    for (iteration = 0u; iteration < world->contact_iterations; ++iteration) {
        size_t particle_index;
        if (!build_self_contact_pairs(world, state, scratch, diagnostics)) return false;
        for (particle_index = 0u; particle_index < scratch->self_contact_pair_count;
             ++particle_index) {
            if (!resolve_self_contact_pair(world, state,
                    scratch->self_contact_pair_a[particle_index],
                    scratch->self_contact_pair_b[particle_index], scratch->dt_seconds, diagnostics)) return false;
        }
        for (particle_index = 0u; particle_index < world->particle_count; ++particle_index) {
            const ConnectedMechanicsWorldParticle *particle = &world->particles[particle_index];
            ConnectedMechanicsRuntimeNodeState *runtime = &state->particles[particle_index];
            size_t collider_index;
            if (particle->fixed || (world->friction_policy && particle_is_attachment_held(world,particle_index))) continue;
            for (collider_index = 0u; collider_index < world->static_collider_count; ++collider_index) {
                const ConnectedMechanicsDynamicStaticCollider *collider = &world->static_colliders[collider_index];
                CoreCollision2DShape proxy_shape = collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
                    ? core_collision2d_shape_circle(world->particle_contact_radius_m)
                    : core_collision2d_shape_box(world->particle_contact_radius_m, world->particle_contact_radius_m);
                CoreCollision2DShape static_shape = collider_shape(collider);
                CoreCollision2DManifold manifold = core_collision2d_manifold_zero();
                CoreRigid2DBody body_particle;
                CoreRigid2DBody body_static;
                CoreRigid2DSolverConfig config;
                CoreRigid2DSolverResult result;
                int contact_result;
                state->contact_diagnostics.candidate_count++;
                if (collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE) {
                    contact_result = core_collision2d_contact_circle_circle(
                        (int)particle_index + 1, (int)collider_index + 101,
                        core_collision2d_vec2(runtime->position_x_m, runtime->position_y_m),
                        world->particle_contact_radius_m,
                        core_collision2d_vec2(collider->center_x_m, collider->center_y_m),
                        collider->radius_m, &manifold);
                } else {
                    contact_result = core_collision2d_contact_box_box_axis_aligned(
                        (int)particle_index + 1, (int)collider_index + 101,
                        core_collision2d_vec2(runtime->position_x_m, runtime->position_y_m),
                        world->particle_contact_radius_m, world->particle_contact_radius_m,
                        core_collision2d_vec2(collider->center_x_m, collider->center_y_m),
                        collider->half_width_m, collider->half_height_m, &manifold);
                }
                if (contact_result < 0) return fail(diagnostics, collider->id, "shared contact generation failed");
                if (contact_result == 0) continue;
                if (!core_rigid2d_body_init_dynamic(&body_particle, (int)particle_index + 1,
                        proxy_shape, core_collision2d_vec2(runtime->position_x_m, runtime->position_y_m),
                        core_collision2d_vec2(runtime->velocity_x_m_per_s, runtime->velocity_y_m_per_s),
                        particle->mass_kg, core_rigid2d_material(collider->restitution, collider->friction)) ||
                    !core_rigid2d_body_init_static(&body_static, (int)collider_index + 101,
                        static_shape, core_collision2d_vec2(collider->center_x_m, collider->center_y_m), 0.0,
                        core_rigid2d_material(collider->restitution, collider->friction))) {
                    return fail(diagnostics, collider->id, "shared rigid body initialization failed");
                }
                config = core_rigid2d_solver_config_default();
                config.restitution = collider->restitution;
                config.positional_correction_percent = 1.0;
                config.enable_friction = true;
                config.friction_coefficient = collider->friction;
                bool response_ok;
                if(world->contact_materials.version) {
                    const ConnectedMechanicsContactBindings *bindings=&world->contact_materials;
                    response_ok=connected_mechanics_sim_particle_response_material(world->friction_policy,
                        bindings->nodes[particle_index],bindings->static_colliders[collider_index],bindings->pairs,bindings->pair_count,
                        CONNECTED_MECHANICS_CONTACT_COLLIDER_FALLBACK,&body_particle,&body_static,&manifold,
                        config,scratch->dt_seconds,&result,&state->contact_diagnostics.material);
                    if(response_ok)state->contact_diagnostics.material_resolved=true;
                } else response_ok=connected_mechanics_sim_particle_response(world->friction_policy,&body_particle,&body_static,&manifold,
                    config,scratch->dt_seconds,&result);
                if(!response_ok)return fail(diagnostics,collider->id,"shared rigid contact solve failed");
                runtime->position_x_m = body_particle.position_m.x;
                runtime->position_y_m = body_particle.position_m.y;
                runtime->velocity_x_m_per_s = body_particle.velocity_mps.x;
                runtime->velocity_y_m_per_s = body_particle.velocity_mps.y;
                state->contact_diagnostics.contact_count++;
                if (result.impulse_applied) state->contact_diagnostics.impulse_count++;
                if (result.positional_correction_applied) state->contact_diagnostics.correction_count++;
                if (manifold.penetration_depth > state->contact_diagnostics.maximum_penetration_m)
                    state->contact_diagnostics.maximum_penetration_m = manifold.penetration_depth;
                if (result.normal_impulse_kg_mps > state->contact_diagnostics.maximum_impulse_kg_mps)
                    state->contact_diagnostics.maximum_impulse_kg_mps = result.normal_impulse_kg_mps;
                (void)snprintf(state->contact_diagnostics.collider_id,
                    sizeof(state->contact_diagnostics.collider_id), "%s", collider->id);
            }
        }
        for (size_t body_index = 0u; body_index < world->kinematic_body_count; ++body_index) {
            const ConnectedMechanicsDynamicKinematicBody *body = &world->kinematic_bodies[body_index];
            const ConnectedMechanicsRuntimeKinematicBodyState *body_state =
                &state->kinematic_bodies[body_index];
            for (particle_index = 0u; particle_index < world->particle_count; ++particle_index) {
                const ConnectedMechanicsWorldParticle *particle = &world->particles[particle_index];
                ConnectedMechanicsRuntimeNodeState *runtime = &state->particles[particle_index];
                CoreCollision2DManifold manifold = core_collision2d_manifold_zero();
                CoreRigid2DBody body_particle;
                CoreRigid2DBody body_kinematic;
                CoreRigid2DSolverConfig config;
                CoreRigid2DSolverResult result;
                int contact_result;
                if (particle->fixed || particle_is_attachment_held(world, particle_index)) continue;
                state->contact_diagnostics.candidate_count++;
                contact_result = core_collision2d_contact_circle_circle(
                    (int)particle_index + 1, (int)body_index + 1001,
                    core_collision2d_vec2(runtime->position_x_m, runtime->position_y_m),
                    world->particle_contact_radius_m,
                    core_collision2d_vec2(body_state->position_x_m, body_state->position_y_m),
                    body->radius_m, &manifold);
                if (contact_result < 0) return fail(diagnostics, body->id, "shared kinematic contact generation failed");
                if (contact_result == 0) continue;
                if (!core_rigid2d_body_init_dynamic(&body_particle, (int)particle_index + 1,
                        core_collision2d_shape_circle(world->particle_contact_radius_m),
                        core_collision2d_vec2(runtime->position_x_m, runtime->position_y_m),
                        core_collision2d_vec2(runtime->velocity_x_m_per_s, runtime->velocity_y_m_per_s),
                        particle->mass_kg, core_rigid2d_material(body->restitution, body->friction)) ||
                    !core_rigid2d_body_init_static(&body_kinematic, (int)body_index + 1001,
                        core_collision2d_shape_circle(body->radius_m),
                        core_collision2d_vec2(body_state->position_x_m, body_state->position_y_m), 0.0,
                        core_rigid2d_material(body->restitution, body->friction))) {
                    return fail(diagnostics, body->id, "shared kinematic rigid body initialization failed");
                }
                body_kinematic.velocity_mps = core_collision2d_vec2(
                    body_state->velocity_x_m_per_s, body_state->velocity_y_m_per_s);
                config = core_rigid2d_solver_config_default();
                config.restitution = body->restitution;
                config.positional_correction_percent = 1.0;
                config.enable_friction = true;
                config.friction_coefficient = body->friction;
                bool response_ok;
                if(world->contact_materials.version) {
                    const ConnectedMechanicsContactBindings *bindings=&world->contact_materials;
                    response_ok=connected_mechanics_sim_particle_response_material(world->friction_policy,
                        bindings->nodes[particle_index],bindings->kinematic_bodies[body_index],bindings->pairs,bindings->pair_count,
                        CONNECTED_MECHANICS_CONTACT_COLLIDER_FALLBACK,&body_particle,&body_kinematic,&manifold,
                        config,scratch->dt_seconds,&result,&state->contact_diagnostics.material);
                    if(response_ok)state->contact_diagnostics.material_resolved=true;
                } else response_ok=connected_mechanics_sim_particle_response(world->friction_policy,&body_particle,&body_kinematic,&manifold,
                    config,scratch->dt_seconds,&result);
                if(!response_ok)return fail(diagnostics,body->id,"shared kinematic rigid contact solve failed");
                runtime->position_x_m = body_particle.position_m.x;
                runtime->position_y_m = body_particle.position_m.y;
                runtime->velocity_x_m_per_s = body_particle.velocity_mps.x;
                runtime->velocity_y_m_per_s = body_particle.velocity_mps.y;
                state->contact_diagnostics.contact_count++;
                if (result.impulse_applied) state->contact_diagnostics.impulse_count++;
                if (result.positional_correction_applied) state->contact_diagnostics.correction_count++;
                if (manifold.penetration_depth > state->contact_diagnostics.maximum_penetration_m)
                    state->contact_diagnostics.maximum_penetration_m = manifold.penetration_depth;
                if (result.normal_impulse_kg_mps > state->contact_diagnostics.maximum_impulse_kg_mps)
                    state->contact_diagnostics.maximum_impulse_kg_mps = result.normal_impulse_kg_mps;
                (void)snprintf(state->contact_diagnostics.collider_id,
                    sizeof(state->contact_diagnostics.collider_id), "%s", body->id);
            }
        }
    }
    return true;
}
