#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#include "coupled_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static double kinetic(const CiSystem *s, const double *v) {
    double e = 0;
    for (size_t i = 0; i < s->n; ++i)
        e += .5 * s->mass[i] * v[i] * v[i];
    return e;
}
static bool same(const CmsCoupledContactRecord *a, const CmsCoupledContactRecord *b, bool feature) {
    return a->kind == b->kind && a->node_a == b->node_a && a->node_b == b->node_b &&
           a->body_a == b->body_a && a->body_b == b->body_b &&
           a->static_collider_index == b->static_collider_index && a->surface_a == b->surface_a &&
           a->surface_b == b->surface_b && (!feature || a->feature == b->feature);
}
static bool records(CiSystem *s, CmsCoupledReport *out) {
    out->reaction_count = 0;
    for (size_t i = 0; i < s->rows; ++i) {
        CiRow *a = &s->row[i];
        if (a->exact) {
            out->constraint_work_j += a->normal * ci_dot(a->j, s->v, s->n);
            if (out->reaction_count >= CMS_COUPLED_REACTION_CAPACITY)
                return false;
            out->reactions[out->reaction_count++] =
                (CmsCoupledReaction){a->kind, a->index, a->axis, a->geometric_residual, a->normal};
            continue;
        }
        out->contact_hits++;
        CmsCoupledContactRecord c = a->record;
        c.normal_velocity_mps = ci_dot(a->j, s->v, s->n);
        c.tangent_velocity_mps = ci_dot(a->t, s->v, s->n) + a->tangent_bias;
        c.normal_impulse_ns = a->normal;
        c.tangent_impulse_ns = a->tangent;
        c.sliding = a->mu > 0 && fabs(c.tangent_velocity_mps) > 1e-8;
        size_t j = 0;
        for (; j < out->contact_count; ++j)
            if (same(&out->contacts[j], &c, true))
                break;
        if (j == out->contact_count) {
            if (j >= CMS_COUPLED_CONTACT_CAPACITY)
                return false;
            out->contact_count++;
        } else {
            c.normal_impulse_ns += out->contacts[j].normal_impulse_ns;
            c.tangent_impulse_ns += out->contacts[j].tangent_impulse_ns;
        }
        out->contacts[j] = c;
        out->maximum_depth_m = fmax(out->maximum_depth_m, fmax(0, -c.separation_m));
        out->contact_work_j += a->normal * c.normal_velocity_mps +
                               a->tangent * (c.tangent_velocity_mps - a->tangent_bias);
    }
    for (size_t i = 0; i < s->terms; ++i) {
        CiTerm *a = &s->term[i];
        if (a->kind == 3)
            continue;
        if (out->reaction_count >= CMS_COUPLED_REACTION_CAPACITY)
            return false;
        out->reactions[out->reaction_count++] = (CmsCoupledReaction){
            a->kind, a->index, a->axis, a->value,
            -s->h * (a->value / a->compliance + a->damping * ci_dot(a->j, s->v, s->n))};
    }
    return true;
}
bool cms_coupled_step_bounded(const ConnectedMechanicsMixedScene2D *scene,
                              const ConnectedMechanicsCompiledWorld *w,
                              ConnectedMechanicsWorldState *state,
                              ConnectedMechanicsWorldScratch *scratch,
                              ConnectedMechanicsDynamicRuntime *published,
                              ConnectedMechanicsRigidWorldState *rigid, double dt,
                              uint64_t work_limit, CmsCoupledReport *attempt) {
    CmsCoupledReport previous = rigid ? rigid->mixed_contact.coupled : (CmsCoupledReport){0};
    CmsCoupledReport report = {0};
    report.code = CMS_COUPLED_INVALID;
    if (attempt)
        *attempt = report;
    if (!scene || scene->version != 6 || !w || !state || !scratch || !published || !rigid ||
        !isfinite(dt) || dt <= 0 || dt > .1 || work_limit > CI_WORK_LIMIT || !w->compiled ||
        !state->initialized || !rigid->initialized ||
        !connected_mechanics_sim_mixed_scene2d_validate(scene) ||
        !connected_mechanics_sim_contact_bindings_equal(&scene->contact_materials,
                                                        &w->contact_materials) ||
        w->wind_amplitude_n != 0 || !ci_source_matches(w, scene))
        return false;
    report.source_digest = connected_mechanics_sim_mixed_scene2d_digest(scene);
    report.start_time_s = state->measurements.simulation_time_s;
    report.dt_s = dt;
    double required =
        connected_mechanics_sim_mixed_contact_required_microsteps(scene, w, state, rigid, dt);
    if (!isfinite(required) || required > 32) {
        report.code = CMS_COUPLED_CAPACITY;
        if (attempt)
            *attempt = report;
        return false;
    }
    uint32_t steps = (uint32_t)fmax(4, required);
    report.microsteps = steps;
    if (!work_limit) {
        report.code = CMS_COUPLED_CAPACITY;
        if (attempt)
            *attempt = report;
        return false;
    }
    CiSystem *s = calloc(1, sizeof(*s));
    if (!s) {
        report.code = CMS_COUPLED_CAPACITY;
        if (attempt)
            *attempt = report;
        return false;
    }
    s->work_limit = work_limit;
    ConnectedMechanicsWorldState p = *state;
    ConnectedMechanicsRigidWorldState r = *rigid;
    ConnectedMechanicsWorldScratch x = *scratch;
    ConnectedMechanicsDynamicRuntime out = *published;
    ConnectedMechanicsWorldDiagnostics d;
    memset(&r.mixed_contact, 0, sizeof(r.mixed_contact));
    bool ok = true;
    double initial_energy = 0;
    for (uint32_t micro = 0; micro < steps && ok; ++micro) {
        s->h = dt / steps;
        s->report.work = report.work;
        if (!ci_map(w, scene, &p, &r, s) || !ci_terms(w, scene, &p, &r, s)) {
            report.code = CMS_COUPLED_GEOMETRY;
            ok = false;
            break;
        }
        double gravity0 = s->gravity;
        double energy0 = kinetic(s, s->v0) + s->elastic + s->gravity;
        if (micro == 0)
            initial_energy = energy0;
        ConnectedMechanicsWorldState next = p;
        ConnectedMechanicsRigidWorldState nr = r;
        bool converged = false;
        for (unsigned iteration = 0; iteration < 20; ++iteration) {
            report.nonlinear_iterations++;
            ci_positions(s, &p, &r, &next, &nr, s->guess);
            if (!ci_terms(w, scene, &next, &nr, s) || !ci_contacts(w, scene, &next, &nr, s)) {
                report.code = CMS_COUPLED_GEOMETRY;
                break;
            }
            report.factorization_count++;
            bool linear_ok = ci_solve(s);
            report.direct_contact_factorizations += s->report.direct_contact_factorizations;
            /* A nearly converged linear contact problem may have an active
             * set inconsistent with its current nonlinear geometry. Refine
             * that geometry within the existing outer budget; it must still
             * pass the full contact residual before any state is accepted. */
            if (!linear_ok &&
                (s->report.code != CMS_COUPLED_CONTACT || s->report.work > s->work_limit ||
                 !isfinite(s->report.contact_residual_mps) ||
                 s->report.contact_residual_mps > 16 * s->velocity_tolerance)) {
                report.work = s->report.work;
                report.contact_residual_mps = s->report.contact_residual_mps;
                report.contact_sweeps += s->report.contact_sweeps;
                report.code = s->report.code;
                break;
            }
            double error = 0;
            for (size_t i = 0; i < s->n; ++i) {
                if (!isfinite(s->v[i])) {
                    error = INFINITY;
                    break;
                }
                error = fmax(error, fabs(s->v[i] - s->guess[i]));
            }
            report.nonlinear_velocity_change_mps = error;
            report.contact_residual_mps = s->report.contact_residual_mps;
            report.contact_sweeps += s->report.contact_sweeps;
            s->report.contact_sweeps = 0;
            report.work = s->report.work;
            if (linear_ok && error <= 2 * s->velocity_tolerance) {
                if (!ci_reactions(s)) {
                    report.code = CMS_COUPLED_CONVERGENCE;
                    break;
                }
                converged = true;
                break;
            }
            memcpy(s->guess, s->v, sizeof(s->guess));
        }
        if (!converged) {
            if (report.code == CMS_COUPLED_INVALID)
                report.code = CMS_COUPLED_CONVERGENCE;
            ok = false;
            break;
        }
        ci_positions(s, &p, &r, &next, &nr, s->v);
        report.force_residual_ns = fmax(report.force_residual_ns, s->report.force_residual_ns);
        report.contact_residual_mps =
            fmax(report.contact_residual_mps, s->report.contact_residual_mps);
        double work = 0, damping = 0;
        for (size_t i = 0; i < s->n; ++i)
            work += s->h * s->force[i] * s->v[i];
        for (size_t i = 0; i < s->terms; ++i) {
            double speed = ci_dot(s->term[i].j, s->v, s->n);
            damping += s->h * s->term[i].damping * speed * speed;
        }
        double contact_before = report.contact_work_j, exact_before = report.constraint_work_j;
        report.reaction_interval_s = s->h;
        if (!records(s, &report) || !ci_body_reactions(scene, &nr, s, &report)) {
            report.code = CMS_COUPLED_CAPACITY;
            ok = false;
            break;
        }
        /* Reevaluate true endpoint energy; frozen quadratic metric alone is
         * never an acceptance certificate for nonlinear constitutive terms. */
        if (!ci_terms(w, scene, &next, &nr, s)) {
            report.code = CMS_COUPLED_GEOMETRY;
            ok = false;
            break;
        }
        double energy1 = kinetic(s, s->v) + s->elastic + s->gravity,
               external = work + s->gravity - gravity0;
        if (!isfinite(energy1) || energy1 - energy0 - external + damping -
                                          (report.contact_work_j - contact_before) -
                                          (report.constraint_work_j - exact_before) >
                                      1e-7 + 1e-9 * fmax(fabs(energy0), fabs(energy1))) {
            report.code = CMS_COUPLED_CONVERGENCE;
            ok = false;
            break;
        }
        report.kinetic_j = kinetic(s, s->v);
        report.elastic_j = s->elastic;
        report.gravity_j = s->gravity;
        report.external_work_j += external;
        report.damping_loss_j += damping;
        report.energy_change_j = energy1 - initial_energy;
        report.integration_defect_j = report.energy_change_j - report.external_work_j +
                                      report.damping_loss_j - report.contact_work_j -
                                      report.constraint_work_j;
        /* Reuse connection measurement on the endpoint candidate. Its forces
         * are diagnostic scratch only: no second integration or projection. */
        if (!connected_mechanics_sim_world_accumulate_forces(w, &next, s->h, &x, &d) ||
            !connected_mechanics_sim_world_evaluate_connections(w, &next, &x, &d)) {
            report.code = CMS_COUPLED_GEOMETRY;
            ok = false;
            break;
        }
        memset(&next.constraint_diagnostics, 0, sizeof(next.constraint_diagnostics));
        for (size_t i = 0; i < w->constraint_count; ++i)
            next.constraints[i] = (ConnectedMechanicsWorldConstraintState){0};
        for (size_t i = 0; i < report.reaction_count; ++i) {
            const CmsCoupledReaction *a = &report.reactions[i];
            if (a->kind != 0 || a->index >= w->constraint_count)
                continue;
            ConnectedMechanicsWorldConstraintState *k = &next.constraints[a->index];
            k->solved = true;
            k->residual_m = fmax(k->residual_m, fabs(a->residual));
            if (a->axis)
                k->pin_lambda_y = a->impulse * s->h;
            else
                k->lambda = a->impulse * s->h;
        }
        next.contact_diagnostics.contact_count = report.contact_count;
        next.contact_diagnostics.maximum_penetration_m = report.maximum_depth_m;
        next.measurements.simulation_time_s += s->h;
        x.dt_seconds = s->h;
        x.stage = CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED;
        if (!connected_mechanics_sim_world_measure(w, &next, &x, &d) ||
            !connected_mechanics_sim_world_publish(w, &next, &x, &out, &d)) {
            report.code = CMS_COUPLED_GEOMETRY;
            ok = false;
            break;
        }
        p = next;
        r = nr;
    }
    if (ok) {
        for (size_t i = 0; i < report.contact_count; ++i) {
            bool first = true;
            for (size_t j = 0; j < i; ++j)
                if (same(&report.contacts[i], &report.contacts[j], false))
                    first = false;
            if (first)
                report.unique_pairs++;
            CmsCoupledContactRecord *c = &report.contacts[i];
            r.mixed_contact.normal_impulse_kg_mps += c->normal_impulse_ns;
            r.mixed_contact.friction_impulse_kg_mps += fabs(c->tangent_impulse_ns);
            if (c->kind == 0)
                r.mixed_contact.edge_contacts++;
            else if (c->kind == 1)
                r.mixed_contact.point_contacts++;
            else
                r.mixed_contact.rigid_contacts++;
            if (c->friction > 0) {
                r.mixed_contact.friction_contacts++;
                if (!c->sliding)
                    r.mixed_contact.sticking_contacts++;
            }
        }
        for (size_t i = 0; i < scene->rigid.body_count; ++i)
            if (!core_rigid2d_body_validate(&r.bodies[i]))
                ok = false;
    }
    if (ok) {
        bool continued = previous.accepted && previous.source_digest == report.source_digest &&
                         fabs(previous.start_time_s + previous.dt_s - report.start_time_s) <= 1e-10;
        report.initial_energy_j = continued ? previous.initial_energy_j : initial_energy;
        report.cumulative_external_work_j =
            (continued ? previous.cumulative_external_work_j : 0) + report.external_work_j;
        report.cumulative_damping_loss_j =
            (continued ? previous.cumulative_damping_loss_j : 0) + report.damping_loss_j;
        report.cumulative_contact_work_j =
            (continued ? previous.cumulative_contact_work_j : 0) + report.contact_work_j;
        report.cumulative_constraint_work_j =
            (continued ? previous.cumulative_constraint_work_j : 0) + report.constraint_work_j;
        report.cumulative_integration_defect_j =
            (continued ? previous.cumulative_integration_defect_j : 0) +
            report.integration_defect_j;
        for (size_t i = 0; i < w->particle_count; ++i) {
            r.mixed_contact.momentum_x_kg_mps +=
                w->particles[i].mass_kg * p.particles[i].velocity_x_m_per_s;
            r.mixed_contact.momentum_y_kg_mps +=
                w->particles[i].mass_kg * p.particles[i].velocity_y_m_per_s;
        }
        for (size_t i = 0; i < scene->rigid.body_count; ++i)
            if (!r.bodies[i].is_static) {
                r.mixed_contact.momentum_x_kg_mps +=
                    r.bodies[i].mass_kg * r.bodies[i].velocity_mps.x;
                r.mixed_contact.momentum_y_kg_mps +=
                    r.bodies[i].mass_kg * r.bodies[i].velocity_mps.y;
            }
        r.contact_count = r.mixed_contact.rigid_contacts;
        report.code = CMS_COUPLED_ACCEPTED;
        report.accepted = true;
        r.mixed_contact.microsteps = steps;
        r.mixed_contact.maximum_penetration_m = report.maximum_depth_m;
        r.mixed_contact.kinetic_energy_j = report.kinetic_j;
        r.mixed_contact.coupled = report;
        *state = p;
        *rigid = r;
        *scratch = x;
        *published = out;
    }
    if (!ok && s->rows) {
        size_t worst = 0;
        double score = -1;
        for (size_t i = 0; i < s->rows; ++i) {
            const CiRow *a = &s->row[i];
            double value =
                a->exact ? fabs(a->geometric_residual) : fmax(0, -a->record.separation_m);
            if (value > score) {
                score = value;
                worst = i;
            }
        }
        const CiRow *a = &s->row[worst];
        report.failed_feature_available = true;
        report.failed_feature_exact = a->exact;
        report.failed_kind = a->kind;
        report.failed_index = a->index;
        report.failed_axis = a->axis;
        report.failed_residual = a->exact ? a->geometric_residual : a->record.separation_m;
        report.failed_feature = a->record;
    }
    if (attempt)
        *attempt = report;
    free(s);
    return ok;
}

bool cms_coupled_step(const ConnectedMechanicsMixedScene2D *scene,
                      const ConnectedMechanicsCompiledWorld *w, ConnectedMechanicsWorldState *state,
                      ConnectedMechanicsWorldScratch *scratch,
                      ConnectedMechanicsDynamicRuntime *published,
                      ConnectedMechanicsRigidWorldState *rigid, double dt,
                      CmsCoupledReport *attempt) {
    return cms_coupled_step_bounded(scene, w, state, scratch, published, rigid, dt, CI_WORK_LIMIT,
                                    attempt);
}
