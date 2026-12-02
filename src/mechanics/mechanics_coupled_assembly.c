#include "coupled_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>
bool ci_source_matches(const ConnectedMechanicsCompiledWorld *w,
                       const ConnectedMechanicsMixedScene2D *scene) {
    ConnectedMechanicsDynamicAssembly a;
    ConnectedMechanicsCompiledWorld candidate;
    ConnectedMechanicsWorldDiagnostics d;
    if (!connected_mechanics_sim_scene2d_compile(&scene->deformable, &a))
        return false;
    a.contact_materials = scene->contact_materials;
    return connected_mechanics_sim_world_compile(&a, &candidate, &d) &&
           memcmp(&candidate, w, sizeof(candidate)) == 0;
}
static CiV point(const ConnectedMechanicsWorldState *s, size_t i) {
    return (CiV){s->particles[i].position_x_m, s->particles[i].position_y_m};
}
static void node_gradient(CiSystem *s, double *j, size_t i, double x, double y) {
    for (unsigned a = 0; a < 2; ++a)
        if (s->node[i][a] != SIZE_MAX)
            j[s->node[i][a]] += a ? y : x;
}
static void body_gradient(CiSystem *s, double *j, size_t i, double x, double y, double angle) {
    double v[3] = {x, y, angle};
    for (unsigned a = 0; a < 3; ++a)
        if (s->body[i][a] != SIZE_MAX)
            j[s->body[i][a]] += v[a];
}
bool ci_map(const ConnectedMechanicsCompiledWorld *w, const ConnectedMechanicsMixedScene2D *scene,
            const ConnectedMechanicsWorldState *p, const ConnectedMechanicsRigidWorldState *r,
            CiSystem *s) {
    for (size_t i = 0; i < w->particle_count; ++i)
        s->node_start[i] = point(p, i);
    for (size_t i = 0; i < scene->rigid.body_count; ++i) {
        s->body_start[i] = r->bodies[i].position_m;
        s->body_angle_start[i] = r->bodies[i].angle_rad;
    }
    s->n = 0;
    for (size_t i = 0; i < 16; ++i)
        for (unsigned a = 0; a < 2; ++a)
            s->node[i][a] = SIZE_MAX;
    for (size_t i = 0; i < 8; ++i)
        for (unsigned a = 0; a < 3; ++a)
            s->body[i][a] = SIZE_MAX;
    for (size_t i = 0; i < w->particle_count; ++i) {
        bool fixed = w->particles[i].fixed;
        if (fixed)
            continue;
        double q[2] = {p->particles[i].position_x_m, p->particles[i].position_y_m},
               v[2] = {p->particles[i].velocity_x_m_per_s, p->particles[i].velocity_y_m_per_s};
        for (unsigned a = 0; a < 2; ++a) {
            if (s->n >= CI_DOF)
                return false;
            size_t d = s->n++;
            s->node[i][a] = d;
            s->mass[d] = w->particles[i].mass_kg;
            s->q0[d] = q[a];
            s->v0[d] = s->guess[d] = v[a];
            s->force[d] =
                w->particles[i].mass_kg * (a ? w->gravity_y_m_per_s2 : w->gravity_x_m_per_s2) +
                (a ? w->particles[i].external_force_y_n : w->particles[i].external_force_x_n);
        }
    }
    for (size_t i = 0; i < scene->rigid.body_count; ++i) {
        const CoreRigid2DBody *b = &r->bodies[i];
        if (b->is_static)
            continue;
        double q[3] = {b->position_m.x, b->position_m.y, b->angle_rad},
               v[3] = {b->velocity_mps.x, b->velocity_mps.y, b->angular_velocity_radps};
        for (unsigned a = 0; a < 3; ++a) {
            if (a == 2 && b->inverse_inertia == 0)
                continue;
            if (s->n >= CI_DOF)
                return false;
            size_t d = s->n++;
            s->body[i][a] = d;
            s->mass[d] = a == 2 ? b->inertia_kg_m2 : b->mass_kg;
            s->q0[d] = q[a];
            s->v0[d] = s->guess[d] = v[a];
            const ConnectedMechanicsRigidBodyDefinition *auth = &scene->rigid.bodies[i];
            s->force[d] = a == 2 ? auth->torque_nm
                                 : b->mass_kg * (a ? scene->rigid.gravity_y_m_per_s2
                                                   : scene->rigid.gravity_x_m_per_s2) +
                                       (a ? auth->force_y_n : auth->force_x_n);
        }
    }
    double scale = 1;
    for (size_t i = 0; i < s->n; ++i)
        scale = fmax(scale, fabs(s->q0[i]));
    s->velocity_tolerance = CI_CONTACT_TOL + 64 * DBL_EPSILON * scale / s->h;
    return true;
}
static bool append(CiSystem *s, const double *j, double value, double compliance, double damping,
                   uint32_t kind, uint32_t index, uint32_t axis) {
    if (!isfinite(value) || !isfinite(compliance) || compliance < 0 || !isfinite(damping) ||
        damping < 0)
        return false;
    if (compliance == 0) {
        if (s->rows >= CI_ROWS)
            return false;
        CiRow *a = &s->row[s->rows++];
        memset(a, 0, sizeof(*a));
        memcpy(a->j, j, sizeof(a->j));
        a->geometric_residual = value;
        /* Do not demand a nonzero velocity to repair a sub-ulp geometric
         * equality. Positions remain untouched, and raw residual is reported. */
        double scale = 1;
        for (size_t i = 0; i < s->n; ++i)
            scale = fmax(scale, fabs(s->q0[i]));
        double bias_value = fabs(value) <= 64 * DBL_EPSILON * scale ? 0 : value;
        a->bias = bias_value / s->h - ci_dot(j, s->guess, s->n);
        a->exact = true;
        a->kind = kind;
        a->index = index;
        a->axis = axis;
    } else {
        if (s->terms >= CI_TERMS)
            return false;
        CiTerm *a = &s->term[s->terms++];
        memcpy(a->j, j, sizeof(a->j));
        a->value = value;
        a->compliance = compliance;
        a->damping = damping;
        a->kind = kind;
        a->index = index;
        a->axis = axis;
        s->elastic += .5 * value * value / compliance;
    }
    return true;
}
bool ci_terms(const ConnectedMechanicsCompiledWorld *w, const ConnectedMechanicsMixedScene2D *scene,
              const ConnectedMechanicsWorldState *p, const ConnectedMechanicsRigidWorldState *r,
              CiSystem *s) {
    s->terms = s->rows = 0;
    s->elastic = s->gravity = 0;
    for (size_t i = 0; i < w->particle_count; ++i) {
        CiV q = point(p, i);
        s->gravity -=
            w->particles[i].mass_kg * (w->gravity_x_m_per_s2 * q.x + w->gravity_y_m_per_s2 * q.y);
        double drag = w->linear_damping_n_s_per_m + w->particles[i].mass_kg * w->mass_decay_per_s;
        if (drag > 0)
            for (unsigned a = 0; a < 2; ++a) {
                double j[CI_DOF] = {0};
                node_gradient(s, j, i, a ? 0 : 1, a ? 1 : 0);
                if (!append(s, j, 0, 1e300, drag, 3, (uint32_t)i, a))
                    return false;
            }
    }
    for (size_t i = 0; i < scene->rigid.body_count; ++i)
        if (!r->bodies[i].is_static)
            s->gravity -= r->bodies[i].mass_kg *
                          (scene->rigid.gravity_x_m_per_s2 * r->bodies[i].position_m.x +
                           scene->rigid.gravity_y_m_per_s2 * r->bodies[i].position_m.y);
    for (size_t i = 0; i < w->constraint_count; ++i) {
        const ConnectedMechanicsWorldConstraint *c = &w->constraints[i];
        size_t ia = c->particle_a_index, ib = c->particle_b_index, ic = c->particle_c_index;
        CiV a = point(p, ia);
        double j[CI_DOF] = {0}, value = 0;
        if (c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT) {
            node_gradient(s, j, ia, 1, 0);
            if (!append(s, j, a.x - c->target_x_m, c->compliance_m_per_n, 0, 0, (uint32_t)i, 0))
                return false;
            memset(j, 0, sizeof(j));
            node_gradient(s, j, ia, 0, 1);
            if (!append(s, j, a.y - c->target_y_m, c->compliance_m_per_n, 0, 0, (uint32_t)i, 1))
                return false;
            continue;
        }
        CiV b = point(p, ib);
        double ux = b.x - a.x, uy = b.y - a.y;
        if (c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE ||
            c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION) {
            double length = hypot(ux, uy);
            if (length < 1e-12)
                return false;
            value = length - c->rest_length_m;
            if (c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION && value <= 0)
                continue;
            node_gradient(s, j, ia, -ux / length, -uy / length);
            node_gradient(s, j, ib, ux / length, uy / length);
        } else {
            CiV d = point(p, ic);
            if (c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA) {
                double area = .5 * (ux * (d.y - a.y) - uy * (d.x - a.x));
                if (area * c->rest_area_m2 <= 0)
                    return false;
                value = area - c->rest_area_m2;
                node_gradient(s, j, ia, .5 * (b.y - d.y), .5 * (d.x - b.x));
                node_gradient(s, j, ib, .5 * (d.y - a.y), .5 * (a.x - d.x));
                node_gradient(s, j, ic, .5 * (a.y - b.y), .5 * (b.x - a.x));
            } else if (c->kind == CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) {
                double vx = d.x - b.x, vy = d.y - b.y, u2 = ux * ux + uy * uy,
                       v2 = vx * vx + vy * vy;
                if (u2 < 1e-18 || v2 < 1e-18)
                    return false;
                value = remainder(atan2(ux * vy - uy * vx, ux * vx + uy * vy) - c->rest_angle_rad,
                                  6.283185307179586);
                double ax = -uy / u2, ay = ux / u2, cx = -vy / v2, cy = vx / v2;
                node_gradient(s, j, ia, ax, ay);
                node_gradient(s, j, ib, -ax - cx, -ay - cy);
                node_gradient(s, j, ic, cx, cy);
            } else
                return false;
        }
        if (!append(s, j, value, c->compliance_m_per_n, 0, 0, (uint32_t)i, 0))
            return false;
    }
    for (size_t i = 0; i < w->connection_count; ++i) {
        const ConnectedMechanicsWorldConnection *c = &w->connections[i];
        CiV a = point(p, c->particle_a_index), b = point(p, c->particle_b_index);
        double dx = b.x - a.x, dy = b.y - a.y, length = hypot(dx, dy);
        if (length < 1e-12 ||
            (c->extension_limit_m > 0 && fabs(length - c->rest_length_m) > c->extension_limit_m))
            return false;
        double j[CI_DOF] = {0};
        node_gradient(s, j, c->particle_a_index, -dx / length, -dy / length);
        node_gradient(s, j, c->particle_b_index, dx / length, dy / length);
        if (!append(s, j, length - c->rest_length_m, 1 / c->stiffness_n_per_m, c->damping_n_s_per_m,
                    1, (uint32_t)i, 0))
            return false;
    }
    for (size_t i = 0; i < scene->coupling_count; ++i) {
        const ConnectedMechanicsCoupling *c = &scene->couplings[i];
        const CoreRigid2DBody *b = &r->bodies[c->body_index];
        CiV offset = core_collision2d_rotate((CiV){c->local_x_m, c->local_y_m}, b->angle_rad),
            a = point(p, c->particle_index);
        for (unsigned axis = 0; axis < 2; ++axis) {
            double j[CI_DOF] = {0};
            node_gradient(s, j, c->particle_index, axis ? 0 : 1, axis ? 1 : 0);
            body_gradient(s, j, c->body_index, axis ? 0 : -1, axis ? -1 : 0,
                          axis ? -offset.x : offset.y);
            double value =
                axis ? a.y - b->position_m.y - offset.y : a.x - b->position_m.x - offset.x;
            if (!append(s, j, value, c->compliance_m_per_n, 0, 2, (uint32_t)i, axis))
                return false;
        }
    }
    return true;
}
void ci_positions(const CiSystem *s, const ConnectedMechanicsWorldState *p,
                  const ConnectedMechanicsRigidWorldState *r, ConnectedMechanicsWorldState *out,
                  ConnectedMechanicsRigidWorldState *body, const double *v) {
    *out = *p;
    *body = *r;
    for (size_t i = 0; i < 16; ++i)
        for (unsigned a = 0; a < 2; ++a) {
            size_t d = s->node[i][a];
            if (d == SIZE_MAX)
                continue;
            if (a) {
                out->particles[i].position_y_m = s->q0[d] + s->h * v[d];
                out->particles[i].velocity_y_m_per_s = v[d];
            } else {
                out->particles[i].position_x_m = s->q0[d] + s->h * v[d];
                out->particles[i].velocity_x_m_per_s = v[d];
            }
        }
    for (size_t i = 0; i < 8; ++i)
        for (unsigned a = 0; a < 3; ++a) {
            size_t d = s->body[i][a];
            if (d == SIZE_MAX)
                continue;
            CoreRigid2DBody *b = &body->bodies[i];
            if (a == 2) {
                b->angle_rad = s->q0[d] + s->h * v[d];
                b->angular_velocity_radps = v[d];
            } else if (a) {
                b->position_m.y = s->q0[d] + s->h * v[d];
                b->velocity_mps.y = v[d];
            } else {
                b->position_m.x = s->q0[d] + s->h * v[d];
                b->velocity_mps.x = v[d];
            }
        }
}
