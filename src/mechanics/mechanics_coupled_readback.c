#include "coupled_internal.h"
#include <math.h>
bool ci_body_reactions(const ConnectedMechanicsMixedScene2D *scene,
                       const ConnectedMechanicsRigidWorldState *r, const CiSystem *s,
                       CmsCoupledReport *out) {
    out->body_count = scene->rigid.body_count;
    for (size_t b = 0; b < out->body_count; ++b) {
        CmsCoupledBodyReaction *v = &out->bodies[b];
        v->index = (uint32_t)b;
        v->dynamic = !r->bodies[b].is_static;
        double reaction[3] = {0};
        if (v->dynamic) {
            for (unsigned a = 0; a < 3; ++a) {
                size_t d = s->body[b][a];
                if (d != SIZE_MAX)
                    reaction[a] = s->mass[d] * (s->v[d] - s->v0[d]) - s->h * s->force[d];
            }
        } else {
            for (size_t i = 0; i < s->rows; ++i) {
                const CiRow *row = &s->row[i];
                if (row->exact)
                    continue;
                const CmsCoupledContactRecord *c = &row->record;
                double sign = c->body_a == b ? -1 : c->kind == 2 && c->body_b == b ? 1 : 0;
                if (sign == 0)
                    continue;
                double tx = -c->normal_y, ty = c->normal_x,
                       fx = sign * (row->normal * c->normal_x + row->tangent * tx),
                       fy = sign * (row->normal * c->normal_y + row->tangent * ty);
                reaction[0] += fx;
                reaction[1] += fy;
                reaction[2] += (c->point_x_m - r->bodies[b].position_m.x) * fy -
                               (c->point_y_m - r->bodies[b].position_m.y) * fx;
            }
            for (size_t i = 0; i < out->reaction_count; ++i) {
                const CmsCoupledReaction *a = &out->reactions[i];
                if (a->kind != 2 || a->index >= scene->coupling_count ||
                    scene->couplings[a->index].body_index != b)
                    continue;
                const ConnectedMechanicsCoupling *c = &scene->couplings[a->index];
                CiV offset = core_collision2d_rotate((CiV){c->local_x_m, c->local_y_m},
                                                     r->bodies[b].angle_rad);
                double fx = a->axis ? 0 : -a->impulse, fy = a->axis ? -a->impulse : 0;
                reaction[0] += fx;
                reaction[1] += fy;
                reaction[2] += offset.x * fy - offset.y * fx;
            }
        }
        for (unsigned a = 0; a < 3; ++a)
            if (!isfinite(reaction[a]))
                return false;
        v->impulse_x_ns += reaction[0];
        v->impulse_y_ns += reaction[1];
        v->angular_impulse_nms += reaction[2];
    }
    return true;
}
