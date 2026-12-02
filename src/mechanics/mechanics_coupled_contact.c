#include "connected_mechanics_sim/mechanics/mechanics_contact_material.h"
#include "coupled_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>
static CiV add(CiV a, CiV b) { return core_collision2d_vec2_add(a, b); }
static CiV sub(CiV a, CiV b) { return core_collision2d_vec2_sub(a, b); }
static CiV mul(CiV a, double x) { return core_collision2d_vec2_scale(a, x); }
static double dot(CiV a, CiV b) { return core_collision2d_vec2_dot(a, b); }
static CiV pos(const ConnectedMechanicsWorldState *p, size_t i) {
    return (CiV){p->particles[i].position_x_m, p->particles[i].position_y_m};
}
static void body_row(CiSystem *s, double *j, size_t bi, const CoreRigid2DBody *b, CiV point,
                     CiV direction) {
    if (bi >= CONNECTED_MECHANICS_RIGID_BODY_CAPACITY)
        return;
    double v[3] = {direction.x, direction.y,
                   core_collision2d_vec2_cross(sub(point, b->position_m), direction)};
    for (unsigned a = 0; a < 3; ++a)
        if (s->body[bi][a] != SIZE_MAX)
            j[s->body[bi][a]] += v[a];
}
static CiV material_start(const CiSystem *s, size_t bi, const CoreRigid2DBody *b, CiV p) {
    if (bi >= 8)
        return p;
    return add(s->body_start[bi], core_collision2d_rotate(sub(p, b->position_m),
                                                          s->body_angle_start[bi] - b->angle_rad));
}
static bool row(CiSystem *s, uint32_t kind, size_t a, size_t b, size_t ba, size_t bb, uint64_t sa,
                uint64_t sb, double mu, CiV point, CiV normal, double depth, uint32_t feature,
                CiRow **out) {
    if (s->rows >= CI_ROWS)
        return false;
    size_t count = 0;
    for (size_t i = 0; i < s->rows; ++i)
        if (!s->row[i].exact)
            ++count;
    if (count >= CMS_COUPLED_CONTACT_CAPACITY)
        return false;
    CiRow *r = &s->row[s->rows++];
    memset(r, 0, sizeof(*r));
    r->mu = mu;
    r->kind = 4;
    r->record = (CmsCoupledContactRecord){.kind = kind,
                                          .feature = feature,
                                          .node_a = (uint32_t)a,
                                          .node_b = (uint32_t)b,
                                          .body_a = ba < 8 ? (uint32_t)ba : UINT32_MAX,
                                          .body_b = bb < 8 ? (uint32_t)bb : UINT32_MAX,
                                          .static_collider_index =
                                              ba >= 8 && ba != SIZE_MAX   ? (uint32_t)(ba - 8)
                                              : bb >= 8 && bb != SIZE_MAX ? (uint32_t)(bb - 8)
                                                                          : UINT32_MAX,
                                          .surface_a = sa,
                                          .surface_b = sb,
                                          .point_x_m = point.x,
                                          .point_y_m = point.y,
                                          .normal_x = normal.x,
                                          .normal_y = normal.y,
                                          .separation_m = -depth,
                                          .friction = mu};
    *out = r;
    return true;
}
static bool excluded(const ConnectedMechanicsMixedScene2D *scene, size_t a, size_t b, size_t body) {
    for (size_t i = 0; i < scene->coupling_count; ++i)
        if (scene->couplings[i].body_index == body &&
            (scene->couplings[i].particle_index == a || scene->couplings[i].particle_index == b))
            return true;
    return false;
}
static bool boundary(const ConnectedMechanicsCompiledWorld *w,
                     const ConnectedMechanicsMixedScene2D *scene,
                     const ConnectedMechanicsWorldState *p, CiSystem *s, size_t ia, size_t ib,
                     const CoreRigid2DBody *body, size_t bi, uint64_t surface) {
    if (bi < 8 && excluded(scene, ia, ib, bi))
        return true;
    CiV a = pos(p, ia), b = pos(p, ib);
    CoreCollision2DManifold m;
    double t;
    /* Query padding stabilizes zero-gap feature discovery only. Row bias
     * uses the unpadded physical gap, so separated features cannot support
     * a body before their actual gap closes. This is roundoff scaled. */
    double padding = 2 * s->h * s->velocity_tolerance +
                     64 * DBL_EPSILON * fmax(1, fmax(hypot(a.x, a.y), hypot(b.x, b.y)));
    if (!connected_mechanics_sim_boundary_contact(a, b, w->particle_contact_radius_m + padding,
                                                  body, &t, &m))
        return false;
    if (!m.contact_point_count)
        return true;
    m.penetration_depth -= padding;
    double mu = 0;
    ConnectedMechanicsResolvedContactMaterial material;
    uint64_t edge = scene->contact_materials.nodes[ia];
    if (!connected_mechanics_sim_contact_material_resolve(
            1, edge, surface, scene->contact_materials.pairs, scene->contact_materials.pair_count,
            (ConnectedMechanicsContactCoefficients){
                scene->contact_mode == 3 ? scene->edge_friction : 0, 0},
            CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK, 1, &material))
        return false;
    mu = material.coefficients.friction;
    CiV n = mul(m.normal_from_a_to_b, -1), tangent = (CiV){-n.y, n.x};
    double coordinates[2] = {t, t};
    unsigned count = 1;
    bool face = false;
    if (ia != ib && body->shape.kind == CORE_COLLISION2D_SHAPE_BOX) {
        CiV u = core_collision2d_rotate((CiV){1, 0}, body->angle_rad), v = (CiV){-u.y, u.x};
        if (fmax(fabs(dot(n, u)), fabs(dot(n, v))) > 1 - 1e-10) {
            /* A clipped face uses its box-face normal, not a nearly parallel
             * segment axis whose distant support corner magnifies roundoff. */
            n = fabs(dot(n, u)) > fabs(dot(n, v)) ? mul(u, copysign(1, dot(n, u)))
                                                  : mul(v, copysign(1, dot(n, v)));
            tangent = (CiV){-n.y, n.x};
            face = true;
            CiV centre = core_collision2d_transform_point(body->shape.offset, body->position_m,
                                                          body->angle_rad);
            double ax = dot(a, tangent), bx = dot(b, tangent), mid = dot(centre, tangent),
                   extent = body->shape.data.box.half_width * fabs(dot(u, tangent)) +
                            body->shape.data.box.half_height * fabs(dot(v, tangent));
            double lo = fmax(fmin(ax, bx), mid - extent), hi = fmin(fmax(ax, bx), mid + extent);
            if (hi - lo > 1e-9 && fabs(bx - ax) > 1e-12) {
                coordinates[0] = (lo - ax) / (bx - ax);
                coordinates[1] = (hi - ax) / (bx - ax);
                count = 2;
            }
        }
    }
    for (unsigned k = 0; k < count; ++k) {
        double coordinate = fmax(0, fmin(1, coordinates[k]));
        CiV centre = add(mul(a, 1 - coordinate), mul(b, coordinate)),
            point = add(centre, mul(n, -w->particle_contact_radius_m));
        CiRow *r;
        double depth = m.penetration_depth;
        if (face) {
            CiV u = core_collision2d_rotate((CiV){1, 0}, body->angle_rad), v = (CiV){-u.y, u.x},
                bc = core_collision2d_transform_point(body->shape.offset, body->position_m,
                                                      body->angle_rad);
            double support = dot(bc, n) + body->shape.data.box.half_width * fabs(dot(u, n)) +
                             body->shape.data.box.half_height * fabs(dot(v, n));
            depth = support - dot(point, n);
        }
        bool vertex = ia == ib || coordinate == 0 || coordinate == 1;
        size_t vertex_id = coordinate == 1 ? ib : ia;
        if (vertex) {
            bool duplicate = false;
            for (size_t z = 0; z < s->rows; ++z) {
                const CmsCoupledContactRecord *old = &s->row[z].record;
                if (s->row[z].exact)
                    continue;
                uint32_t collider = bi >= 8 && bi != SIZE_MAX ? (uint32_t)(bi - 8) : UINT32_MAX;
                if (old->kind == 1 && old->node_a == vertex_id &&
                    old->body_a == (bi < 8 ? (uint32_t)bi : UINT32_MAX) &&
                    old->static_collider_index == collider && old->surface_a == edge &&
                    old->surface_b == surface &&
                    old->normal_x * n.x + old->normal_y * n.y > 1 - 1e-12)
                    duplicate = true;
            }
            if (duplicate)
                continue;
        }
        if (!row(s, vertex ? 1u : 0u, vertex ? vertex_id : ia, vertex ? vertex_id : ib, bi,
                 SIZE_MAX, edge, surface, mu, point, n, depth, vertex ? 0 : k, &r))
            return false;
        CiV e = sub(b, a), offset = sub(point, centre);
        double length2 = dot(e, e);
        size_t ids[2] = {ia, ib};
        size_t incident = 0;
        double vertex_rotation = 0;
        if (vertex)
            for (size_t z = 0; z < scene->boundary_edge_count; ++z) {
                size_t na = scene->boundary_edges[z][0], nb = scene->boundary_edges[z][1];
                if (na != vertex_id && nb != vertex_id)
                    continue;
                size_t other = na == vertex_id ? nb : na;
                CiV old = sub(s->node_start[other], s->node_start[vertex_id]),
                    now = sub(pos(p, other), pos(p, vertex_id));
                if (dot(now, now) < 1e-20)
                    return false;
                vertex_rotation +=
                    remainder(atan2(now.y, now.x) - atan2(old.y, old.x), 6.283185307179586);
                incident++;
            }
        if (incident)
            vertex_rotation /= (double)incident;
        for (unsigned axis = 0; axis < 2; ++axis) {
            CiV direction = axis ? tangent : n;
            double moment =
                length2 > 1e-20 ? core_collision2d_vec2_cross(offset, direction) / length2 : 0;
            CiV couple = (CiV){-e.y * moment, e.x * moment};
            double *j = axis ? r->t : r->j;
            for (unsigned i = 0; i < (ia == ib ? 1u : 2u); ++i) {
                CiV g = mul(direction, ia == ib ? 1 : i ? coordinate : 1 - coordinate);
                if (!vertex)
                    g = add(g, mul(couple, i ? 1 : -1));
                for (unsigned aidx = 0; aidx < 2; ++aidx) {
                    size_t d = s->node[ids[i]][aidx];
                    if (d != SIZE_MAX)
                        j[d] += aidx ? g.y : g.x;
                }
            }
            /* A shared boundary vertex has one spin proxy, averaged over its
             * incident edges. Duplicate cap features must not prescribe
             * incompatible edge-specific tangential velocities. The torque
             * gradient still transfers the complete surface lever moment. */
            if (vertex && incident)
                for (size_t z = 0; z < scene->boundary_edge_count; ++z) {
                    size_t na = scene->boundary_edges[z][0], nb = scene->boundary_edges[z][1];
                    if (na != vertex_id && nb != vertex_id)
                        continue;
                    size_t other = na == vertex_id ? nb : na;
                    CiV ve = sub(pos(p, other), pos(p, vertex_id));
                    double coefficient = core_collision2d_vec2_cross(offset, direction) /
                                         (dot(ve, ve) * (double)incident);
                    CiV g = {-ve.y * coefficient, ve.x * coefficient};
                    for (unsigned ax = 0; ax < 2; ++ax) {
                        double v = ax ? g.y : g.x;
                        if (s->node[other][ax] != SIZE_MAX)
                            j[s->node[other][ax]] += v;
                        if (s->node[vertex_id][ax] != SIZE_MAX)
                            j[s->node[vertex_id][ax]] -= v;
                    }
                }
            body_row(s, j, bi, body, point, mul(direction, -1));
        }
        r->bias = -depth / s->h - ci_dot(r->j, s->guess, s->n);
        /* Coulomb slip is material displacement over this step. Endpoint
         * angular velocity alone is incompatible with exact finite-rotation
         * geometry (a chord is not the endpoint tangent). Linearize the same
         * discrete material motion used by the accepted positions. */
        CiV old_offset = offset;
        if (vertex && incident)
            old_offset = core_collision2d_rotate(offset, -vertex_rotation);
        else if (ia != ib) {
            CiV old_edge = sub(s->node_start[ib], s->node_start[ia]);
            double rotation = atan2(old_edge.y, old_edge.x) - atan2(e.y, e.x);
            old_offset = core_collision2d_rotate(offset, rotation);
        }
        CiV old_node =
            add(add(mul(s->node_start[ia], 1 - coordinate), mul(s->node_start[ib], coordinate)),
                old_offset);
        double slip = dot(sub(material_start(s, bi, body, point), old_node), tangent) / s->h;
        r->tangent_bias = slip - ci_dot(r->t, s->guess, s->n);
    }
    return true;
}
static bool covered(const ConnectedMechanicsMixedScene2D *s, size_t node) {
    for (size_t i = 0; i < s->boundary_edge_count; ++i)
        if (s->boundary_edges[i][0] == node || s->boundary_edges[i][1] == node)
            return true;
    return false;
}
static bool body_contacts(const ConnectedMechanicsCompiledWorld *w,
                          const ConnectedMechanicsMixedScene2D *scene,
                          const ConnectedMechanicsWorldState *p, CiSystem *s,
                          const CoreRigid2DBody *body, size_t bi, uint64_t surface) {
    for (size_t i = 0; i < w->particle_count; ++i)
        if (!(scene->contact_mode == 3 && covered(scene, i)) &&
            !(scene->contact_materials.version && !covered(scene, i)) &&
            !boundary(w, scene, p, s, i, i, body, bi, surface))
            return false;
    if (scene->contact_mode >= 2)
        for (size_t e = 0; e < scene->boundary_edge_count; ++e)
            if (!boundary(w, scene, p, s, scene->boundary_edges[e][0], scene->boundary_edges[e][1],
                          body, bi, surface))
                return false;
    return true;
}
static bool rigid_pair(const ConnectedMechanicsMixedScene2D *scene, CiSystem *s,
                       const CoreRigid2DBody *a, const CoreRigid2DBody *b, size_t ia, size_t ib,
                       uint64_t sa, uint64_t sb) {
    if (a->is_static && b->is_static)
        return true;
    CoreCollision2DManifold m;
    double coordinate;
    if (a->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE) {
        CiV p = core_collision2d_transform_point(a->shape.offset, a->position_m, a->angle_rad);
        /* Discover the swept local candidate even when the nonlinear iterate
         * has a positive curved-surface gap. The row uses the unpadded gap;
         * padding is not penetration or a physical support allowance. */
        double padding=s->h*(hypot(a->velocity_mps.x-b->velocity_mps.x,a->velocity_mps.y-b->velocity_mps.y)+2*s->velocity_tolerance)+64*DBL_EPSILON*fmax(1,hypot(p.x,p.y));
        if (!connected_mechanics_sim_boundary_contact(p, p, a->shape.data.circle.radius+padding, b,
                                                      &coordinate, &m))
            return false;
        if(m.contact_point_count)m.penetration_depth-=padding;
    } else if (b->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE)
        return rigid_pair(scene, s, b, a, ib, ia, sb, sa);
    else {
        CiV va[4], vb[4];
        for (unsigned i = 0; i < 4; ++i) {
            double x = (i == 1 || i == 2) ? 1 : -1, y = i < 2 ? -1 : 1;
            va[i] = add(a->shape.offset,
                        (CiV){x * a->shape.data.box.half_width, y * a->shape.data.box.half_height});
            vb[i] = add(b->shape.offset,
                        (CiV){x * b->shape.data.box.half_width, y * b->shape.data.box.half_height});
        }
        int hit = core_collision2d_contact_convex_polygon_polygon(
            a->id, b->id, va, 4, a->position_m, a->angle_rad, vb, 4, b->position_m, b->angle_rad,
            &m);
        if (hit < 0)
            return false;
        if (!hit)
            return true;
        CiV n = m.normal_from_a_to_b, t = (CiV){-n.y, n.x};
        double an = -INFINITY, bn = INFINITY;
        for (unsigned i = 0; i < 4; ++i) {
            va[i] = core_collision2d_transform_point(va[i], a->position_m, a->angle_rad);
            vb[i] = core_collision2d_transform_point(vb[i], b->position_m, b->angle_rad);
            an = fmax(an, dot(va[i], n));
            bn = fmin(bn, dot(vb[i], n));
        }
        double alo = INFINITY, ahi = -INFINITY, blo = INFINITY, bhi = -INFINITY;
        for (unsigned i = 0; i < 4; ++i) {
            if (fabs(dot(va[i], n) - an) < 1e-8) {
                alo = fmin(alo, dot(va[i], t));
                ahi = fmax(ahi, dot(va[i], t));
            }
            if (fabs(dot(vb[i], n) - bn) < 1e-8) {
                blo = fmin(blo, dot(vb[i], t));
                bhi = fmax(bhi, dot(vb[i], t));
            }
        }
        double lo = fmax(alo, blo), hi = fmin(ahi, bhi);
        m.contact_points[0] = add(mul(n, .5 * (an + bn)), mul(t, lo));
        m.contact_points[1] = add(mul(n, .5 * (an + bn)), mul(t, hi));
        m.contact_point_count = hi - lo > 1e-9 ? 2 : 1;
    }
    if (!m.contact_point_count)
        return true;
    ConnectedMechanicsResolvedContactMaterial material;
    if (!connected_mechanics_sim_contact_material_resolve(
            1, sa, sb, scene->contact_materials.pairs, scene->contact_materials.pair_count,
            (ConnectedMechanicsContactCoefficients){scene->edge_friction, 0},
            CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK, 1, &material))
        return false;
    for (int k = 0; k < m.contact_point_count; ++k) {
        CiV n = m.normal_from_a_to_b, t = (CiV){-n.y, n.x}, p = m.contact_points[k];
        CiRow *r;
        if (!row(s, 2, SIZE_MAX, SIZE_MAX, ia, ib, sa, sb, material.coefficients.friction, p, n,
                 m.penetration_depth, (uint32_t)k, &r))
            return false;
        body_row(s, r->j, ia, a, p, mul(n, -1));
        body_row(s, r->j, ib, b, p, n);
        body_row(s, r->t, ia, a, p, mul(t, -1));
        body_row(s, r->t, ib, b, p, t);
        r->bias = -m.penetration_depth / s->h - ci_dot(r->j, s->guess, s->n);
        r->tangent_bias =
            dot(sub(material_start(s, ia, a, p), material_start(s, ib, b, p)), t) / s->h -
            ci_dot(r->t, s->guess, s->n);
    }
    return true;
}
bool ci_contacts(const ConnectedMechanicsCompiledWorld *w,
                 const ConnectedMechanicsMixedScene2D *scene, const ConnectedMechanicsWorldState *p,
                 const ConnectedMechanicsRigidWorldState *r, CiSystem *s) {
    for (size_t b = 0; b < scene->rigid.body_count; ++b) {
        if (!body_contacts(w, scene, p, s, &r->bodies[b], b, scene->rigid_surface_ids[b]))
            return false;
        for (size_t i = b + 1; i < scene->rigid.body_count; ++i)
            if (!rigid_pair(scene, s, &r->bodies[b], &r->bodies[i], b, i,
                            scene->rigid_surface_ids[b], scene->rigid_surface_ids[i]))
                return false;
    }
    for (size_t i = 0; i < w->static_collider_count; ++i) {
        const ConnectedMechanicsDynamicStaticCollider *c = &w->static_colliders[i];
        CoreRigid2DBody body;
        CoreCollision2DShape shape =
            c->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
                ? core_collision2d_shape_circle(c->radius_m)
                : core_collision2d_shape_box(c->half_width_m, c->half_height_m);
        if (!core_rigid2d_body_init_static(&body, 200 + (int)i, shape,
                                           (CiV){c->center_x_m, c->center_y_m}, 0,
                                           core_rigid2d_material(0, 0)) ||
            !body_contacts(w, scene, p, s, &body, 8 + i,
                           scene->contact_materials.static_colliders[i]))
            return false;
        for (size_t b = 0; b < scene->rigid.body_count; ++b)
            if (!rigid_pair(scene, s, &r->bodies[b], &body, b, 8 + i, scene->rigid_surface_ids[b],
                            scene->contact_materials.static_colliders[i]))
                return false;
    }
    return true;
}
