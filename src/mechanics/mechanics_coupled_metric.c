#include "coupled_internal.h"
#include <math.h>
#include <string.h>
double ci_dot(const double *a, const double *b, size_t n) {
    double x = 0;
    for (size_t i = 0; i < n; ++i)
        x += a[i] * b[i];
    return x;
}
static void multiply(const double a[CI_DOF][CI_DOF], const double *x, double *y, size_t n) {
    for (size_t i = 0; i < n; ++i)
        y[i] = ci_dot(a[i], x, n);
}
static bool inverse(double a[CI_DOF][CI_DOF], double out[CI_DOF][CI_DOF], size_t n) {
    double l[CI_DOF][CI_DOF] = {{0}};
    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j <= i; ++j) {
            double x = a[i][j];
            for (size_t k = 0; k < j; ++k)
                x -= l[i][k] * l[j][k];
            if (!isfinite(x) || (i == j && x <= 0))
                return false;
            l[i][j] = i == j ? sqrt(x) : x / l[j][j];
        }
    for (size_t column = 0; column < n; ++column) {
        double y[CI_DOF] = {0}, x[CI_DOF] = {0};
        for (size_t i = 0; i < n; ++i) {
            double v = i == column ? 1 : 0;
            for (size_t j = 0; j < i; ++j)
                v -= l[i][j] * y[j];
            y[i] = v / l[i][i];
        }
        for (size_t k = n; k > 0; --k) {
            size_t i = k - 1;
            double v = y[i];
            for (size_t j = i + 1; j < n; ++j)
                v -= l[j][i] * x[j];
            x[i] = v / l[i][i];
        }
        for (size_t i = 0; i < n; ++i)
            out[i][column] = x[i];
    }
    return true;
}
static bool refine_stick(CiSystem *s) {
    double projected[CI_DOF][CI_DOF],
        gram[CI_DOF][CI_DOF] = {{0}}, inv[CI_DOF][CI_DOF] = {{0}}, basis[CI_DOF][CI_DOF] = {{0}},
        response[CI_DOF][CI_DOF] = {{0}}, rhs[CI_DOF] = {0}, lambda[CI_DOF] = {0},
        candidate[CI_DOF];
    size_t row[CI_DOF], axis[CI_DOF], count = 0;
    memcpy(projected, s->metric, sizeof(projected));
    memcpy(candidate, s->v, sizeof(candidate));
    for (unsigned ax = 0; ax < 2; ++ax) {
        for (size_t r = 0; r < s->rows; ++r) {
            CiRow *a = &s->row[r];
            if (a->exact || a->normal <= 1e-12)
                continue;
            if (ax && (a->mu == 0 || fabs(a->tangent) >= a->mu * a->normal - 1e-12))
                continue;
            if (++s->report.work > s->work_limit) {
                s->report.code = CMS_COUPLED_CAPACITY;
                return false;
            }
            const double *j = ax ? a->t : a->j;
            double z[CI_DOF] = {0};
            multiply(projected, j, z, s->n);
            double d = ci_dot(j, z, s->n);
            double original[CI_DOF] = {0};
            multiply(s->metric, j, original, s->n);
            double diagonal = ci_dot(j, original, s->n);
            if (d <= 1e-12 * fmax(1, diagonal))
                continue;
            if (count == CI_DOF)
                return false;
            row[count] = r;
            axis[count] = ax;
            memcpy(basis[count], j, sizeof(basis[count]));
            memcpy(response[count], original, sizeof(response[count]));
            rhs[count] = -ci_dot(j, s->v, s->n) - (ax ? a->tangent_bias : a->bias);
            count++;
            for (size_t i = 0; i < s->n; ++i)
                for (size_t k = 0; k < s->n; ++k)
                    projected[i][k] -= z[i] * z[k] / d;
        }
    }
    if (!count)
        return false;
    for (size_t i = 0; i < count; ++i)
        for (size_t j = 0; j < count; ++j)
            gram[i][j] = ci_dot(basis[i], response[j], s->n);
    s->report.direct_contact_factorizations++;
    if (!inverse(gram, inv, count))
        return false;
    multiply(inv, rhs, lambda, count);
    double normal[CI_ROWS], tangent[CI_ROWS];
    for (size_t r = 0; r < s->rows; ++r) {
        normal[r] = s->row[r].normal;
        tangent[r] = s->row[r].tangent;
    }
    for (size_t i = 0; i < count; ++i) {
        if (axis[i])
            tangent[row[i]] += lambda[i];
        else
            normal[row[i]] += lambda[i];
        for (size_t j = 0; j < s->n; ++j)
            candidate[j] += response[i][j] * lambda[i];
    }
    double residual = 0;
    for (size_t r = 0; r < s->rows; ++r) {
        const CiRow *a = &s->row[r];
        double vn = ci_dot(a->j, candidate, s->n) + a->bias;
        if (a->exact) {
            residual = fmax(residual, fabs(vn));
            continue;
        }
        if (normal[r] < 0 || fabs(tangent[r]) > a->mu * normal[r] + 1e-14)
            return false;
        residual = fmax(residual, normal[r] > 1e-12 ? fabs(vn) : fmax(0, -vn));
        if (a->mu > 0) {
            double z[CI_DOF] = {0};
            multiply(s->metric, a->t, z, s->n);
            double k = ci_dot(a->t, z, s->n), bound = a->mu * normal[r],
                   vt = ci_dot(a->t, candidate, s->n) + a->tangent_bias;
            double clamp = fmax(-bound, fmin(bound, tangent[r] - vt / fmax(k, 1e-30)));
            residual = fmax(residual, fabs(tangent[r] - clamp) * k);
        }
    }
    if (!isfinite(residual) || residual > s->velocity_tolerance)
        return false;
    memcpy(s->v, candidate, sizeof(candidate));
    for (size_t r = 0; r < s->rows; ++r) {
        s->row[r].normal = normal[r];
        s->row[r].tangent = tangent[r];
    }
    s->report.contact_residual_mps = residual;
    return true;
}
bool ci_solve(CiSystem *s) {
    s->report.code = CMS_COUPLED_METRIC;
    s->report.direct_contact_factorizations = 0;
    s->report.contact_residual_mps = 0;
    double rhs[CI_DOF] = {0};
    memset(s->hessian, 0, sizeof(s->hessian));
    for (size_t i = 0; i < s->n; ++i) {
        s->hessian[i][i] = s->mass[i];
        rhs[i] = s->mass[i] * s->v0[i] + s->h * s->force[i];
    }
    for (size_t t = 0; t < s->terms; ++t) {
        CiTerm *a = &s->term[t];
        double speed = ci_dot(a->j, s->guess, s->n), k = 1 / a->compliance;
        for (size_t i = 0; i < s->n; ++i) {
            rhs[i] += a->j[i] * s->h * k * (s->h * speed - a->value);
            for (size_t j = 0; j < s->n; ++j)
                s->hessian[i][j] += s->h * (s->h * k + a->damping) * a->j[i] * a->j[j];
        }
    }
    if (!inverse(s->hessian, s->metric, s->n))
        return false;
    memcpy(s->unconstrained, s->metric, sizeof(s->metric));
    multiply(s->metric, rhs, s->v, s->n);
    s->hard_count = 0;
    /* Metric Gram-Schmidt eliminates exact constraints before Coulomb solve.
     * Prior exact rows remain in the nullspace of every later response. */
    for (size_t r = 0; r < s->rows; ++r) {
        CiRow *a = &s->row[r];
        if (!a->exact)
            continue;
        double z[CI_DOF] = {0};
        multiply(s->metric, a->j, z, s->n);
        double d = ci_dot(a->j, z, s->n), res = ci_dot(a->j, s->v, s->n) + a->bias;
        if (d <= 1e-13) {
            if (fabs(res) > 1e-8)
                return false;
            continue;
        }
        if (s->hard_count == CI_DOF)
            return false;
        s->hard[s->hard_count++] = r;
        for (size_t i = 0; i < s->n; ++i) {
            s->v[i] -= z[i] * res / d;
            for (size_t j = 0; j < s->n; ++j)
                s->metric[i][j] -= z[i] * z[j] / d;
        }
    }
    s->report.code = CMS_COUPLED_CONTACT;
    double zn[CI_ROWS][CI_DOF] = {{0}}, zt[CI_ROWS][CI_DOF] = {{0}}, kn[CI_ROWS] = {0},
           kt[CI_ROWS] = {0}, kx[CI_ROWS] = {0};
    for (size_t r = 0; r < s->rows; ++r) {
        CiRow *a = &s->row[r];
        a->normal = a->tangent = 0;
        if (a->exact)
            continue;
        multiply(s->metric, a->j, zn[r], s->n);
        multiply(s->metric, a->t, zt[r], s->n);
        kn[r] = ci_dot(a->j, zn[r], s->n);
        kt[r] = ci_dot(a->t, zt[r], s->n);
        kx[r] = ci_dot(a->j, zt[r], s->n);
    }
    for (unsigned sweep = 0; sweep < 512; ++sweep) {
        s->report.contact_sweeps++;
        double residual = 0;
        for (size_t r = 0; r < s->rows; ++r) {
            CiRow *a = &s->row[r];
            if (a->exact)
                continue;
            if (++s->report.work > s->work_limit) {
                s->report.code = CMS_COUPLED_CAPACITY;
                return false;
            }
            double qn = ci_dot(a->j, s->v, s->n) + a->bias - kn[r] * a->normal - kx[r] * a->tangent;
            double qt = ci_dot(a->t, s->v, s->n) + a->tangent_bias - kx[r] * a->normal -
                        kt[r] * a->tangent,
                   n = 0, t = 0;
            if (qn < 0) {
                if (kn[r] <= 1e-14)
                    return false;
                n = -qn / kn[r];
                if (a->mu > 0 && kt[r] > 1e-14) {
                    double schur = kt[r] - kx[r] * kx[r] / kn[r];
                    if (schur > 1e-14) {
                        t = (-qt + kx[r] * qn / kn[r]) / schur;
                        n = (-qn - kx[r] * t) / kn[r];
                    }
                    if (schur <= 1e-14 || n < 0 || fabs(t) > a->mu * n) {
                        double slip = qt - kx[r] * qn / kn[r] > 0 ? 1 : -1;
                        double denom = kn[r] - slip * a->mu * kx[r];
                        if (denom <= 1e-14)
                            return false;
                        n = -qn / denom;
                        t = -slip * a->mu * n;
                    }
                }
            }
            double dn = n - a->normal, dt = t - a->tangent;
            a->normal = n;
            a->tangent = t;
            for (size_t i = 0; i < s->n; ++i)
                s->v[i] += zn[r][i] * dn + zt[r][i] * dt;
        }
        for (size_t r = 0; r < s->rows; ++r) {
            CiRow *a = &s->row[r];
            double vn = ci_dot(a->j, s->v, s->n) + a->bias;
            if (a->exact) {
                residual = fmax(residual, fabs(vn));
                continue;
            }
            residual = fmax(residual, a->normal > 1e-12 ? fabs(vn) : fmax(0, -vn));
            double vt = ci_dot(a->t, s->v, s->n) + a->tangent_bias;
            if (a->mu > 0) {
                double bound = a->mu * a->normal;
                double projected = fmax(-bound, fmin(bound, a->tangent - vt / fmax(kt[r], 1e-30)));
                residual = fmax(residual, fabs(a->tangent - projected) * kt[r]);
            }
        }
        s->report.contact_residual_mps = residual;
        if (residual <= s->velocity_tolerance)
            return true;
        if (sweep == 15 && refine_stick(s))
            return true;
        if (s->report.code == CMS_COUPLED_CAPACITY)
            return false;
    }
    return refine_stick(s);
}
bool ci_reactions(CiSystem *s) {
    double r[CI_DOF] = {0};
    for (size_t i = 0; i < s->n; ++i)
        r[i] = s->mass[i] * (s->v[i] - s->v0[i]) - s->h * s->force[i];
    for (size_t t = 0; t < s->terms; ++t) {
        CiTerm *a = &s->term[t];
        double f = s->h * (a->value / a->compliance + a->damping * ci_dot(a->j, s->v, s->n));
        for (size_t i = 0; i < s->n; ++i)
            r[i] += a->j[i] * f;
    }
    for (size_t j = 0; j < s->rows; ++j) {
        CiRow *a = &s->row[j];
        if (!a->exact)
            for (size_t i = 0; i < s->n; ++i)
                r[i] -= a->j[i] * a->normal + a->t[i] * a->tangent;
    }
    double gram[CI_DOF][CI_DOF] = {{0}}, inv[CI_DOF][CI_DOF] = {{0}}, b[CI_DOF] = {0},
           lambda[CI_DOF] = {0}, z[CI_DOF] = {0};
    multiply(s->unconstrained, r, z, s->n);
    for (size_t i = 0; i < s->hard_count; ++i) {
        CiRow *a = &s->row[s->hard[i]];
        b[i] = ci_dot(a->j, z, s->n);
        double v[CI_DOF] = {0};
        multiply(s->unconstrained, a->j, v, s->n);
        for (size_t j = 0; j < s->hard_count; ++j)
            gram[j][i] = ci_dot(s->row[s->hard[j]].j, v, s->n);
    }
    if (!inverse(gram, inv, s->hard_count))
        return false;
    multiply(inv, b, lambda, s->hard_count);
    for (size_t j = 0; j < s->hard_count; ++j) {
        CiRow *a = &s->row[s->hard[j]];
        a->normal = lambda[j];
        for (size_t i = 0; i < s->n; ++i)
            r[i] -= a->j[i] * lambda[j];
    }
    s->report.force_residual_ns = 0;
    for (size_t i = 0; i < s->n; ++i)
        s->report.force_residual_ns = fmax(s->report.force_residual_ns, fabs(r[i]));
    return isfinite(s->report.force_residual_ns) && s->report.force_residual_ns <= 1e-7;
}
