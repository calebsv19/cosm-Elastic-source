#include "world2d_internal.h"
#include <math.h>

/* Velocity-only instantaneous external work. Positions, source, clock, native
 * contact history and material law are untouched. The selected point must not
 * participate in exact constraints: their coupled response is a later profile. */
bool cms_world2d_point_external_impulse(CmsWorld2DOwner *w, CmsWorld2DKey key,
                                       double ix, double iy)
{
    size_t p;
    if (!w || w->frame_active || w->source.schema != CMS_WORLD2D_LEDGER_SCHEMA ||
        !isfinite(ix) || !isfinite(iy) || !cms_world2d_point_index(w,key,&p) ||
        w->points[p].fixed) return false;
    for (size_t i=0; i<w->source.constraint_count; ++i) {
        const CmsWorld2DConstraint *c=&w->constraints[i];
        if ((c->kind==CMS_WORLD2D_PIN || c->kind==CMS_WORLD2D_ATTACHMENT) &&
            c->point[0].object==key.object && c->point[0].element==key.element)
            return false;
    }
    size_t object=cms_world2d_object_index(w,key.object);
    if (object==SIZE_MAX) return false;
    CmsWorld2DKinematics s=w->accepted[p];
    double vx=s.vx+ix/w->points[p].mass, vy=s.vy+iy/w->points[p].mass;
    double work=ix*(s.vx+vx)*.5+iy*(s.vy+vy)*.5;
    double total=w->external_work_j+work;
    double object_work=w->ledger[object].external_work_j+work;
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(work) ||
        !isfinite(total) || !isfinite(object_work)) return false;
    w->accepted[p].vx=vx; w->accepted[p].vy=vy;
    w->external_work_j=total; w->ledger[object].external_work_j=object_work;
    return true;
}
