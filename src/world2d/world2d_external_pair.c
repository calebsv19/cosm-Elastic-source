#include "world2d_internal.h"
#include <math.h>
/* Validate the entire two-point transaction before changing either velocity or
 * work ledger. Exact constraints and fixed points require another profile. */
bool cms_world2d_point_pair_external_impulse(CmsWorld2DOwner *w,
    CmsWorld2DKey a,CmsWorld2DKey b,double ax,double ay,double bx,double by)
{
    size_t p[2]; CmsWorld2DKey key[2]={a,b};
    double ix[2]={ax,bx},iy[2]={ay,by},vx[2],vy[2],work=0;
    if (!w || w->frame_active || w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA ||
        a.object!=b.object || a.element==b.element) return false;
    size_t object=cms_world2d_object_index(w,a.object);
    if (object==SIZE_MAX) return false;
    for (size_t j=0;j<2;++j) {
        if (!isfinite(ix[j]) || !isfinite(iy[j]) ||
            !cms_world2d_point_index(w,key[j],&p[j]) || w->points[p[j]].fixed) return false;
        for (size_t i=0;i<w->source.constraint_count;++i) {
            const CmsWorld2DConstraint *c=&w->constraints[i];
            if ((c->kind==CMS_WORLD2D_PIN || c->kind==CMS_WORLD2D_ATTACHMENT) &&
                c->point[0].object==key[j].object && c->point[0].element==key[j].element)
                return false;
        }
        CmsWorld2DKinematics s=w->accepted[p[j]];
        vx[j]=s.vx+ix[j]/w->points[p[j]].mass;
        vy[j]=s.vy+iy[j]/w->points[p[j]].mass;
        double next=ix[j]*(s.vx+vx[j])*.5+iy[j]*(s.vy+vy[j])*.5;
        if (!isfinite(vx[j]) || !isfinite(vy[j]) || !isfinite(next)) return false;
        work+=next;
    }
    double total=w->external_work_j+work,local=w->ledger[object].external_work_j+work;
    if (!isfinite(work) || !isfinite(total) || !isfinite(local)) return false;
    for (size_t j=0;j<2;++j) {w->accepted[p[j]].vx=vx[j];w->accepted[p[j]].vy=vy[j];}
    w->external_work_j=total;w->ledger[object].external_work_j=local;
    return true;
}
