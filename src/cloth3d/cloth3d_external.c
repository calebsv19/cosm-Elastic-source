#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdlib.h>
bool cms_c3_triangle_external_impulse(CmsCloth3dWorld *owner,uint32_t triangle,const CmsVec3 impulse[3],double *work_out)
{
    if(!owner||!impulse||!work_out||!cms_c3_world_valid(owner)||triangle>=owner->triangle_count)return false;
    const CmsCloth3dTriangle *t=&owner->triangles[triangle];
    for(unsigned i=0;i<3;i++){
        uint32_t p=t->v[i];if(p>=owner->point_count||owner->inverse_mass[p]<=0||!cms_c3_finite(impulse[i])||
            fabs(owner->inverse_mass[p]*owner->mass_kg[p]-1)>1e-12)return false;
        for(unsigned j=0;j<i;j++)if(t->v[j]==p)return false;
    }
    CmsCloth3dWorld *candidate=malloc(sizeof(*candidate));if(!candidate)return false;*candidate=*owner;
    double work=0;
    for(unsigned i=0;i<3;i++){
        uint32_t p=t->v[i];CmsVec3 dv=cms_c3_scale(impulse[i],candidate->inverse_mass[p]);
        work+=cms_c3_dot(impulse[i],cms_c3_add(candidate->velocity[p],cms_c3_scale(dv,.5)));
        candidate->velocity[p]=cms_c3_add(candidate->velocity[p],dv);
        if(!cms_c3_finite(candidate->velocity[p])||cms_c3_length(candidate->velocity[p])>5){free(candidate);return false;}
    }
    if(!isfinite(work)||!cms_c3_measure(candidate)){free(candidate);return false;}
    candidate->diagnostics.external_work_j+=work;
    if(!cms_c3_world_valid(candidate)){free(candidate);return false;}
    *owner=*candidate;*work_out=work;free(candidate);return true;
}
