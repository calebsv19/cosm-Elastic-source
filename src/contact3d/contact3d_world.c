#include "connected_mechanics_sim/worker/contact3d.h"
#include <math.h>
#include <stdlib.h>
CmsContact3dStatus cms_contact3d_world_exchange(CmsContact3dSphere *sphere,CmsCloth3dWorld *owner,uint32_t index,bool enabled,int fail,CmsContact3dResult *out)
{
    if(!sphere||!owner||!out||fail<0||fail>3||!cms_c3_world_valid(owner)||index>=owner->triangle_count)return CMS_CONTACT3D_INVALID;
    CmsContact3dTriangle t={0};
    for(unsigned i=0;i<3;i++){
        uint32_t p=owner->triangles[index].v[i];if(p>=owner->point_count||owner->inverse_mass[p]<=0||fabs(owner->inverse_mass[p]*owner->mass_kg[p]-1)>1e-12)return CMS_CONTACT3D_INVALID;
        t.position[i]=owner->position[p];t.velocity[i]=owner->velocity[p];t.mass[i]=owner->mass_kg[p];
    }
    CmsContact3dSphere ball=*sphere;CmsContact3dResult result;
    CmsContact3dStatus status=cms_contact3d_exchange(&ball,&t,enabled,fail<3?fail:0,&result);if(status)return status;
    if(!result.applied){if(fail==3)return CMS_CONTACT3D_INJECTED;*out=result;return CMS_CONTACT3D_OK;}
    CmsCloth3dWorld *candidate=malloc(sizeof(*candidate));if(!candidate)return CMS_CONTACT3D_NATIVE_REFUSED;*candidate=*owner;
    double work;status=CMS_CONTACT3D_NATIVE_REFUSED;
    if(!cms_c3_triangle_external_impulse(candidate,index,result.impulses,&work))goto done;
    if(fabs(work-result.cms_work)>1e-12){status=CMS_CONTACT3D_LIMIT;goto done;}
    for(unsigned i=0;i<3;i++)if(cms_c3_length(cms_c3_sub(candidate->velocity[candidate->triangles[index].v[i]],t.velocity[i]))>1e-12){status=CMS_CONTACT3D_LIMIT;goto done;}
    if(fail==3){status=CMS_CONTACT3D_INJECTED;goto done;}
    *owner=*candidate;*sphere=ball;*out=result;status=CMS_CONTACT3D_OK;
done:free(candidate);return status;
}
