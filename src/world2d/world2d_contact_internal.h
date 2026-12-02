#ifndef CMS_WORLD2D_CONTACT_INTERNAL_H
#define CMS_WORLD2D_CONTACT_INTERNAL_H
#include "world2d_internal.h"
#include "world2d_contact_geometry.h"
CmsWorld2DResult cms_world2d_contact_discover(CmsWorld2DOwner *);
CmsWorld2DResult cms_world2d_contact_position(CmsWorld2DOwner *,double);
/* Geometry may be reused only after successful position projection and while
 * subsequent stages change velocities alone. Protected schemas rediscover. */
CmsWorld2DResult cms_world2d_contact_velocity(CmsWorld2DOwner *,double,bool);
CmsWorld2DResult cms_world2d_contact_motion(CmsWorld2DOwner *,double);
bool cms_world2d_contact_charge(CmsWorld2DOwner *,uint64_t);
double cms_world2d_dof_inverse(const CmsWorld2DOwner *,uint32_t);
#endif
