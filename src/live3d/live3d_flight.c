/* App-local constant-force rigid adapter. No cloth, UI or cadence ownership. */
#include "live3d_internal.h"
#include <math.h>
bool cms_live3d_flight(const CmsContact3dSphere *before,double gravity,double dt,CmsContact3dSphere *after){
 if(!before||!after||!isfinite(gravity)||gravity<0||gravity>9.81||!isfinite(dt)||dt<=0||dt>1./60)return false;
 CmsContact3dSphere staged=*before;
 staged.position=cms_c3_add(staged.position,cms_c3_scale(staged.velocity,dt));
 staged.position.y-=.5*gravity*dt*dt;staged.velocity.y-=gravity*dt;
 if(!cms_c3_finite(staged.position)||!cms_c3_finite(staged.velocity)||cms_c3_length(staged.velocity)>5)return false;
 *after=staged;return true;
}
