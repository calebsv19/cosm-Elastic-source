#include "connected_mechanics_sim/live3d/live3d.h"
/* The 2x2 interior-cell patch, nine free nodes, on the fixed5x5 source.
 * Global IDs remain those of the native world; no alternate contact mesh. */
unsigned cms_live3d_support(CmsLive3dParams p,unsigned out[CMS_LIVE3D_SUPPORT_MAX]){
 static const unsigned patch[]={10,11,12,13,18,19,20,21};
 if(p.cloth_only)return 0;
 unsigned count=p.patch?8u:p.adjacent?2u:1u;
 for(unsigned i=0;i<count;i++)out[i]=p.patch?patch[i]:10+i;
 return count;
}
