/* App-level material selection; native CMS equations and Ball response stay fixed. */
#include "live3d_internal.h"
#include <math.h>
CmsLive3dMaterial cms_live3d_material(CmsLive3dParams p){
 if(p.material_explicit)return p.material;
 return (CmsLive3dMaterial){50*p.stiffness,20*p.stiffness,.00005*p.stiffness,p.supported||p.cloth_only?1:0};
}
void cms_live3d_materialize(CmsLive3dParams *p){if(p&&!p->material_explicit){p->material=cms_live3d_material(*p);p->stiffness=1;p->material_explicit=true;}}
static bool range(double v,double lo,double hi){return isfinite(v)&&v>=lo&&v<=hi;}
bool cms_live3d_material_valid(CmsLive3dParams p){
 CmsLive3dMaterial m=p.material;
 if(!p.material_explicit)return m.stretch_n_m==0&&m.shear_n_m==0&&m.bending_nm==0&&m.damping_per_s==0;
 return p.stiffness==1&&range(m.stretch_n_m,12.5,200)&&range(m.shear_n_m,5,80)&&range(m.bending_nm,.0000125,.0002)&&range(m.damping_per_s,0,4);
}
bool cms_live3d_edit_enabled(CmsLive3dParams p,unsigned action){
 if(action<1||action>CMS_LIVE3D_EDITS)return false;
 if(action==3||action==4||action>=13)return true;
 return !p.cloth_only&&(action<9||(action<=10?p.gravity_mps2>0:p.supported));
}
unsigned cms_live3d_edit_slot(unsigned action){
 static const unsigned slots[]={8,9,0,1,10,12,13,11,14,15,16,17,2,3,4,5,6,7};
 return action>=1&&action<=CMS_LIVE3D_EDITS?slots[action-1]:CMS_LIVE3D_EDITS;
}
