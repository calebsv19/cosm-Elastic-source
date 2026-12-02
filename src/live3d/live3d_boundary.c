/* App-owned perimeter boundary. Native CMS equations and source ABI unchanged.
 * The live wrapper is required to interpret this boundary configuration. */
#include "live3d_internal.h"
#include <stdlib.h>
bool cms_live3d_boundary_valid(const CmsCloth3dWorld *w){
 if(!w||w->source.grid!=5||w->source.anchors!=2)return false;
 for(unsigned i=0;i<25;i++){bool fixed=i<5||i>=20||i%5==0||i%5==4;if(fixed){if(w->inverse_mass[i]!=0||cms_c3_length(cms_c3_sub(w->position[i],w->rest[i]))!=0||cms_c3_length(w->velocity[i])!=0)return false;}else if(w->inverse_mass[i]!=1/w->mass_kg[i])return false;}return true;
}
bool cms_live3d_boundary(CmsCloth3dWorld *w,bool supported){
 if(!w||w->source.grid!=5)return false;
 for(unsigned i=0;i<25;i++){
  bool boundary=supported?(i<5||i>=20||i%5==0||i%5==4):i<5;
  w->inverse_mass[i]=boundary?0:1/w->mass_kg[i];
  if(boundary&&(cms_c3_length(cms_c3_sub(w->position[i],w->rest[i]))>1e-12||cms_c3_length(w->velocity[i])>1e-12))return false;
 }
 return cms_c3_measure(w)&&cms_c3_world_valid(w);
}
bool cms_live3d_cloth_write(const CmsLive3d *o,unsigned char *raw,size_t cap,size_t *n){
 if(!o->params.supported&&o->params.material_demo!=3)return cms_c3_checkpoint_write(&o->cloth,raw,cap,n);
 /* C3D1 regenerates only its source-native boundary. Normalize derived boundary
  * diagnostics on a copy for native transport; the typed live wrapper restores
  * perimeter mobility and remeasures before publishing the loaded participant. */
 CmsCloth3dWorld *copy=malloc(sizeof(*copy));if(!copy)return false;*copy=o->cloth;
 bool ok=(o->params.material_demo==3?cms_live3d_example_boundary(copy,false):cms_live3d_boundary(copy,false))&&cms_c3_checkpoint_write(copy,raw,cap,n);free(copy);return ok;
}
