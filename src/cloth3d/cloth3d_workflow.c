#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <string.h>
/* Frozen P7 exact-source qualification, independent from syntactic validity.
 * Compare canonical values, not padding, approximate ranges or source labels. */
const char *cms_c3_qualified_case(const CmsCloth3dSource *s){
 if(!cms_c3_source_valid(s)||s->work_limit!=200000||(s->substeps!=8&&s->substeps!=16)||(s->iterations!=12&&s->iterations!=24))return "unqualified_edited_combination";
 CmsCloth3dSource normalized=*s;normalized.grid=5;normalized.substeps=8;normalized.iterations=12;char actual[2048],expected[2048];size_t n;
 if(!cms_c3_source_write(&normalized,actual,sizeof(actual),&n))return "unqualified_edited_combination";
 static const char *const names[]={"p7_hanging_ripple_5s","p7_passive_ripple_5s","p7_plane_drop_5s"};
 for(unsigned i=0;i<3;i++){CmsCloth3dSource reference;cms_c3_source_default(&reference,i==2?1:0);if(i==1){reference.gravity_m_s2=(CmsVec3){0};reference.drag_per_s=0;}
  if(cms_c3_source_write(&reference,expected,sizeof(expected),&n)&&!strcmp(actual,expected))return names[i];}
 return "unqualified_edited_combination";
}
uint64_t cms_c3_horizon(const CmsCloth3dSource *s){return strncmp(cms_c3_qualified_case(s),"p7_",3)==0?600u:360u;}
uint64_t cms_c3_export_horizon(const CmsCloth3dSource *s){return cms_c3_horizon(s)==600?600u:120u;}
