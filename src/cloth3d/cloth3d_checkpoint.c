#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
/* C3D1 wire format: big-endian uint64 and IEEE754 binary64, no structure
 * padding, pointer, endian, or compiler-ABI dependence. Recompile topology. */
typedef struct Wire {unsigned char *out;const unsigned char *in;size_t n,cap;bool ok;} Wire;
static void integer(Wire *b,uint64_t *v){if(!b->ok||b->cap-b->n<8){b->ok=false;return;}if(b->out)for(unsigned i=0;i<8;i++)b->out[b->n+i]=(unsigned char)(*v>>(56-8*i));else{*v=0;for(unsigned i=0;i<8;i++)*v=(*v<<8)|b->in[b->n+i];}b->n+=8;}
static void number(Wire *b,double *d){uint64_t v=0;if(sizeof(double)!=8){b->ok=false;return;}if(b->out)memcpy(&v,d,8);integer(b,&v);if(!b->out)memcpy(d,&v,8);if(!isfinite(*d))b->ok=false;}
static void vector(Wire *b,CmsVec3 *v){number(b,&v->x);number(b,&v->y);number(b,&v->z);}
static void state(Wire *b,CmsCloth3dWorld *w){integer(b,&w->steps);number(b,&w->time_s);
for(uint32_t i=0;i<w->point_count;i++){vector(b,&w->position[i]);vector(b,&w->velocity[i]);number(b,&w->contact_lambda[i]);}
for(uint32_t i=0;i<w->triangle_count;i++)for(unsigned f=0;f<3;f++)number(b,&w->membrane_lambda[i][f]);
for(uint32_t i=0;i<w->hinge_count;i++)number(b,&w->bend_lambda[i]);
number(b,&w->diagnostics.kinetic_j);
number(b,&w->diagnostics.elastic_j);
number(b,&w->diagnostics.gravity_j);
number(b,&w->diagnostics.total_j);
number(b,&w->diagnostics.warp_strain);
number(b,&w->diagnostics.weft_strain);
number(b,&w->diagnostics.shear_strain);
number(b,&w->diagnostics.bend_rad);
number(b,&w->diagnostics.minimum_area_m2);
number(b,&w->diagnostics.maximum_depth_m);
number(b,&w->diagnostics.anchor_error_m);
number(b,&w->diagnostics.penetration_m);
number(b,&w->diagnostics.normal_variation);
number(b,&w->diagnostics.anchor_reaction_n);
number(b,&w->diagnostics.damping_loss_j);
number(b,&w->diagnostics.external_work_j);
number(b,&w->diagnostics.integration_defect_j);
number(b,&w->diagnostics.projection_position_work_j);
number(b,&w->diagnostics.projection_velocity_work_j);
number(b,&w->diagnostics.contact_position_work_j);
number(b,&w->diagnostics.contact_velocity_loss_j);
number(b,&w->diagnostics.contact_impulse_ns);
number(b,&w->diagnostics.ledger_residual_j);
{uint64_t v=w->diagnostics.contacts;integer(b,&v);if(v>UINT32_MAX)b->ok=false;w->diagnostics.contacts=(uint32_t)v;}
{uint64_t v=w->diagnostics.work;integer(b,&v);if(v>UINT32_MAX)b->ok=false;w->diagnostics.work=(uint32_t)v;}
{uint64_t v=w->diagnostics.worst_triangle;integer(b,&v);if(v>UINT32_MAX)b->ok=false;w->diagnostics.worst_triangle=(uint32_t)v;}
{uint64_t v=w->diagnostics.worst_hinge;integer(b,&v);if(v>UINT32_MAX)b->ok=false;w->diagnostics.worst_hinge=(uint32_t)v;}
}
bool cms_c3_checkpoint_write(const CmsCloth3dWorld *w,unsigned char *out,size_t cap,size_t *size){
 if(!w||!out||!size||cap<16||!cms_c3_world_valid(w))return false;
 char source[2048];size_t n;if(!cms_c3_source_write(&w->source,source,sizeof(source),&n)||n>cap-16)return false;
 memcpy(out,"C3D1\0\0\0\1",8);Wire b={out,NULL,8,cap,true};uint64_t length=n;integer(&b,&length);memcpy(out+b.n,source,n);b.n+=n;
 CmsCloth3dWorld *copy=malloc(sizeof(*copy));if(!copy)return false;*copy=*w;state(&b,copy);free(copy);if(!b.ok)return false;*size=b.n;return true;
}
bool cms_c3_checkpoint_read(const unsigned char *data,size_t size,CmsCloth3dWorld *out){
 if(!data||!out||size<16||memcmp(data,"C3D1\0\0\0\1",8))return false;
 Wire b={NULL,data,8,size,true};uint64_t n=0;integer(&b,&n);if(!b.ok||n>=2048||n>size-b.n)return false;
 char source[2048];memcpy(source,data+b.n,(size_t)n);source[n]=0;b.n+=(size_t)n;CmsCloth3dSource s;
 if(memchr(source,0,(size_t)n)||!cms_c3_source_parse(source,&s))return false;
 CmsCloth3dWorld *w=malloc(sizeof(*w));if(!w)return false;bool ok=cms_c3_compile(&s,w);if(ok){state(&b,w);ok=b.ok&&b.n==size&&cms_c3_world_valid(w);}
 if(ok){CmsCloth3dDiagnostics saved=w->diagnostics;ok=cms_c3_measure(w);
#define MATCH(field) ok=ok&&saved.field==w->diagnostics.field
 MATCH(kinetic_j);MATCH(elastic_j);MATCH(gravity_j);MATCH(total_j);
 MATCH(warp_strain);MATCH(weft_strain);MATCH(shear_strain);MATCH(bend_rad);MATCH(minimum_area_m2);
 MATCH(maximum_depth_m);MATCH(anchor_error_m);MATCH(penetration_m);MATCH(normal_variation);MATCH(anchor_reaction_n);
 MATCH(contacts);MATCH(worst_triangle);MATCH(worst_hinge);
#undef MATCH
if(ok){w->diagnostics=saved;*out=*w;}}
 free(w);return ok;
}
