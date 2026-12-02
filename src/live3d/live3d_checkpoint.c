#include "live3d_internal.h"
#include "connected_mechanics_sim/surface/surface.h"
#include "core_io.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* cJSON's default number printer accepts near-equal15digit roundtrips.
 * A restart needs exact binary64 recovery for the rigid participant too. */
static cJSON *precise(double value){char text[32];snprintf(text,sizeof(text),"%.17g",value);return cJSON_CreateRaw(text);}
static cJSON *vector(CmsVec3 v){char text[128];snprintf(text,sizeof(text),"[%.17g,%.17g,%.17g]",v.x,v.y,v.z);return cJSON_CreateRaw(text);}
static bool getvector(const cJSON *o,CmsVec3 *v){if(!cJSON_IsArray(o)||cJSON_GetArraySize(o)!=3)return false;double a[3];for(unsigned i=0;i<3;i++){const cJSON *n=cJSON_GetArrayItem(o,(int)i);if(!cJSON_IsNumber(n)||!isfinite(n->valuedouble))return false;a[i]=n->valuedouble;}*v=(CmsVec3){a[0],a[1],a[2]};return true;}
bool cms_live3d_save(const CmsLive3d *o,const char *path){
 if(!o||!cms_live3d_valid(o)||!path)return false;
 unsigned char raw[32768];size_t n=0;if(!cms_live3d_cloth_write(o,raw,sizeof(raw),&n))return false;
 char *hex=malloc(n*2+1);if(!hex)return false;for(size_t i=0;i<n;i++)snprintf(hex+2*i,3,"%02x",raw[i]);char sha[65];cms_surface_sha256(raw,n,sha);
 cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"schema",o->params.material_demo?"cms_live3d_restart_v7":"cms_live3d_restart_v6");if(o->params.material_demo)cJSON_AddNumberToObject(v,"material_demo",o->params.material_demo);cJSON_AddBoolToObject(v,"material_explicit",o->params.material_explicit);cJSON_AddItemToObject(v,"stretch_n_m",precise(o->params.material.stretch_n_m));cJSON_AddItemToObject(v,"shear_n_m",precise(o->params.material.shear_n_m));cJSON_AddItemToObject(v,"bending_nm",precise(o->params.material.bending_nm));cJSON_AddItemToObject(v,"damping_per_s",precise(o->params.material.damping_per_s));cJSON_AddItemToObject(v,"speed",precise(o->params.speed));cJSON_AddItemToObject(v,"stiffness",precise(o->params.stiffness));cJSON_AddBoolToObject(v,"contact",o->params.contact);cJSON_AddBoolToObject(v,"cloth_only",o->params.cloth_only);
 cJSON_AddBoolToObject(v,"adjacent",o->params.adjacent);cJSON_AddItemToObject(v,"offset_m",precise(o->params.offset_m));cJSON_AddItemToObject(v,"tangent_mps",precise(o->params.tangent_mps));
 cJSON_AddBoolToObject(v,"patch",o->params.patch);cJSON_AddItemToObject(v,"gravity_mps2",precise(o->params.gravity_mps2));cJSON_AddItemToObject(v,"drop_height_m",precise(o->params.drop_height_m));
 cJSON_AddBoolToObject(v,"supported",o->params.supported);cJSON_AddItemToObject(v,"placement_x_m",precise(o->params.placement_x_m));cJSON_AddItemToObject(v,"placement_z_m",precise(o->params.placement_z_m));cJSON_AddNumberToObject(v,"contact_substeps",o->params.contact_substeps);cJSON_AddItemToObject(v,"correction_work_j",precise(o->correction_work_j));cJSON_AddItemToObject(v,"pair_loss_j",precise(o->pair_loss_j));
 /* Integers are encoded as decimal strings, never rounded JSON doubles. */
 char ticks[32];snprintf(ticks,sizeof(ticks),"%llu",(unsigned long long)o->progress.completed_windows);cJSON_AddStringToObject(v,"windows",ticks);cJSON_AddItemToObject(v,"sphere_position",vector(o->sphere.position));cJSON_AddItemToObject(v,"sphere_velocity",vector(o->sphere.velocity));cJSON_AddStringToObject(v,"cloth_checkpoint",hex);cJSON_AddStringToObject(v,"cloth_sha256",sha);free(hex);
 char *text=cJSON_PrintUnformatted(v);cJSON_Delete(v);if(!text)return false;bool ok=core_io_write_all_atomic(path,text,strlen(text)).code==CORE_OK;free(text);return ok;
}
CmsLive3d *cms_live3d_load(const char *path){
 FILE *f=fopen(path,"rb");if(!f)return NULL;char *raw=calloc(1,131073);if(!raw){fclose(f);return NULL;}size_t n=fread(raw,1,131073,f);bool ok=n>0&&n<131073&&!ferror(f)&&feof(f);fclose(f);if(!ok){free(raw);return NULL;}
 cJSON *v=cJSON_ParseWithOpts(raw,NULL,1);free(raw);if(!v)return NULL;CmsLive3d *o=NULL;
 const cJSON *schema=cJSON_GetObjectItemCaseSensitive(v,"schema"),*speed=cJSON_GetObjectItemCaseSensitive(v,"speed"),*stiff=cJSON_GetObjectItemCaseSensitive(v,"stiffness"),*contact=cJSON_GetObjectItemCaseSensitive(v,"contact"),*cloth=cJSON_GetObjectItemCaseSensitive(v,"cloth_only"),*win=cJSON_GetObjectItemCaseSensitive(v,"windows"),*hex=cJSON_GetObjectItemCaseSensitive(v,"cloth_checkpoint"),*hash=cJSON_GetObjectItemCaseSensitive(v,"cloth_sha256");
 if(!cms_live3d_unique_keys(v)||!cJSON_IsString(schema))goto done;
 CmsLive3dParams params;bool initial6=!strcmp(schema->valuestring,"cms_live3d_initial_v6"),v7=!strcmp(schema->valuestring,"cms_live3d_restart_v7"),initial5=!strcmp(schema->valuestring,"cms_live3d_initial_v5"),v6=!strcmp(schema->valuestring,"cms_live3d_restart_v6"),initial4=!strcmp(schema->valuestring,"cms_live3d_initial_v4"),v5=!strcmp(schema->valuestring,"cms_live3d_restart_v5"),initial3=!strcmp(schema->valuestring,"cms_live3d_initial_v3"),v4=!strcmp(schema->valuestring,"cms_live3d_restart_v4"),initial1=!strcmp(schema->valuestring,"cms_live3d_initial_v1"),initial2=!strcmp(schema->valuestring,"cms_live3d_initial_v2"),legacy=!strcmp(schema->valuestring,"cms_live3d_restart_v1"),v2=!strcmp(schema->valuestring,"cms_live3d_restart_v2"),v3=!strcmp(schema->valuestring,"cms_live3d_restart_v3");
 if(initial1||initial2||initial3||initial4||initial5||initial6){if(cJSON_GetArraySize(v)==(initial6?21:initial5?20:initial4?15:initial3?11:initial2?9:8)&&cms_live3d_decode_params(v,true,initial2||initial3||initial4||initial5||initial6,initial3||initial4||initial5||initial6,initial4||initial5||initial6,initial5||initial6,initial6,&params))o=cms_live3d_create(params);goto done;}
 if((!legacy&&!v2&&!v3&&!v4&&!v5&&!v6&&!v7)||cJSON_GetArraySize(v)!=(legacy?10:v2?13:v3?14:v4?16:v5?22:v6?27:28)||!cms_live3d_decode_params(v,!legacy,v3||v4||v5||v6||v7,v4||v5||v6||v7,v5||v6||v7,v6||v7,v7,&params)||!cJSON_IsNumber(speed)||!cJSON_IsNumber(stiff)||!cJSON_IsBool(contact)||!cJSON_IsBool(cloth)||!cJSON_IsString(win)||!cJSON_IsString(hex)||!cJSON_IsString(hash))goto done;
 char extra;unsigned long long w;if(sscanf(win->valuestring,"%llu%c",&w,&extra)!=1||w>UINT32_MAX)goto done;
 size_t len=strlen(hex->valuestring);if(len%2||len>65536)goto done;unsigned char bytes[32768];for(size_t i=0;i<len;i++)if(!((hex->valuestring[i]>='0'&&hex->valuestring[i]<='9')||(hex->valuestring[i]>='a'&&hex->valuestring[i]<='f')))goto done;
 for(size_t i=0;i<len/2;i++){unsigned b;if(sscanf(hex->valuestring+2*i,"%2x",&b)!=1)goto done;bytes[i]=(unsigned char)b;}
 char sha[65];cms_surface_sha256(bytes,len/2,sha);if(strcmp(hash->valuestring,sha))goto done;
 o=cms_live3d_create(params);if(!o)goto done;
 char initial[4096],restored[4096];size_t count;
 if(!cms_c3_source_write(&o->cloth.source,initial,sizeof(initial),&count)||!cms_c3_checkpoint_read(bytes,len/2,&o->cloth)||!cms_c3_source_write(&o->cloth.source,restored,sizeof(restored),&count)||strcmp(initial,restored)||!getvector(cJSON_GetObjectItemCaseSensitive(v,"sphere_position"),&o->sphere.position)||!getvector(cJSON_GetObjectItemCaseSensitive(v,"sphere_velocity"),&o->sphere.velocity)||cms_c3_length(o->sphere.position)>10||cms_c3_length(o->sphere.velocity)>5)goto bad;
 if(params.material_demo==3&&!cms_live3d_example_boundary(&o->cloth,true))goto bad;
 if(params.supported&&!cms_live3d_boundary(&o->cloth,true))goto bad;
 if(v5||v6||v7){const cJSON *a=cJSON_GetObjectItemCaseSensitive(v,"correction_work_j"),*b=cJSON_GetObjectItemCaseSensitive(v,"pair_loss_j");if(!cJSON_IsNumber(a)||!cJSON_IsNumber(b)||!isfinite(a->valuedouble)||!isfinite(b->valuedouble)||a->valuedouble<0||b->valuedouble< -1e-8||a->valuedouble>1e6||b->valuedouble>1e6||(!params.supported&&(a->valuedouble!=0||b->valuedouble!=0)))goto bad;o->correction_work_j=a->valuedouble;o->pair_loss_j=b->valuedouble;}
 if(w){o->progress.completed_windows=w;o->progress.accepted=cms_live3d_candidate(o,w-1);CoreSimTimePoint t={o->participants[0].step.timebase,(w-1)*2};o->progress.previous_checkpoints[0]=(CoreSimCheckpoint){1,2*w-1,t,2*w-1};o->progress.previous_checkpoints[1]=(CoreSimCheckpoint){2,2*w,t,2*w};}
 if(!cms_live3d_valid(o))goto bad;snprintf(o->notice,sizeof(o->notice),"Restart loaded; fresh stepping resumes from accepted state");goto done;
bad:cms_live3d_destroy(o);o=NULL;
done:cJSON_Delete(v);return o;
}
