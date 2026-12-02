/* Bounded perimeter-supported heightfield. Native CMS owns constitutive steps;
 * the immutable Ball bridge owns each equal/opposite normal velocity exchange.
 * Sphere-only split position stabilization is explicit, with potential work. */
#include "live3d_internal.h"
#include <math.h>
#include <stdio.h>
static bool query(CmsLive3d *o,const CmsContact3dSphere *s,const CmsCloth3dWorld *w,unsigned index,CmsContact3dGeometry *g){
 CmsContact3dTriangle t={0};for(unsigned i=0;i<3;i++){unsigned n=w->triangles[index].v[i];t.position[i]=w->position[n];t.velocity[i]=w->velocity[n];t.mass[i]=w->mass_kg[n];}
 CmsVec3 n=cms_c3_cross(cms_c3_sub(t.position[1],t.position[0]),cms_c3_sub(t.position[2],t.position[0]));double length=cms_c3_length(n);
 if(!(length>1e-12)||-n.y/length<.5){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported patch left the 60degree heightfield envelope");return false;}
 CmsContact3dStatus status=o->query(s,&t,g);if(status){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported geometry refused: triangle%u status%u",index,(unsigned)status);return false;}return true;
}
static bool nearest(CmsLive3d *o,const CmsContact3dSphere *s,const CmsCloth3dWorld *w,CmsContact3dGeometry *g,unsigned *index,unsigned *hits){
 unsigned support[8],count=cms_live3d_support(o->params,support);double minimum=INFINITY;CmsContact3dGeometry candidates[8];*hits=0;
 for(unsigned i=0;i<count;i++){if(!query(o,s,w,support[i],&candidates[i]))return false;if(candidates[i].gap<=0)(*hits)++;minimum=fmin(minimum,candidates[i].distance);}
 for(unsigned i=0;i<count;i++)if(candidates[i].distance<=minimum+1e-12){*g=candidates[i];*index=support[i];break;}
 return true;
}
static double closing(const CmsContact3dSphere *s,const CmsCloth3dWorld *w,unsigned index,const CmsContact3dGeometry *g){
 CmsVec3 v={0};for(unsigned i=0;i<3;i++)v=cms_c3_add(v,cms_c3_scale(w->velocity[w->triangles[index].v[i]],g->weight[i]));return cms_c3_dot(cms_c3_sub(s->velocity,v),g->normal);
}
static bool velocities(CmsLive3d *o,CmsContact3dSphere *s,CmsCloth3dWorld *w,int inject,CmsContact3dResult *report,unsigned *index,char feature[48],CmsLive3dSupportStats *stats){
 unsigned support[8];(void)cms_live3d_support(o->params,support);
 /* A 10nm activation skin avoids binary roundoff toggling a just-separated
    * contact. It is bounded numerical activation, not a collision radius edit. */
   unsigned sweep=0;
   for(;sweep<16;sweep++){
    for(unsigned i=0;i<8;i++){
     CmsContact3dSphere proxy=*s;proxy.radius+=1e-8;CmsContact3dGeometry active;if(!query(o,&proxy,w,support[i],&active))return false;if(active.gap>0||closing(s,w,support[i],&active)<=1e-10)continue;
     CmsContact3dResult response;CmsContact3dStatus status=o->exchange(&proxy,w,support[i],true,inject==2?3:0,&response);
     if(status){snprintf(o->contact_failure,sizeof(o->contact_failure),status==CMS_CONTACT3D_INJECTED?"Injected supported native exchange refusal: status%u":"Supported native exchange refused: status%u",(unsigned)status);return false;}
     s->velocity=proxy.velocity;stats->upward_impulse_ns-=response.geometry.normal.y*response.impulse;stats->pair_loss_j-=response.pair_energy_change;stats->responses+=response.applied?1u:0u;
     if(response.applied){*report=response;*index=support[i];cms_live3d_feature(w,*index,&response.geometry,feature);}
    }
    double residual=0;
    for(unsigned i=0;i<8;i++){CmsContact3dSphere proxy=*s;proxy.radius+=1e-8;CmsContact3dGeometry active;if(!query(o,&proxy,w,support[i],&active))return false;if(active.gap<=0)residual=fmax(residual,closing(s,w,support[i],&active));}
    if(residual<=1e-7)break;
   }
   if(sweep==16){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported normal velocity iteration budget exhausted");return false;}
 return true;
}
bool cms_live3d_supported_step(CmsLive3d *o,CmsContact3dSphere *s,CmsCloth3dWorld *w,int inject,CmsContact3dResult *report,unsigned *index,unsigned *hits,char feature[48],CmsLive3dSupportStats *stats){
 unsigned count=o->params.contact_substeps;double dt=1./(60*count);
 for(unsigned step=0;step<count;step++){
  CmsContact3dSphere next;if(!cms_live3d_flight(s,o->params.gravity_mps2,dt,&next)){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported rigid flight/speed refused");return false;}
  if(o->params.contact&&cms_c3_length(cms_c3_sub(next.position,s->position))>.01){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported travel exceeds1cm/contact step (no CCD)");return false;}*s=next;
  /* Transfer the predicted rigid load before native material integration.
   * A second exchange reconciles velocities after the cloth has responded. */
  if(o->params.contact){CmsContact3dGeometry pre;unsigned triangle,overlaps;if(!nearest(o,s,w,&pre,&triangle,&overlaps))return false;stats->penetration_m=fmax(stats->penetration_m,fmax(0,-pre.gap));if(pre.gap<-.0025){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported penetration exceeds2.5mm; refine contact steps");return false;}}
  if(o->params.contact&&!velocities(o,s,w,inject,report,index,feature,stats))return false;
  if(!cms_c3_step(w,dt)){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported native cloth substep refused");return false;}
  if(inject==1){snprintf(o->contact_failure,sizeof(o->contact_failure),"Injected supported participant refusal");return false;}
  if(o->params.contact){double xmin=INFINITY,xmax=-INFINITY,zmin=INFINITY,zmax=-INFINITY;const unsigned nodes[]={6,7,8,11,12,13,16,17,18};for(unsigned i=0;i<9;i++){CmsVec3 p=w->position[nodes[i]];xmin=fmin(xmin,p.x);xmax=fmax(xmax,p.x);zmin=fmin(zmin,p.z);zmax=fmax(zmax,p.z);}if(s->position.x<xmin-s->radius||s->position.x>xmax+s->radius||s->position.z<zmin-s->radius||s->position.z>zmax+s->radius){snprintf(o->contact_failure,sizeof(o->contact_failure),"Sphere left the bounded contact patch; accepted state retained");return false;}}
  CmsContact3dGeometry g;unsigned selected,overlaps;if(!nearest(o,s,w,&g,&selected,&overlaps))return false;
  if(o->params.contact&&g.normal.y>=0&&g.gap<.01){snprintf(o->contact_failure,sizeof(o->contact_failure),"Sphere left the upper supported surface");return false;}
  stats->penetration_m=fmax(stats->penetration_m,fmax(0,-g.gap));
  if(o->params.contact){
   if(g.gap<-.0025){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported penetration exceeds2.5mm; refine contact steps");return false;}
   unsigned iteration=0;
   for(;g.gap< -1e-10&&iteration<32;iteration++){
    double y=s->position.y;s->position=cms_c3_add(s->position,cms_c3_scale(g.normal,g.gap));stats->correction_work_j+=s->mass*o->params.gravity_mps2*(s->position.y-y);
    if(!nearest(o,s,w,&g,&selected,&overlaps))return false;
   }
   if(g.gap< -1e-9){snprintf(o->contact_failure,sizeof(o->contact_failure),"Supported position iteration budget exhausted");return false;}
   if(!velocities(o,s,w,inject,report,index,feature,stats))return false;
  }
  if(inject==2){snprintf(o->contact_failure,sizeof(o->contact_failure),"Injected supported exchange refusal");return false;}
  if(!nearest(o,s,w,&g,&selected,&overlaps))return false;stats->gap_m=g.gap;*hits=overlaps;
  if(!report->applied){*report=(CmsContact3dResult){.enabled=o->params.contact,.geometry=g};*index=selected;cms_live3d_feature(w,selected,&g,feature);}
 }
 return true;
}
