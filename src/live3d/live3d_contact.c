/* CMS-owned discovery over a bounded support; Ball owns native geometry and
 * normal response. Query first, reduce against the entire union, respond once. */
#include "live3d_internal.h"
#include <math.h>
#include <stdio.h>
static CmsContact3dTriangle triangle(const CmsCloth3dWorld *w,unsigned index){
 CmsContact3dTriangle t={0};for(unsigned j=0;j<3;j++){unsigned n=w->triangles[index].v[j];t.position[j]=w->position[n];t.velocity[j]=w->velocity[n];t.mass[j]=w->mass_kg[n];}return t;
}
void cms_live3d_feature(const CmsCloth3dWorld *w,unsigned index,const CmsContact3dGeometry *g,char out[48]){
 unsigned ids[3],count=0;for(unsigned j=0;j<3;j++)if(g->weight[j]>0)ids[count++]=w->triangles[index].v[j];
 for(unsigned i=0;i<count;i++)for(unsigned j=i+1;j<count;j++)if(ids[j]<ids[i]){unsigned tmp=ids[i];ids[i]=ids[j];ids[j]=tmp;}
 if(count==3)snprintf(out,48,"face:%u",index);else if(count==2)snprintf(out,48,"edge:%u,%u",ids[0],ids[1]);else snprintf(out,48,"vertex:%u",ids[0]);
}
CmsContact3dStatus cms_live3d_contact(CmsLive3d *o,CmsContact3dSphere *s,CmsCloth3dWorld *w,int fail,bool reverse,CmsContact3dResult *result,unsigned *selected,unsigned *overlaps,char feature[48]){
 unsigned support[CMS_LIVE3D_SUPPORT_MAX],count=cms_live3d_support(o->params,support),hits=0,best=0;
 CmsContact3dGeometry geometry[CMS_LIVE3D_SUPPORT_MAX];CmsVec3 normals[CMS_LIVE3D_SUPPORT_MAX];double minimum=INFINITY;
 if(!count)return CMS_CONTACT3D_INVALID;
 /* Eight exhaustive queries are cheap and bounded. No stale spatial cache or
  * per-triangle response can hide a closer face behind an internal edge. */
 for(unsigned i=0;i<count;i++){
  unsigned slot=reverse?count-1-i:i,index=support[slot];
  if(index>=w->triangle_count){snprintf(o->contact_failure,sizeof(o->contact_failure),"Contact support topology unavailable");return CMS_CONTACT3D_INVALID;}
  CmsContact3dTriangle t=triangle(w,index);CmsContact3dStatus status=o->query(s,&t,&geometry[slot]);
  if(status){snprintf(o->contact_failure,sizeof(o->contact_failure),"Triangle%u geometry query refused (status%u)",index,(unsigned)status);return status;}
  for(unsigned j=0;j<3;j++)if(w->inverse_mass[w->triangles[index].v[j]]<=0){snprintf(o->contact_failure,sizeof(o->contact_failure),"Contact requires free nodes");return CMS_CONTACT3D_INVALID;}
  normals[slot]=cms_c3_cross(cms_c3_sub(t.position[1],t.position[0]),cms_c3_sub(t.position[2],t.position[0]));double length=cms_c3_length(normals[slot]);
  if(!(length>1e-12)){snprintf(o->contact_failure,sizeof(o->contact_failure),"Degenerate contact support");return CMS_CONTACT3D_DEGENERATE;}
  normals[slot]=cms_c3_scale(normals[slot],1/length);minimum=fmin(minimum,geometry[slot].distance);if(geometry[slot].gap<=0)hits++;
 }
 /* Explicit shallow-surface profile: all support normals must agree within
  *15deg. Strong folds/multiple-normal manifolds require a later contact law. */
 for(unsigned i=0;i<count;i++)for(unsigned j=i+1;j<count;j++)if(cms_c3_dot(normals[i],normals[j])<.9659258262890683){snprintf(o->contact_failure,sizeof(o->contact_failure),"Support fold exceeds15deg; accepted state retained");return CMS_CONTACT3D_LIMIT;}
 /* Compare every tie against the true global minimum, not a rolling near-tie.
  * Canonical support order makes response independent of discovery order. */
 for(unsigned i=0;i<count;i++)if(geometry[i].distance<=minimum+1e-12){best=i;break;}
 for(unsigned i=0;i<count;i++)if(geometry[i].distance<=minimum+1e-12&&cms_c3_length(cms_c3_sub(geometry[i].closest,geometry[best].closest))>1e-10){snprintf(o->contact_failure,sizeof(o->contact_failure),"Distinct equally near witnesses; accepted state retained");return CMS_CONTACT3D_LIMIT;}
 CmsContact3dTriangle chosen=triangle(w,support[best]);CmsVec3 witness_velocity={0};for(unsigned j=0;j<3;j++)witness_velocity=cms_c3_add(witness_velocity,cms_c3_scale(chosen.velocity[j],geometry[best].weight[j]));double normal_speed=cms_c3_dot(cms_c3_sub(s->velocity,witness_velocity),geometry[best].normal);
 CmsContact3dResult candidate;CmsContact3dStatus status=o->exchange(s,w,support[best],o->params.contact,fail,&candidate);
 if(status){if(status==CMS_CONTACT3D_LIMIT&&geometry[best].gap<-.01)snprintf(o->contact_failure,sizeof(o->contact_failure),"Penetration exceeds 1cm at triangle%u (%.5gm); accepted state retained",support[best],-geometry[best].gap);else snprintf(o->contact_failure,sizeof(o->contact_failure),"Triangle%u response refused (status%u, gap %.6gm)",support[best],(unsigned)status,geometry[best].gap);return status;}
 if(!o->params.contact||candidate.geometry.gap>0)candidate.closing_before=candidate.closing_after=normal_speed;
 *result=candidate;*selected=support[best];*overlaps=hits;cms_live3d_feature(w,support[best],&candidate.geometry,feature);return CMS_CONTACT3D_OK;
}
