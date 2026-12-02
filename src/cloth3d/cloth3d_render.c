#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include <math.h>
#include <stdio.h>
static CoreResult line(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *pane,CmsVec3 a,CmsVec3 b,KitRenderColor color){
 double x,y,z,u,v,d;if(!connected_mechanics_sim_viewport_project(&s->viewport.camera,(CoreViewport3DVec3d){a.x,a.y,a.z},pane->rect.x+pane->rect.width*.5,pane->rect.y+pane->rect.height*.52,&x,&y,&z)||!connected_mechanics_sim_viewport_project(&s->viewport.camera,(CoreViewport3DVec3d){b.x,b.y,b.z},pane->rect.x+pane->rect.width*.5,pane->rect.y+pane->rect.height*.52,&u,&v,&d))return (CoreResult){CORE_ERR_INVALID_ARG,"3D projection rejected"};
 KitRenderLineCommand command={{(float)x,(float)y},{(float)u,(float)v},1.5f,color,kit_render_identity_transform()};return kit_render_push_line(f,&command);
}
CoreResult cms_c3_render_geometry(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *pane){
 const CmsCloth3dWorld *w=&s->cloth3d_world;CoreResult result=core_result_ok();
 for(unsigned i=0;i<w->triangle_count&&result.code==CORE_OK;i++)for(unsigned e=0;e<3&&result.code==CORE_OK;e++)result=line(f,s,pane,w->position[w->triangles[i].v[e]],w->position[w->triangles[i].v[(e+1)%3]],(KitRenderColor){42,102,164,255});
 for(unsigned i=0;i<w->point_count&&result.code==CORE_OK;i++)result=line(f,s,pane,w->position[i],cms_c3_add(w->position[i],cms_c3_scale(w->normal[i],.015)),w->inverse_mass[i]==0?(KitRenderColor){218,111,40,255}:(KitRenderColor){35,145,103,255});
 if(w->source.plane_enabled)for(int k=-4;k<=4&&result.code==CORE_OK;k++){double t=(double)k*.05,y=w->source.plane_y_m;result=line(f,s,pane,(CmsVec3){t,y,-.4},(CmsVec3){t,y,.15},(KitRenderColor){145,149,159,255});if(result.code==CORE_OK)result=line(f,s,pane,(CmsVec3){-.2,y,t},(CmsVec3){.2,y,t},(KitRenderColor){145,149,159,255});}return result;
}

CoreResult cms_c3_render_inspector(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect *r,float bottom){
 const CmsCloth3dWorld *w=&p->snapshot.cloth3d_world;const CmsCloth3dSource *s=&w->source;char text[160];
 const char *layout=s->orientation?"horizontal XZ":"vertical XY";const char *anchor=s->anchors==0?"free":s->anchors==1?"top corners":"top row";
 snprintf(text,sizeof(text),"Surface cloth 3D | %ux%u | %s",s->grid,s->grid,layout);CoreResult v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 snprintf(text,sizeof(text),"Span %.5g m | rest area %.5g m2 | mass %.5g kg",s->span_m,s->span_m*s->span_m,s->density_kg_m2*s->span_m*s->span_m);v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 snprintf(text,sizeof(text),"Anchors %s | %u points / %u triangles / %u hinges",anchor,w->point_count,w->triangle_count,w->hinge_count);v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 snprintf(text,sizeof(text),"Work %u substeps x %u iterations | limit %u/substep",s->substeps,s->iterations,s->work_limit);v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 snprintf(text,sizeof(text),"Strain W %.4g / V %.4g / shear %.4g; bend %.4g rad",w->diagnostics.warp_strain,w->diagnostics.weft_strain,w->diagnostics.shear_strain,w->diagnostics.bend_rad);v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 snprintf(text,sizeof(text),"Anchor error %.3g m | plane depth %.3g m | ledger %.3g J",w->diagnostics.anchor_error_m,w->diagnostics.penetration_m,w->diagnostics.ledger_residual_j);v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,text);if(v.code!=CORE_OK)return v;
 v=connected_mechanics_sim_render_inspector_row(p,f,r,bottom,cms_c3_qualified_case(s));if(v.code!=CORE_OK)return v;
 return connected_mechanics_sim_render_inspector_row(p,f,r,bottom,"X experiments | F fit | pan / wheel zoom; arrows orbit. Optics belong to scene.");
}
