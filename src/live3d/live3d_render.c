#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include <stdio.h>
CoreResult cms_live3d_render_geometry(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *pane){
 KitRenderRect area={pane->rect.x+1,pane->rect.y+s->pane_style.header_height+42,pane->rect.width-2,pane->rect.height-s->pane_style.header_height-44};
 if(!s->live3d.params.cloth_only){
  CoreResult result=cms_review3d_geometry_triangle(f,&s->live3d.sample,area,&s->viewport.camera,(KitRenderColor){42,102,164,255},s->live3d.nodes);if(result.code!=CORE_OK||!s->live3d.params.patch)return result;
  const unsigned corners[]={6,8,18,16};result=kit_render_push_set_clip(f,area);if(result.code!=CORE_OK)return result;
  for(unsigned i=0;i<4;i++){double x,y,u,v,z;const double *a=s->live3d.sample.positions[corners[i]],*b=s->live3d.sample.positions[corners[(i+1)%4]];
   if(!connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(a),area.x+area.width*.5,area.y+area.height*.5,&x,&y,&z)||!connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(b),area.x+area.width*.5,area.y+area.height*.5,&u,&v,&z))return (CoreResult){CORE_ERR_INVALID_ARG,"patch boundary projection"};
   KitRenderLineCommand line={{(float)x,(float)y},{(float)u,(float)v},2,{25,146,130,255},kit_render_identity_transform()};result=kit_render_push_line(f,&line);if(result.code!=CORE_OK)return result;
  }
  if(s->live3d.params.supported)for(unsigned n=0;n<25;n++)if(n<5||n>=20||n%5==0||n%5==4){double x,y,z;if(connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(s->live3d.sample.positions[n]),area.x+area.width*.5,area.y+area.height*.5,&x,&y,&z)){KitRenderRectCommand mark={{(float)x-3,(float)y-3,6,6},1,{190,111,36,255},kit_render_identity_transform()};result=kit_render_push_rect(f,&mark);if(result.code!=CORE_OK)return result;}}
  return kit_render_push_clear_clip(f);
 }
 CoreResult result=kit_render_push_set_clip(f,area);if(result.code!=CORE_OK)return result;
 for(unsigned row=0;row<4;row++)for(unsigned col=0;col<4;col++){unsigned a=row*5+col;unsigned triangles[2][3]={{a,a+6,a+1},{a,a+5,a+6}};
  for(unsigned t=0;t<2;t++)for(unsigned j=0;j<3;j++){
   double x,y,z,u,v;const double *p=s->live3d.sample.positions[triangles[t][j]],*q=s->live3d.sample.positions[triangles[t][(j+1)%3]];
   if(!connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(p),area.x+area.width*.5,area.y+area.height*.5,&x,&y,&z)||!connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(q),area.x+area.width*.5,area.y+area.height*.5,&u,&v,&z))return (CoreResult){CORE_ERR_INVALID_ARG,"live3D projection"};
   KitRenderLineCommand line={{(float)x,(float)y},{(float)u,(float)v},1.5f,{42,102,164,255},kit_render_identity_transform()};result=kit_render_push_line(f,&line);if(result.code!=CORE_OK)return result;
  }
 }
 for(unsigned i=0;i<(s->live3d.params.material_demo==3?10u:5u);i++){double x,y,z;if(connected_mechanics_sim_viewport_project(&s->viewport.camera,cms_review3d_transform(s->live3d.sample.positions[i]),area.x+area.width*.5,area.y+area.height*.5,&x,&y,&z)){KitRenderRectCommand mark={{(float)x-3,(float)y-3,6,6},1,{190,111,36,255},kit_render_identity_transform()};result=kit_render_push_rect(f,&mark);if(result.code!=CORE_OK)return result;}}
 return kit_render_push_clear_clip(f);
}
CoreResult cms_live3d_render_inspector(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,const CorePaneLeafRect *pane){
 const CmsLive3dView *v=&p->snapshot.live3d;bool compact=pane->rect.height<700||pane->rect.width<210;KitRenderRect row={pane->rect.x+12,pane->rect.y+p->snapshot.pane_style.header_height+10,pane->rect.width-24,24};float bottom=pane->rect.y+pane->rect.height-8;char text[200];CoreResult result;
#define ROW(...) do{snprintf(text,sizeof(text),__VA_ARGS__);result=connected_mechanics_sim_render_inspector_row(p,f,&row,bottom,text);if(result.code!=CORE_OK)return result;}while(0)
 CmsLive3dMaterial m=cms_live3d_material(v->params);
 ROW("%s | t %.3fs",v->failed?"STOPPED; state retained":p->snapshot.paused?"Live solver: paused":"Live solver: computing",(double)v->windows/60);
 if(p->snapshot.live3d_editor.field){ROW("%s",p->snapshot.live3d_editor.message[0]?p->snapshot.live3d_editor.message:"Type value; Enter applies; Esc cancels");}else if(v->failed)ROW("%s",v->notice);else ROW("%s",cms_live3d_stability(v->params));
 ROW("Stretch %.4g | shear %.4g N/m",m.stretch_n_m,m.shear_n_m);
 ROW("Bend %.4g uNm | damping %.4g /s",1e6*m.bending_nm,m.damping_per_s);
 if(v->params.material_demo){
  if(!compact)ROW("%s",cms_live3d_demo_purpose(v->params.material_demo));
  ROW("Tip %+.4g mm | bend %.3g rad",1000*v->tip_displacement_m,v->bend_rad);
  ROW("Stretch %.3g | shear %.3g strain",v->stretch_strain,v->shear_strain);
  ROW("Damping loss %.4g J",v->damping_loss_j);
  if(!compact){ROW("Cloth energy %.5g J | ledger %.2g J",v->sample.energy,v->sample.ledger);ROW("%s",v->params.material_demo==3?"Two rows clamped; no gravity/contact":"First row fixed; no gravity/contact");}
 }else if(compact){
  ROW("Contact %s | force %.3g N",v->params.contact?"ON":"OFF",v->support_force_n);
  ROW("Pen %.2g mm | correction %.3g J",1000*v->penetration_m,v->correction_work_j);
  ROW("Damping loss %.3g J",v->damping_loss_j);
 }else {
  ROW("%s",v->params.cloth_only?"Gravity cloth":v->params.supported?"Perimeter fixed | teal contact patch":v->params.patch?"Small patch: 8 faces":v->params.adjacent?"Adjacent faces 10/11":"Single triangle 10");
  ROW("Initial speed %.3g m/s | contact %s",v->params.speed,v->params.contact?"ON":"OFF");
  if(v->params.gravity_mps2>0)ROW("Gravity %.3g m/s2 | clearance %.3g m",v->params.gravity_mps2,v->params.drop_height_m);
  if(v->params.supported){ROW("X %+.3g | Z %+.3g m | %u Hz",v->params.placement_x_m,v->params.placement_z_m,60*v->params.contact_substeps);ROW("Support %.4g N | penetration %.3g mm",v->support_force_n,1000*v->penetration_m);ROW("Correction %.4g J | balance %.2g J",v->correction_work_j,v->system_ledger_j);ROW("Centre %.3g m | low node %u",v->centre_distance_m,v->low_node);}
  else ROW("Gap %.4g m | %u overlaps",v->sample.gap,v->candidates);
  ROW("Cloth %.5g J | damping loss %.5g J",v->sample.energy,v->damping_loss_j);
  ROW("Impulse %.4g Ns | %s",v->sample.impulse,v->feature_key);
  ROW("Normal speed %.4g -> %.4g m/s",v->closing_before,v->closing_after);
 }

 KitRenderRect clip={pane->rect.x+1,pane->rect.y+p->snapshot.pane_style.header_height,pane->rect.width-2,pane->rect.height-p->snapshot.pane_style.header_height};
 result=kit_render_push_set_clip(f,clip);if(result.code!=CORE_OK)return result;
 static const char *const short_labels[]={"Speed /2","Speed x2","Stretch /2","Stretch x2","Contact on/off","Offset -1cm","Offset +1cm","Reverse tangent","Height -2mm","Height +2mm","Z -1cm","Z +1cm","Shear /2","Shear x2","Bending /2","Bending x2","Damping -.25","Damping +.25"};
 for(unsigned i=0;i<CMS_LIVE3D_EDITS;i++){
  KitRenderRect b=cms_live3d_edit_rect(pane->rect,p->snapshot.pane_style.header_height,i+1);
  char *label=connected_mechanics_sim_render_store_frame_text(p,cms_live3d_edit_slot(i+1)<8?(i==16?"-.25":i==17?"+.25":cms_live3d_edit_slot(i+1)%2?"x2":"/2"):v->params.supported&&i==5?"X -1cm":v->params.supported&&i==6?"X +1cm":short_labels[i]);if(!label)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"live3D parameter text"};
  KitUiButtonSpec spec;kit_ui_button_spec_init(&spec,label);spec.state=cms_ui_control_state(&p->snapshot.ordinary,(KitUiSurfaceKey){43,i+1},p->snapshot.paused&&cms_live3d_edit_enabled(v->params,i+1),false);
  KitUiButtonAppearance appearance;KitUiButtonLayout layout;(void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&appearance);kit_ui_button_layout_from_appearance(&appearance,&layout);layout.text_offset_y=13;
  result=kit_ui_draw_button_spec_appearance(&p->derive_ui,f,b,&spec,&layout,&appearance);if(result.code!=CORE_OK)return result;
 }
 for(unsigned field=1;field<=4;field++){
  char label_text[96];bool editing=p->snapshot.live3d_editor.field==field;
  if(editing)snprintf(label_text,sizeof(label_text),"> %s",p->snapshot.live3d_editor.input);else if(pane->rect.width<180)snprintf(label_text,sizeof(label_text),"%.4g",cms_live3d_field_value(v->params,field));else snprintf(label_text,sizeof(label_text),"%s %.4g",cms_live3d_field_name(field),cms_live3d_field_value(v->params,field));
  char *label=connected_mechanics_sim_render_store_frame_text(p,label_text);if(!label)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"material value text"};
  KitUiButtonSpec spec;kit_ui_button_spec_init(&spec,label);spec.state=cms_ui_control_state(&p->snapshot.ordinary,(KitUiSurfaceKey){44,field},p->snapshot.paused,editing);
  KitUiButtonAppearance appearance;KitUiButtonLayout layout;(void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&appearance);kit_ui_button_layout_from_appearance(&appearance,&layout);layout.text_offset_y=13;
  result=kit_ui_draw_button_spec_appearance(&p->derive_ui,f,cms_live3d_field_rect(pane->rect,p->snapshot.pane_style.header_height,field),&spec,&layout,&appearance);if(result.code!=CORE_OK)return result;
 }
 result=kit_render_push_clear_clip(f);if(result.code!=CORE_OK)return result;
 row.y=pane->rect.y+p->snapshot.pane_style.header_height+(compact?382:674);
 if(p->snapshot.live3d_editor.field){ROW("%s",p->snapshot.live3d_editor.message[0]?p->snapshot.live3d_editor.message:"Enter applies; Esc cancels; Tab next field");}
 else {ROW("Click a material value to type; changes restart");ROW("Checked duration is evidence, not a Play limit");}
 ROW("%s",v->params.material_demo?"Material lab only; no gravity/contact":v->params.supported?"Bounded contact: 60deg slopes; no CCD":"Only stated support collides; no self-contact");
 return result;
#undef ROW
}
