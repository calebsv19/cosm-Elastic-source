/* Normal kit_ui controls, native SDL text intake, existing live admission. */
#include "connected_mechanics_sim/live3d/live3d_ui.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/ui/ordinary_controls.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool compact(CorePaneRect p){return p.height<700||p.width<210;}
static float top(CorePaneRect p,float header){return p.y+header+(compact(p)?180:412);}
KitRenderRect cms_live3d_edit_rect(CorePaneRect p,float header,unsigned action){
 unsigned slot=cms_live3d_edit_slot(action),row=slot/2;float y=top(p,header)+(float)row*(compact(p)?22:28),height=compact(p)?20:24;
 if(row<4)return (KitRenderRect){slot%2?p.x+p.width-44:p.x+12,y,32,height};
 return (KitRenderRect){p.x+12+(float)(slot%2)*(p.width-20)/2,y,(p.width-28)/2,height};
}
KitRenderRect cms_live3d_field_rect(CorePaneRect p,float header,unsigned field){return (KitRenderRect){p.x+48,top(p,header)+(float)(field-1)*(compact(p)?22:28),p.width-96,compact(p)?20:24};}
const char *cms_live3d_field_name(unsigned f){static const char *const names[]={"","Stretch","Shear","Bend Nm","Damp /s"};return f<=4?names[f]:"";}
double cms_live3d_field_value(CmsLive3dParams p,unsigned f){CmsLive3dMaterial m=cms_live3d_material(p);return f==1?m.stretch_n_m:f==2?m.shear_n_m:f==3?m.bending_nm:m.damping_per_s;}
void cms_live3d_editor_cancel(ConnectedMechanicsAppContext *c){if(c){memset(&c->live3d_editor,0,sizeof(c->live3d_editor));SDL_StopTextInput();}}
void cms_live3d_editor_begin(ConnectedMechanicsAppContext *c,unsigned field){
 if(!c||!c->live3d||!c->sim_loop.paused||field<1||field>4)return;
 cms_ui_controls_cancel(c);c->live3d_editor=(CmsLive3dEditor){.field=field,.replace=true};
 /* Read the owner through its public view; the last painted frame may be old. */
 CmsLive3dView v;cms_live3d_view(c->live3d,&v);snprintf(c->live3d_editor.input,sizeof(c->live3d_editor.input),"%.17g",cms_live3d_field_value(v.params,field));SDL_StartTextInput();
}
static bool commit(ConnectedMechanicsAppContext *c){
 CmsLive3dEditor *e=&c->live3d_editor;char *end=NULL;errno=0;double value=strtod(e->input,&end);CmsLive3dView v;cms_live3d_view(c->live3d,&v);CmsLive3dParams p=v.params;cms_live3d_materialize(&p);
 if(e->field==1)p.material.stretch_n_m=value;else if(e->field==2)p.material.shear_n_m=value;else if(e->field==3)p.material.bending_nm=value;else p.material.damping_per_s=value;
 if(errno||end==e->input||*end||!isfinite(value)||!cms_live3d_params_valid(p)||!cms_live3d_reconfigure(c,p)){const char *ranges[]={"","12.5..200 N/m","5..80 N/m","1.25e-5..2e-4 N m","0..4 /s"};snprintf(e->message,sizeof(e->message),"Refused: %s range %s; run retained",cms_live3d_field_name(e->field),ranges[e->field]);return false;}return true;
}
int cms_live3d_editor_event(ConnectedMechanicsAppContext *c,const SDL_Event *event){
 if(!c||!event||!c->live3d_editor.field)return 0;CmsLive3dEditor *e=&c->live3d_editor;
 if(event->type==SDL_TEXTINPUT){const char *s=event->text.text;for(size_t i=0;s[i];i++)if(!strchr("0123456789.eE+-",s[i])){snprintf(e->message,sizeof(e->message),"Enter a number in the displayed units");return 1;}
  size_t n=e->replace?0:strlen(e->input),add=strlen(s);if(n+add>=sizeof(e->input)){snprintf(e->message,sizeof(e->message),"Number too long; run retained");return 1;}memcpy(e->input+n,s,add+1);e->replace=false;e->message[0]=0;return 1;
 }
 if(event->type==SDL_KEYDOWN){SDL_Keycode key=event->key.keysym.sym;
  if(key==SDLK_ESCAPE){cms_live3d_editor_cancel(c);return 1;}
  if(key==SDLK_a&&(event->key.keysym.mod&(KMOD_CTRL|KMOD_GUI))){e->replace=true;return 1;}
  if(key==SDLK_BACKSPACE){size_t n=strlen(e->input);if(e->replace)e->input[0]=0;else if(n)e->input[n-1]=0;e->replace=false;e->message[0]=0;return 1;}
  if(key==SDLK_RETURN||key==SDLK_KP_ENTER||key==SDLK_TAB){unsigned next=e->field%4+1;if(commit(c)&&key==SDLK_TAB)cms_live3d_editor_begin(c,next);return 1;}
  return 1;
 }
 if(event->type==SDL_KEYUP||event->type==SDL_TEXTEDITING)return 1;
 if(event->type==SDL_MOUSEBUTTONDOWN||event->type==SDL_MOUSEWHEEL||(event->type==SDL_WINDOWEVENT&&(event->window.event==SDL_WINDOWEVENT_FOCUS_LOST||event->window.event==SDL_WINDOWEVENT_MINIMIZED))){cms_live3d_editor_cancel(c);return 0;}
 return 0;
}
