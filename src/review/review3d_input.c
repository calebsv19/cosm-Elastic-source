#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app_context.h"
#include <math.h>
int cms_review3d_event(ConnectedMechanicsAppContext *c,const SDL_Event *event){
 CmsReviewState *s=&c->review;
 if(event->type==SDL_WINDOWEVENT){s->orbit_drag=false;s->pan_drag=false;return 0;}
 if(event->type==SDL_KEYDOWN&&!event->key.repeat){SDL_Keycode key=event->key.keysym.sym;
  if(key>=SDLK_1&&key<=SDLK_8){cms_review3d_select(c,(size_t)(key-SDLK_1));return 1;}
  if(key==SDLK_c){cms_review3d_compare(c);return 1;}if(key==SDLK_f){cms_review3d_fit(c);return 1;}
  if(key==SDLK_LEFTBRACKET||key==SDLK_RIGHTBRACKET){size_t n=s->library_count;cms_review3d_select(c,(s->selected+(key==SDLK_LEFTBRACKET?n-1:1))%n);return 1;}
 }
 if(event->type==SDL_MOUSEBUTTONDOWN&&event->button.button==SDL_BUTTON_LEFT&&c->viewport_width>=1100&&c->viewport_height>=800&&event->button.x<184&&event->button.y>=144){size_t i=(size_t)(event->button.y-144)/32;if(i<s->library_count){cms_review3d_select(c,i);return 1;}}
 if(event->type==SDL_MOUSEBUTTONDOWN&&(event->button.button==SDL_BUTTON_RIGHT||event->button.button==SDL_BUTTON_MIDDLE)){s->orbit_drag=event->button.button==SDL_BUTTON_RIGHT;s->pan_drag=event->button.button==SDL_BUTTON_MIDDLE;return 1;}
 if(event->type==SDL_MOUSEBUTTONUP&&(event->button.button==SDL_BUTTON_RIGHT||event->button.button==SDL_BUTTON_MIDDLE)){s->orbit_drag=false;s->pan_drag=false;return 1;}
 CoreViewport3DCommand command={0};
 if(event->type==SDL_MOUSEMOTION&&s->orbit_drag){command.kind=CORE_VIEWPORT3D_COMMAND_ORBIT;command.value.orbit.azimuth_delta_rad=-(double)event->motion.xrel*.008;command.value.orbit.elevation_delta_rad=(double)event->motion.yrel*.008;}
 if(event->type==SDL_MOUSEMOTION&&s->pan_drag){command.kind=CORE_VIEWPORT3D_COMMAND_PAN;double scale=fmax(100.,fmin((double)c->viewport_width*.4,(double)c->viewport_height*.6));command.value.pan.screen_dx=(double)event->motion.xrel/scale;command.value.pan.screen_dy=(double)event->motion.yrel/scale;}
 if(event->type==SDL_MOUSEWHEEL){command.kind=CORE_VIEWPORT3D_COMMAND_ZOOM;command.value.zoom.factor=event->wheel.y>0?1.15:1/1.15;}
 if(command.kind){CoreViewport3DState next;if(core_viewport3d_apply(&s->camera3d,&command,&next).code==CORE_OK)s->camera3d=next;return 1;}return 0;
}
