#ifndef CMS_LIVE3D_UI_H
#define CMS_LIVE3D_UI_H
#include "connected_mechanics_sim/live3d/live3d.h"
#include "kit_render.h"
#include "core_pane.h"
#include <SDL2/SDL.h>
typedef struct CmsLive3dEditor {unsigned field;bool replace;char input[48],message[128];} CmsLive3dEditor;
KitRenderRect cms_live3d_edit_rect(CorePaneRect,float,unsigned);
KitRenderRect cms_live3d_field_rect(CorePaneRect,float,unsigned);
void cms_live3d_editor_begin(struct ConnectedMechanicsAppContext *,unsigned);
void cms_live3d_editor_cancel(struct ConnectedMechanicsAppContext *);
int cms_live3d_editor_event(struct ConnectedMechanicsAppContext *,const SDL_Event *);
const char *cms_live3d_field_name(unsigned);
double cms_live3d_field_value(CmsLive3dParams,unsigned);
#endif
