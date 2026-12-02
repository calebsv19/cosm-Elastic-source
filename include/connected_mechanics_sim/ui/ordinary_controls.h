#ifndef CMS_ORDINARY_CONTROLS_H
#define CMS_ORDINARY_CONTROLS_H
#include "kit_ui_surface.h"
#include "core_pane.h"
#include <stdbool.h>
#include <SDL2/SDL.h>
struct ConnectedMechanicsAppContext;
typedef struct CmsOrdinaryPaint {
    KitUiSurfaceKey hovered, pressed, focused;
    bool presets_enabled;
} CmsOrdinaryPaint;
typedef struct CmsOrdinaryControls {
    KitUiSurface surface;
    uint64_t source_revision;
    uint32_t epoch;
    float scroll_y;
    CorePaneRect top_bounds, left_bounds;
} CmsOrdinaryControls;
KitUiSurfaceKey cms_ui_toolbar_key(uint32_t control);
KitUiSurfaceKey cms_ui_preset_key(uint32_t kind, size_t index);
KitRenderRect cms_ui_browser_viewport(const CorePaneLeafRect *pane, float header_height);
bool cms_ui_controls_sync(struct ConnectedMechanicsAppContext *context);
void cms_ui_controls_cancel(struct ConnectedMechanicsAppContext *context);
int cms_ui_controls_event(struct ConnectedMechanicsAppContext *context, const SDL_Event *event);
void cms_ui_controls_paint(const struct ConnectedMechanicsAppContext *context, CmsOrdinaryPaint *paint);
KitUiButtonState cms_ui_control_state(const CmsOrdinaryPaint *paint, KitUiSurfaceKey key, bool enabled, bool selected);
bool cms_ui_scrollbar_strip(const struct ConnectedMechanicsAppContext *context, float x, float y);
#endif
